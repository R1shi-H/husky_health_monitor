# Maintaining the health monitor

How the Husky health monitor is put together, and how to change it. The
[README](README.md) covers running it and every option; this guide is about the
changes the team is likely to make, step by step.

**Most changes are config edits, not code.** Every row on the dashboard comes from
[`config/a300_00095.yaml`](config/a300_00095.yaml). Adding a topic, a service or a mode,
or changing a threshold, means editing that file, rebuilding and restarting the
service.

## How it fits together

```
config/a300_00095.yaml          what to check, grouped into cards
        │
        ▼
health_monitor  (ROS 2 node, runs on the Husky as the husky-health service)
  ├─ subscribes to the topics in the config; pings hosts, asks systemd, reads CPU/disk
  ├─ checks.py turns each into Healthy / Warning / Error once a second
  └─ serves the results:
       ├─ web dashboard        http://<husky-tailscale-ip>:8088   (web/index.html)
       ├─ JSON API             /api/health, /api/history, /api/graph
       ├─ terminal readout     `health` (cli.py, reads /api/health)
       └─ ROS topic            /a300_00095/health_monitor/status  (DiagnosticArray)
```

The monitor only watches: it never publishes commands, and it subscribes best-effort
so it can't slow anything down. It uses about 5-9% of one CPU core and 110 MB of RAM.

## Where things live

| File | What it is | Change it when |
|---|---|---|
| `config/a300_00095.yaml` | Every check, the groups (cards), the mode rules, the dashboard port | Almost always |
| `husky_health_monitor/checks.py` | The logic for each check type (rate, battery, systemd, ...) | You need a new kind of check |
| `husky_health_monitor/monitor_node.py` | The ROS node: subscriptions, the once-a-second update, the snapshot | Rarely |
| `husky_health_monitor/probes.py` | Ping and systemd lookups (run on a background thread) | Rarely |
| `husky_health_monitor/system_stats.py` | CPU, memory, disk, temperature, network counters | Rarely |
| `web/index.html` | The whole dashboard: one file, plain HTML/JS, no build step | Changing how the dashboard looks |
| `husky_health_monitor/cli.py` | The `health` terminal readout | Changing the terminal view |
| `husky_health_monitor/mock_husky.py` | Fake Husky for testing on a laptop | You add a topic and want to see it locally |
| `test/test_checks.py` | Unit tests, no ROS needed | Whenever you change Python |
| `install_service.sh`, `systemd/` | Starts the monitor at boot | ROS settings change on the robot |

## The change loop

1. Edit the config (or code) on your laptop.
2. Try it on the fake Husky: `~/health_ws/src/husky_health_monitor/run_local_test.sh`,
   then open `http://localhost:8088`. (Details below.)
3. If you changed Python, run the tests: `python3 -m pytest test` in the package folder.
4. Commit and push.
5. On the robot, pull, build and restart:

   ```bash
   cd ~/health_ws/src/husky_health_monitor && git pull
   cd ~/health_ws && colcon build --packages-select husky_health_monitor
   sudo systemctl restart husky-health
   ```

6. Reload the dashboard. Its footer shows the config file in use and "up 0 min".

**Always rebuild after editing the config.** The service reads the copy that
`colcon build` installs (`~/health_ws/install/.../config/a300_00095.yaml`), not the one
in `src`.

## Common changes

All of these are config edits. Names are relative to `/a300_00095` unless they start
with `/`. After editing, follow the change loop above.

### Add a topic that should keep publishing

```yaml
- name: Thermal camera
  type: rate
  topic: sensors/camera_3/image_raw/compressed
  expected_hz: 10        # warns below 80% (8 Hz), errors below 50% (5 Hz)
  critical: false        # optional: an error here only makes the robot WARNING
```

To find the real rate, run `ros2 topic hz <topic>` on the robot, or `health --calibrate`
once it's in the config.

### Add a systemd service (e.g. the camera mux)

The camera mux is already in the config as a commented-out placeholder under
**Operator Control**. Check the real unit name with `systemctl list-units 'mors@*'`,
then uncomment it:

```yaml
- name: Camera mux
  type: systemd
  unit: mors@camera_mux.service
```

Any service works this way, MORS or not (`gps-nav.service` is one).

### Change a threshold

Change the number in place: `expected_hz`, `warn_below_hz` / `error_below_hz`,
`warn_ms` (ping), `warn_below_percent` (battery), `warn_above` (system tiles), and
so on. The README's check-type table lists every option.

### Make something count less

| You want | Add |
|---|---|
| Its errors only make the robot WARNING | `critical: false` |
| Missing data is a warning, not an error | `missing_level: warn` |
| No data is normal, shown in gray (controllers, optional features) | `idle_ok: true` plus `ok_label` / `idle_label` |
| Report a value, never a fault | for `bool`: `ok_value: any` |

### Add or change a mode

The colored **MODE** label comes from the `mode:` section. The first rule that matches
wins, otherwise it shows the default (Manual).

```yaml
mode:
  default: {name: Manual, color: slate}
  rules:
    - name: GPS navigation
      topic: gps_nav/status
      json_key: state                 # the topic is JSON in a String
      equals: [INIT_HEADING, ROTATING, DRIVING]
      color: blue
    - name: Target tracking
      topic: object_tracking/enabled  # a std_msgs/Bool
      equals: true
      color: violet
```

- To add a mode (docking, say), add a rule. Its place in the list sets its priority.
- If the navigation package changes (e.g. moving to `nav_avoid_pkg`), update `topic`,
  `json_key` and `equals` here, and `unit` on the **GPS navigation** row.
- Colors are `slate`, `blue`, `violet` and `teal`, kept apart from the health colors.

### Hide a Clearpath diagnostic that isn't a fault

Add a pattern that matches its name to `exclude` on the **Clearpath diagnostics** row.
It already hides two that are always present:

```yaml
exclude: ['*MCU Firmware Version*', '*Wi-Fi Monitor*']
```

Click the row on the dashboard to see each entry's exact name. Only hide entries that
are known not to be faults.

### Network checks

| Check | Type | Example |
|---|---|---|
| A host answers | `ping` | `host: 1.1.1.1`, `warn_ms: 1000` |
| The router the robot goes out through | `ping` | `host: default_gateway`, `interface: br0` |
| A network interface exists (a radio) | `interface` | `interface: 'enx00301a*'` |
| Data sent and received on an interface | `traffic` | `interface: tailscale0`, optional `warn_tx_mbps: 5` |

### Move, rename or reorder cards

Each entry under `groups:` is a card, shown in the order listed. Move checks between
groups freely. Check names must be unique within a group.

## Testing on a laptop

```bash
~/health_ws/src/husky_health_monitor/run_local_test.sh                   # healthy
~/health_ws/src/husky_health_monitor/run_local_test.sh gps_nav,estop     # with faults
```

The script cuts that terminal off from the real robot, so fake topics can't reach it.
The fault list is at the top of `run_local_test.sh`.

The fake Husky only publishes topics it knows about. **A topic you add will show NO
PUBLISHER on the laptop** until you add a line for it in `mock_husky.py`, next to the
similar ones:

```python
self.stream('sensors/camera_3/image_raw/compressed', CompressedImage, 10, self.image)
```

systemd services and the radio are simulated as working on a laptop, so new service
rows need no mock changes.

## When config isn't enough

**A new kind of check** (one that reads a field no existing type handles):

1. In `checks.py`, subclass `TopicCheck` (for topics) or `Check` (anything else). Set
   `kind`, implement `judge()` (topics) or `evaluate()`, and return
   `Result(level, value, detail, metric)`. `RateCheck` and `BoolCheck` are short
   examples.
2. Add the class to `CHECK_TYPES` at the bottom of `checks.py`.
3. Add a test in `test/test_checks.py` (the existing ones show how to fake messages).
4. If it should have a chart, add its `kind` to `SPARK_KINDS` and `unitFor()` in
   `web/index.html`.

Before writing code, check the `field` type: it reads any message field with
thresholds or allowed values, and often covers what's needed.

**The dashboard look** is all in `web/index.html`: styles at the top, rendering
functions (`renderGroups`, `renderOverall`, `renderMode`, ...) further down. Edit it,
rebuild, restart, and reload the page.

**Keep it light.** Checks that only need a rate use raw subscriptions (nothing is
decoded). Set `needs_message = True` only when the check reads fields.

## The boot service

`install_service.sh` installed a systemd service, `husky-health`, that runs as the
robot user and restarts if it crashes.

| Task | Command (on the robot) |
|---|---|
| Is it running? | `systemctl status husky-health` |
| Live logs | `journalctl -u husky-health -f` |
| Restart after an update | `sudo systemctl restart husky-health` |
| Stop until next boot | `sudo systemctl stop husky-health` |
| Don't start at boot | `sudo systemctl disable --now husky-health` |
| Remove it | `~/health_ws/src/husky_health_monitor/install_service.sh --remove` |

It copied the ROS settings (discovery server, domain ID) from the terminal it was
installed from into `/etc/husky-health.env`. **If those change, re-run
`install_service.sh`** from a terminal where `ros2 node list` shows the Husky.

Port 8088 belongs to the service. To run a second copy by hand (for debugging), give it
another port and node name; the command is in the README under "Start at boot".

## When something looks wrong

| Symptom | First thing to check |
|---|---|
| Dashboard won't load | `systemctl status husky-health` on the robot; Tailscale on your laptop |
| Lots of NO PUBLISHER right after boot | Wait a minute; the Husky's stack may still be starting |
| One row NO PUBLISHER | The topic name changed: `ros2 topic list \| grep <part of name>` |
| A service row NOT FOUND | The unit name changed: `systemctl list-units --type=service` |
| Dashboard shows old checks | The robot wasn't rebuilt or restarted, or the browser shows a cached page (reload) |
| Mode says Manual during navigation | The navigation topic, JSON key or state names changed; compare with `ros2 topic echo --once <topic> std_msgs/msg/String` |

The README's Troubleshooting section has more.

## Handoff notes

Open items as of the end of the internship:

- **Camera mux:** commented-out placeholder; needs the real unit name.
- **Mode priority:** GPS navigation wins over target tracking when both are on; confirm
  that's what the team wants.
- **Navigation package switch:** if GPS navigation moves to another package, update the
  mode rule and the **GPS navigation** service row (see "Add or change a mode").
- **Peplink WAN status (optional):** the dashboard can't tell whether the Peplink is on
  cellular or Wi-Fi WAN. Its local API could show that; it needs a read-only API login
  on the router, kept on the robot and never in this repo.
- **Dashboard traffic (optional):** each open dashboard pulls about 150 kbps from the
  robot. Compressing the API responses would cut that a lot.
- **Not yet confirmed outdoors:** that IMU 0 and IMU orientation stay green while the
  robot sits still (their "frozen" check), and the Steam Deck 3 topic name.
- **Repo ownership:** the repo is on a personal GitHub account. Transfer it to a team
  account, or add team members as collaborators, so changes can still be pushed.
