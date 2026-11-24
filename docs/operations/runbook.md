# Competition Runbook

These are the commands we use on the installed robot for field testing, radio modes and log retrieval. The names refer to the installed services. The [setup guide](../setup.md) covers dependencies and manual startup. The [systemd examples](../../config/pi5/#optional-systemd-setup-on-a-separate-pi) use separate service names for rebuilding.

## Manual startup

The original-motor application starts with:

```bash
python3 src/previous-version/src/tests/perception_web_test.py
```

The manual command uses the validation-build defaults. To reproduce a run, read the additional flags from `argv` in its manifest and apply them to the matching source revision. That revision supplies the defaults for omitted flags.

The [west-bay field launcher](../../src/competition/run_clean_pair.py) starts the replacement-motor build with the tested bay configuration. Its [setup and run modes](../setup.md#competition-configuration) are documented separately from the earlier service below.

## Systemd Service

The service is `midcmbfol.service`.

Status:

```bash
systemctl status midcmbfol.service --no-pager
```

Start/stop/restart:

```bash
sudo systemctl start midcmbfol.service
sudo systemctl stop midcmbfol.service
sudo systemctl restart midcmbfol.service
```

Follow logs:

```bash
journalctl -u midcmbfol.service -f
```

Enable autostart at boot:

```bash
sudo systemctl enable midcmbfol.service
```

Enable and start immediately:

```bash
sudo systemctl enable --now midcmbfol.service
```

Disable autostart:

```bash
sudo systemctl disable midcmbfol.service
```

The recorded service used these paths.

```text
WorkingDirectory=/home/carl/fe-26
ExecStart=/usr/local/bin/run_midcmbfol.sh
```

The wrapper activated the robot virtual environment, sourced ROS Jazzy, selected the local camera libraries and passed the following arguments to the runner.

```bash
python3 src/previous-version/src/tests/perception_web_test.py --navigation-party-mode
```

Party Mode changes obstacle confirmation and corner holds. Check the unit and wrapper on the robot before comparing a service run with a manual run. The [flag guide](main-script-flags.md#startup-mode-and-deadman) covers the physical start input.

## Competition and development radio modes

The radio controls are independent of `midcmbfol.service`. Use a local console or wired connection when switching to competition mode, because the command cuts a Wi-Fi connection. The [platform files](../../config/pi5/#restoring-the-radio-controls) include the two helpers and their boot service.

```bash
sudo competition-mode
rfkill list
systemctl is-enabled competition-radio-off.service
```

Check for both Wi-Fi and Bluetooth in the blocked state and for `enabled` on the boot service. The helper continues when `systemctl enable` or the NetworkManager command fails, so its final message cannot confirm both settings. If the radios are blocked but the unit is disabled, enable `competition-radio-off.service` explicitly and check again. Check both states after the next boot before starting an autonomous run.

To restore the development state, run the reverse helper and check the corresponding state.

```bash
sudo dev-mode
rfkill list
nmcli radio
systemctl is-enabled competition-radio-off.service
```

The development state has the boot service disabled and both radio blocks cleared. A hardware block reported by `rfkill` must be resolved separately on the device.

## Web UI Modes

Default portal:

```text
http://<robot-ip>:8080/
```

Portal behavior:

- Start Lite WebUI: enables Lite stream and disables Full stream.
- Start Full WebUI: enables Full stream and disables Lite stream.
- Camera Preview: toggles `/camera.jpg` generation separately.

For driving tests:

- Use Lite WebUI when you need live map/status.
- Leave Full WebUI off during high-speed testing: it has previously triggered stale-command speed caps.
- Enable camera preview only when the test needs it; image encoding adds processing load.

Relevant flags:

```bash
--port 8080
--stream-rate 25.0
--web-payload-refresh-hz 10.0
--camera-web-debug
--camera-web-debug-fps 4.0
--camera-web-debug-scale 0.55
--camera-web-debug-quality 72
```

For demo screen recording with less performance impact:

```bash
--stream-rate 8 \
--web-payload-refresh-hz 2 \
--camera-web-debug-fps 2 \
--camera-web-debug-scale 0.40 \
--camera-web-debug-quality 55
```

The service can run with no browser connected. These views are diagnostic tools, not a requirement for autonomous driving.

## Basic Field Workflow

Before a competition run:

1. Stop manual test processes.
2. Enable autostart if wanted:

   ```bash
   sudo systemctl enable midcmbfol.service
   ```

3. Select competition radio mode and verify both states using the [local-console procedure](#competition-and-development-radio-modes).

4. Reboot or start service:

   ```bash
   sudo systemctl restart midcmbfol.service
   ```

5. Check status:

   ```bash
   systemctl status midcmbfol.service --no-pager
   ```

6. Use the physical start/deadman flow. The default deadman source is `physical`.

For development after competition:

```bash
sudo dev-mode
sudo systemctl stop midcmbfol.service
```

## Logs

Current run logs are under:

```text
logs/latest/
```

Each run has a timestamped directory:

```text
logs/YYYY-MM-DD_HH-MM-SS/
```

Find the supplied arguments and the emitted log paths:

```bash
cat logs/latest/run_manifest.json
```

Check log folder size:

```bash
du -sb logs
```

Important CSVs:

- `drive_debug.csv`: drive loop, navigation, speed caps, holds, parking, collision supervisor, LiDAR correction summary.
- `lidar_scan_debug.csv`: LiDAR processing and timing details.
- `camera_color_debug.csv`: camera color classifier details.
- `obstacle_slot_debug.csv`: obstacle slot detection evidence.

Do not delete recent logs before extracting the manifest and any run data you may need later.
