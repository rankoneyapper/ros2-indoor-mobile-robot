# Mac live lidar viewer

Python 3.10+ is required. ROS is not required on the Mac.

Copy this folder into `/Users/jcw2016/PycharmProjects/ros2-indoor-mobile-robot`, then open Terminal:

```bash
cd /Users/jcw2016/PycharmProjects/ros2-indoor-mobile-robot/lidar_mac
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r requirements.txt
python3 live_lidar.py --demo
```

If Python reports missing GUI/Tk support, use a Python installation with a functioning Matplotlib GUI backend, such as the macOS installer from python.org, or configure a Qt backend. PyCharm users should run this script normally with the virtual environment interpreter and an external plot window.

## Display

Blue points are valid measured returns. Translucent red rays mean **no usable measurement** in that sampled direction, not an obstacle or confirmed clear space. Rays extend to the chosen display radius. All invalid indices retain their original angles. Valid readings beyond the display radius are clipped and do not become red rays. Adjacent red rays may visually blend into a sector.

The lidar is at the orange marker. Laser-frame +X (forward) is up and +Y (left) is left; this need not match the robot's physical forward direction. The plot is one current scan, not a map or accumulated history. Data older than one second is labelled STALE and faded. Age is measured locally since receipt; it does not measure end-to-end network latency. The displayed rate is a rolling average of accepted scans.

```bash
python3 live_lidar.py --demo --radius 6 --ray-alpha 0.05
```

Demo scans simulate a square room, a moving object, and a missing angular sector at approximately 7.27 Hz.

## Live connection (requires the future Pi streamer)

The Pi's `lidar_stream.py` has **not been supplied in this package**. Demo mode works immediately; live mode requires that script to be implemented using the contract below.

First verify SSH from a Mac terminal:

```bash
ssh dreamstart@raspberrypi.local
```

Accept the host key only after verifying the target. Exit that session. The viewer uses noninteractive SSH, so configure your SSH key/agent or existing SSH configuration first. It does not prompt for or store passwords. If key authentication is not set up, perform that step using your usual SSH workflow. A successful password-only interactive login is not sufficient for the viewer's BatchMode connection.

Leave the existing lidar driver running. Then, on the Mac:

```bash
python3 live_lidar.py --host dreamstart@raspberrypi.local --radius 5
```

Options include `--remote-script '~/lidar_stream.py'`, `--ray-alpha 0.08`, and `--stale-after 1`. Quote a `~/...` remote script argument so the Mac shell does not expand it locally. SSH aliases configured in `~/.ssh/config` can also be supplied as the host. The application explicitly sources `/opt/ros/jazzy/setup.bash` and `~/ros2_ws/install/setup.bash` on the Pi, then executes the streamer using `python3 -u`.

The Mac keeps only the latest accepted scan. SSH stdout is data; stderr is drained separately for diagnostics. Malformed lines are skipped and counted. On disconnection, the last scan remains visible, is labelled disconnected, and fades after the stale interval. There is no automatic reconnect: close and restart the viewer.

Closing the plot or pressing Ctrl+C stops this viewer's SSH connection. It does not issue commands to stop the lidar driver or other ROS subscribers. Remote subscriber cleanup depends on the streamer following the shutdown contract below.

## Pi streamer contract

Implement a ROS 2 subscriber to `/scan` with sensor-data-compatible QoS (best effort, volatile) and a small queue, e.g. depth 1. It must not open the lidar serial port or launch a driver. Emit one complete JSON object per line to stdout, flushing each line; diagnostics go to stderr. Each line must be under 4 MB.

```json
{"timestamp":{"sec":1796571827,"nanosec":704845543},"frame_id":"laser","angle_min":-3.1415927,"angle_increment":0.0058231563,"range_min":0.05,"range_max":12.0,"ranges":[2.412,null,1.25]}
```

- `timestamp` comes from the ROS header. The Mac currently treats it as informational and uses local monotonic receipt time for freshness.
- Angles (radians), range bounds (metres), and ranges must all come from the **same LaserScan message**.
- Index `i` corresponds to `angle_min + i * angle_increment`.
- Preserve every array index, replacing NaN, infinity, and unusable/out-of-range distances with JSON `null`. Use strict JSON serialization (`allow_nan=False`). Never delete invalid entries.
- `angle_increment` must be finite and nonzero. Bounds must satisfy `0 <= range_min < range_max`; bounds and `angle_min` must be finite. Supply 1–100000 range entries.
- The example has only three entries for readability; actual scans should include the entire array.
- The streamer must stop cleanly on broken stdout pipe and SIGINT/SIGTERM. It must also watch stdin for EOF in a background thread, request ROS shutdown, and exit even when scans have stopped. The viewer holds a dedicated SSH stdin pipe open during the session and closes it on shutdown. Do not use `ssh -n` or redirect the streamer stdin away from the SSH channel. Verify this lifecycle on the actual Pi before relying on it.

## Checks and headless preview

```bash
python3 -m unittest discover -s tests -v
python3 live_lidar.py --demo --snapshot demo.png
```

The snapshot exercises the same validation and geometry path as live mode. Live end-to-end operation requires the Pi streamer and actual Mac/Pi testing.