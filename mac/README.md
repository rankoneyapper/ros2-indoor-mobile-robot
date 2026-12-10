# Mac live lidar viewer

Python 3.10+ is required. ROS is not required on the Mac.

From the repository's `mac/` directory, open Terminal:

```bash
cd /Users/jcw2016/PycharmProjects/ros2-indoor-mobile-robot/mac
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r requirements.txt
python3 lidar_viewer.py --demo
```

If Python reports missing GUI/Tk support, use a Python installation with a functioning Matplotlib GUI backend, such as the macOS installer from python.org, or configure a Qt backend. PyCharm users should run this script normally with the virtual environment interpreter and an external plot window.

## Display

Blue points are valid measured returns. Translucent red rays mean **no usable measurement** in that sampled direction, not an obstacle or confirmed clear space. Rays extend to the chosen display radius. All invalid indices retain their original angles. Valid readings beyond the display radius are clipped and do not become red rays. Adjacent red rays may visually blend into a sector.

The lidar is at the orange marker. Laser-frame +X (forward) is up and +Y (left) is left; this need not match the robot's physical forward direction. The plot is one current scan, not a map or accumulated history. Data older than one second is labelled STALE and faded. Age is measured locally since receipt; it does not measure end-to-end network latency. The displayed rate is a rolling average of accepted scans.

With the plot window focused, press **Space** to switch between the normal view and a zoomed view that is 1 metre across (0.5 m from the lidar in each direction). Press Space again to return to the normal view. `--radius` sets the normal view's distance from the centre to each edge.

```bash
python3 lidar_viewer.py --demo --radius 6 --ray-alpha 0.05
```

Demo scans simulate a square room, a moving object, and a missing angular sector at approximately 7.27 Hz.

## Live connection

Copy `pi/lidar_streamer.py` from the repository to `~/lidar_streamer.py` on the Pi. ROS 2 Jazzy and `sllidar_ros2` must already be installed there.

First verify SSH from a Mac terminal:

```bash
ssh dreamstart@raspberrypi.local
```

Accept the host key only after verifying the target. Exit that session. The viewer uses SSH without a terminal; an existing SSH key or password prompt in the launching terminal can authenticate it.

The streamer reuses an existing `/scan` publisher. If none is found after a short discovery wait, it starts the A1 driver with its configured by-id serial port. Then, on the Mac:

```bash
python3 lidar_viewer.py --host dreamstart@raspberrypi.local --radius 5
```

Options include `--remote-script '~/lidar_streamer.py'`, `--ray-alpha 0.08`, and `--stale-after 1`. Quote a `~/...` remote script argument so the Mac shell does not expand it locally. SSH aliases configured in `~/.ssh/config` can also be supplied as the host. The application explicitly sources `/opt/ros/jazzy/setup.bash` and `~/ros2_ws/install/setup.bash` on the Pi, then executes the streamer using `python3 -u`.

The Mac keeps only the latest accepted scan. SSH stdout is data; stderr is drained separately for diagnostics. Malformed lines are skipped and counted. On disconnection, the last scan remains visible, is labelled disconnected, and fades after the stale interval. There is no automatic reconnect: close and restart the viewer.

Closing the plot or pressing Ctrl+C stops this viewer's SSH connection. It does not issue commands to stop the lidar driver or other ROS subscribers. Remote subscriber cleanup depends on the streamer following the shutdown contract below.

## Pi streamer contract

The streamer subscribes to `/scan` with sensor-data-compatible QoS (best effort, volatile) and a depth-1 queue. It does not open the lidar serial port itself; when needed, it starts a single detached driver process. It emits one complete JSON object per line to stdout; diagnostics go to stderr. Each line is under 4 MB.

```json
{"timestamp":{"sec":1796571827,"nanosec":704845543},"frame_id":"laser","angle_min":-3.1415927,"angle_increment":0.0058231563,"range_min":0.05,"range_max":12.0,"ranges":[2.412,null,1.25]}
```

- `timestamp` comes from the ROS header. The Mac currently treats it as informational and uses local monotonic receipt time for freshness.
- Angles (radians), range bounds (metres), and ranges must all come from the **same LaserScan message**.
- Index `i` corresponds to `angle_min + i * angle_increment`.
- Preserve every array index, replacing NaN, infinity, and unusable/out-of-range distances with JSON `null`. Use strict JSON serialization (`allow_nan=False`). Never delete invalid entries.
- `angle_increment` must be finite and nonzero. Bounds must satisfy `0 <= range_min < range_max`; bounds and `angle_min` must be finite. Supply 1–100000 range entries.
- The example has only three entries for readability; actual scans should include the entire array.
- The streamer stops on a broken stdout pipe, SIGINT/SIGTERM, or stdin EOF, including when scans have stopped. The viewer holds a dedicated SSH stdin pipe open during the session and closes it on shutdown. The detached driver continues running when the viewer closes. Verify this lifecycle on the actual Pi before relying on it.

## Checks and headless preview

```bash
python3 -m unittest discover -s tests -v
python3 lidar_viewer.py --demo --snapshot demo.png
```

The snapshot exercises the same validation and geometry path as live mode. Live end-to-end operation requires actual Mac/Pi testing.
