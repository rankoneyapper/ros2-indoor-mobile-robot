#!/usr/bin/env python3
"""ROS-free Mac lidar viewer: JSON scans over SSH or a built-in demo."""
from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
import shlex
import subprocess
import sys
import threading
import time

import numpy as np


@dataclass(frozen=True)
class Scan:
    angles: np.ndarray
    ranges: np.ndarray
    valid: np.ndarray
    frame: str


def parse_scan(data):
    if not isinstance(data, dict):
        raise ValueError('scan must be a JSON object')
    def number(key):
        value = data[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f'{key} must be a number')
        value = float(value)
        if not math.isfinite(value):
            raise ValueError(f'{key} must be finite')
        return value
    try:
        amin, step = number('angle_min'), number('angle_increment')
        rmin, rmax = number('range_min'), number('range_max')
        values = data['ranges']
        if step == 0 or rmin < 0 or rmax <= rmin:
            raise ValueError('invalid angle increment or range limits')
        if not isinstance(values, list) or not 1 <= len(values) <= 100_000:
            raise ValueError('ranges must contain 1–100000 entries')
        if any(v is not None and (isinstance(v, bool) or not isinstance(v, (int, float))) for v in values):
            raise ValueError('ranges entries must be numbers or null')
        ranges = np.array([np.nan if v is None else v for v in values], dtype=float)
        angles = amin + np.arange(len(ranges)) * step
        if not np.isfinite(angles).all():
            raise ValueError('computed angles are not finite')
        valid = np.isfinite(ranges) & (ranges >= rmin) & (ranges <= rmax)
        frame = data.get('frame_id', 'laser')
        if not isinstance(frame, str):
            raise ValueError('frame_id must be text')
        return Scan(angles, ranges, valid, frame)
    except (KeyError, TypeError, OverflowError) as exc:
        raise ValueError(f'invalid scan: {exc}') from exc


def geometry(scan, radius):
    """Forward (+X in ROS) is up; left (+Y in ROS) is left on screen."""
    directions = np.column_stack((-np.sin(scan.angles), np.cos(scan.angles)))
    points = directions[scan.valid] * scan.ranges[scan.valid, None]
    ends = directions[~scan.valid] * radius
    rays = np.stack((np.zeros_like(ends), ends), axis=1)
    return points, rays


def remote_path(path):
    if path == '~':
        return '"$HOME"'
    if path.startswith('~/'):
        return '"$HOME"/' + shlex.quote(path[2:])
    return shlex.quote(path)


def ssh_command(args):
    script = ('source /opt/ros/jazzy/setup.bash && '
              'source "$HOME/ros2_ws/install/setup.bash" && '
              'exec python3 -u ' + remote_path(args.remote_script))
    return ['ssh', '-T', '-o', 'BatchMode=no', '-o', 'PasswordAuthentication=yes', '-o', 'KbdInteractiveAuthentication=yes', '-o', 'ConnectTimeout=10',
            '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=2',
            args.host, 'bash -lc ' + shlex.quote(script)]


def demo_scan(t):
    count = 1080
    angles = -math.pi + np.arange(count) * (2 * math.pi / count)
    # Square room, plus a moving circular object.
    distance = 3.5 / np.maximum(np.abs(np.cos(angles)), np.abs(np.sin(angles)))
    cx, cy = 1.5, 0.8 * math.sin(t * 0.7)
    projection = cx * np.cos(angles) + cy * np.sin(angles)
    disc = projection ** 2 - (cx * cx + cy * cy - 0.35 ** 2)
    hits = (disc >= 0) & (projection > 0)
    distance[hits] = np.minimum(distance[hits], projection[hits] - np.sqrt(disc[hits]))
    missing = (angles > -1.2) & (angles < -0.7 + 0.1 * math.sin(t))
    values = distance.tolist()
    for i in np.flatnonzero(missing):
        values[i] = None
    return dict(timestamp=dict(sec=int(t), nanosec=int(t % 1 * 1e9)),
                frame_id='laser (demo)', angle_min=-math.pi,
                angle_increment=2 * math.pi / count, range_min=0.05,
                range_max=12.0, ranges=values)


class Source:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.latest = None
        self.sequence = 0
        self.arrivals = deque(maxlen=100)
        self.status = 'Starting demo' if args.demo else 'Connecting'
        self.error = ''
        self.bad = 0
        self.proc = None
        self.threads = []

    def publish(self, scan):
        with self.lock:
            now = time.monotonic()
            self.sequence += 1
            self.latest = (self.sequence, scan, now)
            self.arrivals.append(now)
            self.status = 'Demo' if self.args.demo else 'Receiving'

    def snapshot(self):
        with self.lock:
            rate = ((len(self.arrivals) - 1) / (self.arrivals[-1] - self.arrivals[0])
                    if len(self.arrivals) > 1 and self.arrivals[-1] > self.arrivals[0] else 0)
            return self.latest, self.status, self.error, rate, self.bad

    def start(self):
        worker = threading.Thread(target=self.run, daemon=True, name='scan-reader')
        self.threads.append(worker)
        worker.start()

    def run(self):
        try:
            if self.args.demo:
                start = time.monotonic()
                while not self.stop.is_set():
                    self.publish(parse_scan(demo_scan(time.monotonic() - start)))
                    self.stop.wait(1 / 7.27)
                return
            proc = subprocess.Popen(ssh_command(self.args), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                    stderr=subprocess.PIPE, text=True, encoding='utf-8', errors='replace')
            with self.lock:
                self.proc = proc
            if self.stop.is_set():
                proc.terminate()
                return
            worker = threading.Thread(target=self.read_errors, args=(proc,), daemon=True, name='ssh-stderr')
            self.threads.append(worker)
            worker.start()
            while not self.stop.is_set():
                line = proc.stdout.readline(4_000_001)
                if not line:
                    break
                if len(line) > 4_000_000:
                    raise ValueError('scan line exceeds 4 MB')
                if not line.strip():
                    continue
                try:
                    scan = parse_scan(json.loads(line))
                except (ValueError, RecursionError) as exc:
                    with self.lock:
                        self.bad += 1
                        self.error = f'Skipped malformed scan: {exc}'[:250]
                    continue
                self.publish(scan)
            code = proc.wait(timeout=3)
            with self.lock:
                self.status = f'Disconnected (SSH exit {code})'
        except Exception as exc:
            with self.lock:
                self.status = 'Error'
                self.error = str(exc)[:250]
        finally:
            if self.proc is not None and self.proc.poll() is None:
                self.proc.terminate()
                try:
                    self.proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    self.proc.wait()

    def read_errors(self, proc):
        for line in proc.stderr:
            if line.strip():
                print(line.rstrip(), file=sys.stderr)
                with self.lock:
                    self.error = line.strip()[-250:]

    def close(self):
        self.stop.set()
        with self.lock:
            proc = self.proc
        if proc is not None and proc.poll() is None:
            if proc.stdin:
                proc.stdin.close()
            proc.terminate()
        for worker in list(self.threads):
            worker.join(timeout=4)
        if proc is not None:
            if proc.poll() is None:
                proc.kill()
                proc.wait(timeout=2)
            for stream in (proc.stdin, proc.stdout, proc.stderr):
                if stream:
                    stream.close()


def build_plot(args):
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    fig, ax = plt.subplots(figsize=(8, 8))
    fig.subplots_adjust(bottom=0.17, top=0.89)
    ax.set(xlim=(-args.radius, args.radius), ylim=(-args.radius, args.radius),
           xlabel='Left / right (m)', ylabel='Forward / backward (m)',
           title='Live lidar · laser-frame forward is up')
    ax.set_aspect('equal')
    ax.grid(alpha=0.25)
    rays = LineCollection([], colors='red', alpha=args.ray_alpha, linewidths=0.6,
                          label='No usable measurement', zorder=1)
    ax.add_collection(rays)
    points = ax.scatter([], [], s=5, color='#1674bd', label='Measured return', zorder=3)
    ax.scatter([0], [0], color='#f19526', marker='^', s=65, zorder=4, label='Lidar')
    ax.legend(loc='upper right', fontsize=8)
    status = fig.text(0.1, 0.065, 'Connecting', fontsize=10)
    detail = fig.text(0.1, 0.025, '', fontsize=8, color='#555555')
    return fig, points, rays, status, detail


def install_zoom_toggle(fig, normal_radius):
    """Space switches between the configured view and a 1 m wide view."""
    ax = fig.axes[0]
    zoomed = False

    def on_key(event):
        nonlocal zoomed
        if event.key not in (' ', 'space'):
            return
        zoomed = not zoomed
        radius = 0.5 if zoomed else normal_radius
        ax.set_xlim(-radius, radius)
        ax.set_ylim(-radius, radius)
        fig.canvas.draw_idle()

    fig.canvas.mpl_connect('key_press_event', on_key)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--demo', action='store_true')
    parser.add_argument('--host', default='dreamstart@raspberrypi.local')
    parser.add_argument('--remote-script', default='~/lidar_streamer.py')
    parser.add_argument('--radius', type=float, default=5)
    parser.add_argument('--ray-alpha', type=float, default=0.08)
    parser.add_argument('--stale-after', type=float, default=1)
    parser.add_argument('--snapshot', type=Path, help='Save one demo image without a GUI (requires --demo)')
    args = parser.parse_args(argv)
    if not math.isfinite(args.radius) or args.radius <= 0:
        parser.error('--radius must be finite and positive')
    if not 0 <= args.ray_alpha <= 1:
        parser.error('--ray-alpha must be between 0 and 1')
    if not math.isfinite(args.stale_after) or args.stale_after <= 0:
        parser.error('--stale-after must be finite and positive')
    if not args.host or args.host.startswith('-') or any(c.isspace() for c in args.host):
        parser.error('--host must be an SSH hostname or user@hostname')
    if args.snapshot and not args.demo:
        parser.error('--snapshot requires --demo')
    if args.snapshot:
        import matplotlib
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    fig, points, rays, status, detail = build_plot(args)
    if not args.snapshot:
        install_zoom_toggle(fig, args.radius)
    if args.snapshot:
        scan = parse_scan(demo_scan(0))
        xy, segments = geometry(scan, args.radius)
        points.set_offsets(xy)
        rays.set_segments(segments)
        status.set_text('DEMO · simulated scans at 7.27 Hz')
        detail.set_text('Red rays: no usable measurement; not confirmed free space or obstacles.')
        fig.savefig(args.snapshot, dpi=160)
        plt.close(fig)
        return 0
    if not args.demo:
        print(f'Connecting by SSH to {args.host}. Enter the Pi password in this terminal if prompted.',
              file=sys.stderr, flush=True)
    source = Source(args)
    last_sequence = 0
    def update(_):
        nonlocal last_sequence
        latest, state, error, rate, bad = source.snapshot()
        age = time.monotonic() - latest[2] if latest else None
        stale = age is not None and age > args.stale_after
        if latest and latest[0] != last_sequence:
            xy, segments = geometry(latest[1], args.radius)
            points.set_offsets(xy)
            rays.set_segments(segments)
            last_sequence = latest[0]
        points.set_alpha(0.3 if stale else 1)
        rays.set_alpha(args.ray_alpha * (0.3 if stale else 1))
        text = f'{state} · {rate:.2f} scans/s'
        if latest:
            text += f' · received {age:.2f}s ago · {latest[1].frame}'
        if stale:
            text += ' · STALE'
        if bad:
            text += f' · skipped {bad}'
        status.set_text(text)
        status.set_color('firebrick' if stale or state == 'Error' or state.startswith('Disconnected') else '#222222')
        detail.set_text(error[:110] if error else 'Red rays = no usable measurement. Range beyond view is clipped.')
        return points, rays, status, detail
    fig.canvas.mpl_connect('close_event', lambda _: source.close())
    animation = FuncAnimation(fig, update, interval=50, cache_frame_data=False)
    source.start()
    try:
        plt.show()
    except KeyboardInterrupt:
        plt.close(fig)
    finally:
        animation.event_source.stop() if animation.event_source else None
        source.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
