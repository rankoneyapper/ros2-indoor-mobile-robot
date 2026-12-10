import argparse
import json
import math
from pathlib import Path
import shlex
import subprocess
import sys
import time
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import lidar_viewer as viewer


def message():
    return dict(angle_min=0.0, angle_increment=math.pi / 2,
                range_min=0.05, range_max=12.0,
                ranges=[1.0, None, 8.0, float('inf'), -1, 20, float('nan')])


def args():
    return argparse.Namespace(demo=False, host='pi', remote_script='~/lidar_streamer.py')


class ScanTests(unittest.TestCase):
    def test_space_toggles_one_metre_view(self):
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.backend_bases import KeyEvent

        fig, ax = plt.subplots()
        try:
            ax.set(xlim=(-5, 5), ylim=(-5, 5))
            viewer.install_zoom_toggle(fig, 5)
            fig.canvas.callbacks.process('key_press_event', KeyEvent('key_press_event', fig.canvas, key=' '))
            self.assertEqual(ax.get_xlim(), (-0.5, 0.5))
            self.assertEqual(ax.get_ylim(), (-0.5, 0.5))
            fig.canvas.callbacks.process('key_press_event', KeyEvent('key_press_event', fig.canvas, key=' '))
            self.assertEqual(ax.get_xlim(), (-5, 5))
            self.assertEqual(ax.get_ylim(), (-5, 5))
        finally:
            plt.close(fig)

    def test_indices_and_far_returns(self):
        scan = viewer.parse_scan(message())
        self.assertEqual(scan.valid.tolist(), [True, False, True, False, False, False, False])
        points, rays = viewer.geometry(scan, 5)
        np.testing.assert_allclose(points, [[0, 1], [0, -8]], atol=1e-10)
        self.assertEqual(rays.shape, (5, 2, 2))
        np.testing.assert_allclose(rays[0], [[0, 0], [-5, 0]], atol=1e-10)
        np.testing.assert_allclose(np.linalg.norm(rays[:, 1], axis=1), 5)

    def test_changed_size_and_empty_geometry(self):
        data = message()
        data['ranges'] = [None]
        scan = viewer.parse_scan(data)
        self.assertEqual(viewer.geometry(scan, 5)[0].shape, (0, 2))
        data['ranges'] = [1, 2]
        self.assertEqual(viewer.geometry(viewer.parse_scan(data), 5)[1].shape, (0, 2, 2))

    def test_bad_metadata(self):
        for key, value in [('angle_increment', 0), ('angle_min', math.inf),
                           ('range_min', -1), ('range_max', 0), ('ranges', []),
                           ('ranges', ['x']), ('ranges', [True]), ('frame_id', 2)]:
            with self.subTest(key=key, value=value):
                data = message()
                data[key] = value
                with self.assertRaises(ValueError):
                    viewer.parse_scan(data)

    def test_remote_quoting(self):
        command_args = args()
        command_args.remote_script = '~/a folder/$(touch BAD).py'
        command = viewer.ssh_command(command_args)
        self.assertEqual(command[0], 'ssh')
        outer = shlex.split(command[-1])
        self.assertEqual(outer[:2], ['bash', '-lc'])
        self.assertIn('"$HOME"/', outer[2])
        self.assertIn("'a folder/$(touch BAD).py'", outer[2])

    def test_demo_strict_json(self):
        data = viewer.demo_scan(0)
        json.dumps(data, allow_nan=False)
        scan = viewer.parse_scan(data)
        self.assertTrue(scan.valid.any())
        self.assertTrue((~scan.valid).any())


class SourceTests(unittest.TestCase):
    def wait_for(self, predicate):
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.01)
        self.fail('source did not reach expected state')

    def test_malformed_stderr_and_eof(self):
        data = viewer.demo_scan(0)
        code = ('import sys; print("bad json"); print(' + repr(json.dumps(data)) + '); '
                'print("example diagnostic", file=sys.stderr)')
        source = viewer.Source(args())
        with patch.object(viewer, 'ssh_command', return_value=[sys.executable, '-u', '-c', code]):
            source.start()
            try:
                self.wait_for(lambda: source.snapshot()[1].startswith('Disconnected'))
                latest, status, error, rate, bad = source.snapshot()
                self.assertIsNotNone(latest)
                self.assertEqual(bad, 1)
                self.assertIn('example diagnostic', error)
                self.assertIn('exit 0', status)
            finally:
                source.close()
        self.assertTrue(all(not t.is_alive() for t in source.threads))

    def test_close_blocked_reader(self):
        source = viewer.Source(args())
        with patch.object(viewer, 'ssh_command', return_value=[sys.executable, '-u', '-c',
                         'import sys; sys.stdin.read()']):
            source.start()
            self.wait_for(lambda: source.proc is not None)
            source.close()
        self.assertIsNotNone(source.proc.poll())
        self.assertTrue(all(not t.is_alive() for t in source.threads))


if __name__ == '__main__':
    unittest.main()
