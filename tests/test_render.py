import unittest

from radar_capture.eventlog import EventLog
from radar_capture.render import render_frame
from radar_capture.scenarios import SimulationRunner


class RenderTests(unittest.TestCase):
    def test_frame_renders_nonblank(self):
        runner = SimulationRunner(event_log=EventLog())
        snap = None
        for _ in range(20):
            snap = runner.tick(1.0)
        img = render_frame(snap, 1280, 800)
        self.assertEqual(img.size, (1280, 800))
        colors = img.getcolors(maxcolors=1_000_000)
        self.assertGreater(len(colors), 30)  # zones, tracks, panels drawn


if __name__ == "__main__":
    unittest.main()
