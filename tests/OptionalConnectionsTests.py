"""Bounded Native resets with missing manual lane-exit assignments."""
import struct
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from traffic_rl_env import TrafficLightEnv


def road_png(path):
    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))
    header = struct.pack(">IIBBBBB", 500, 500, 8, 2, 0, 0, 0)
    pixels = (b"\0" + b"\xff\0\0" * 500) * 500
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) + chunk(b"IDAT", zlib.compress(pixels)) + chunk(b"IEND", b""))


class OptionalConnectionsTests(unittest.TestCase):
    def test_missing_connections_warn_each_reset_and_allow_steps(self):
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary)
            road_png(folder / "map.png")
            (folder / "network.nodes").write_text(
                "TRAFFIC_NODES 5 3 2 1\n"
                "15 250 1 .01 3 0 0 0 0 12\n"
                "250 250 0 0 3 0 0 0 0 12\n"
                "485 250 0 0 3 0 0 1 0 12\n"
                "0 1 5 8 1 1 1 0 0 0 0 0 0 0\n\n\n\n"
                "1 2 5 8 1 1 1 0 0 0 0 0 0 0\n\n\n\n",
                encoding="utf-8",
            )
            signals = ROOT / "tests/fixtures/directional-signals/custom-map.png.signals"
            with TrafficLightEnv(folder / "map.png", folder / "network.nodes", signals,
                                 folder / "dataset", duration=4, decision_interval=1,
                                 max_vehicles=2, min_rate=.01, max_rate=.01,
                                 tg=1, yellow=1, tr=1, min_green=1,
                                 observation_schema="legacy") as env:
                for seed in (41, 42, 43):
                    _, reset = env.reset(seed=seed)
                    self.assertEqual(reset["engine"], "Native")
                    self.assertTrue(reset.get("connection_warnings"))
                    self.assertTrue(any("Node 1" in issue for issue in reset["connection_warnings"]))
                    _, _, _, _, step = env.step(reset["group_count"])
                    self.assertGreater(step["time"], reset["time"])
                    self.assertNotIn("connection_warnings", step)


if __name__ == "__main__":
    unittest.main()
