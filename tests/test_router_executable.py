"""Benchmark entry points must use the native executable name."""
import os
from pathlib import Path
import runpy
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]


class RouterExecutableTest(unittest.TestCase):
    def test_benchmarks_choose_native_router_name(self):
        expected = ROOT / "build" / ("router.exe" if os.name == "nt" else "router")
        for name in ("tools/long_run.py", "bench/gen/build_corpus.py",
                     "bench/gen/smoke_route.py"):
            with self.subTest(script=name):
                script = ROOT / name
                sys.path.insert(0, str(script.parent))
                try:
                    declared = runpy.run_path(str(script))["ROUTER"]
                finally:
                    sys.path.pop(0)
                self.assertEqual(Path(declared), expected)


if __name__ == "__main__":
    unittest.main()
