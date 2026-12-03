"""Run the portable launcher with the real router and a synthetic KiCad input."""
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class RouteLauncherTest(unittest.TestCase):
    def test_writes_board_report_and_logs_under_a_path_with_spaces(self):
        if len(sys.argv) < 2 or not Path(sys.argv[1]).is_file():
            self.fail("Pass the path to the compiled router as the first argument.")
        router = Path(sys.argv[1]).resolve()
        with tempfile.TemporaryDirectory(prefix="copperline test ") as directory:
            board = Path(directory) / "test board.kicad_pcb"
            shutil.copyfile(ROOT / "fixtures" / "minimal.kicad_pcb", board)
            command = [sys.executable, str(ROOT / "route.py"), str(board),
                       "--router", str(router), "--threads", "1", "--timeout", "10"]
            proc = subprocess.run(command, capture_output=True, text=True, timeout=20)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            output = board.with_name("test board.routed.kicad_pcb")
            self.assertTrue(output.is_file())
            self.assertEqual(json.loads(output.with_suffix(".report.json").read_text(
                encoding="utf-8"))["schema"], "copperline/route-report/1")
            self.assertTrue(output.with_suffix(".stdout.txt").is_file())
            self.assertTrue(output.with_suffix(".stderr.txt").is_file())

    def test_refuses_to_overwrite_input(self):
        router = Path(sys.argv[1]).resolve()
        with tempfile.TemporaryDirectory(prefix="copperline test ") as directory:
            board = Path(directory) / "test board.kicad_pcb"
            original = (ROOT / "fixtures" / "minimal.kicad_pcb").read_bytes()
            board.write_bytes(original)
            proc = subprocess.run(
                [sys.executable, str(ROOT / "route.py"), str(board),
                 "--router", str(router), "--output", str(board)],
                capture_output=True, text=True, timeout=20)
            self.assertEqual(proc.returncode, 2)
            self.assertIn("distinct paths", proc.stderr)
            self.assertEqual(board.read_bytes(), original)


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])
