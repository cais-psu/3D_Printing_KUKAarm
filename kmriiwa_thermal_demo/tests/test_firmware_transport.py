"""Run the real W5100 state machine and bed sketch against register/clock fakes."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


class FirmwareTransportTests(unittest.TestCase):
    def test_transport_heater_lease_and_stall_guard(self):
        compiler = shutil.which("c++") or shutil.which("g++")
        self.assertIsNotNone(compiler, "A C++ compiler is required for firmware regressions")
        package = Path(__file__).resolve().parents[1]
        library = package / "firmware/libraries/KukaThermal/src"
        fixtures = package / "tests/firmware_host"
        with tempfile.TemporaryDirectory(prefix="kuka_firmware_host_") as directory:
            binary = Path(directory) / "regressions"
            command = [compiler, "-std=c++11", "-Wall", "-Wextra", "-Werror",
                       "-DKUKA_THERMAL_HOST_TEST", "-I", str(fixtures), "-I", str(library),
                       str(fixtures / "regressions.cpp"),
                       str(library / "CooperativeEthernet.cpp"),
                       str(library / "W5100IO.cpp"), str(library / "LoopGuard.cpp"),
                       "-o", str(binary)]
            build = subprocess.run(command, capture_output=True, text=True, timeout=60)
            self.assertEqual(build.returncode, 0, build.stdout + build.stderr)
            run = subprocess.run([str(binary)], capture_output=True, text=True, timeout=15)
            self.assertEqual(run.returncode, 0, run.stdout + run.stderr)
            self.assertIn("PASS", run.stdout)


if __name__ == "__main__":
    unittest.main()
