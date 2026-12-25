"""Run with Python and MinGW GCC (Mahony_invSqrt expects a 32-bit long)."""
from pathlib import Path
import subprocess
import tempfile

here = Path(__file__).resolve().parent
source = here.parents[1] / "source"
imu = source / "module/IMU"
with tempfile.TemporaryDirectory() as temp:
    out = Path(temp)
    (out / "dsp").mkdir()
    for name in "main cmsis_os BMI088driver gpio tim FreeRTOS task arm_math dsp/fast_math_functions".split():
        (out / (name + ".h")).touch()
    exe = out / "imu_bias.exe"
    subprocess.run(["gcc", "-std=c11", "-O2", "-fno-strict-aliasing", "-I", str(out),
                    "-I", str(source), "-I", str(imu), "-I", str(imu / "Mahony"),
                    str(here / "imu_bias.c"), "-lm", "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
