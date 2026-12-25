"""Run on a host with Python 3 and GCC. No STM32 hardware required."""
from pathlib import Path
import subprocess
import tempfile

here = Path(__file__).resolve().parent
source = here.parents[1] / "source"
includes = [
    "module/Daemon", "module/Dbus", "bsp/uart", "bsp/keyboard", "task/Chassis_Task",
    "module/control/PID", "module/control/toolBox", "module/control/KinematicSolution",
    "module/control/KinematicSolution/OmniAMecanum",
]
with tempfile.TemporaryDirectory() as temp:
    out = Path(temp)
    for name in ("main usart dma cmsis_os cmsis_os2 FreeRTOS task can_struct motor_DJI "
                 "IMUtool arm_math stm32h7xx").split():
        (out / (name + ".h")).touch()
    exe = out / "remote_loss.exe"
    subprocess.run(["gcc", "-std=c11", "-O2", "-I", str(out),
                    *["-I" + str(source / d) for d in includes],
                    str(here / "remote_loss.c"), "-lm", "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
