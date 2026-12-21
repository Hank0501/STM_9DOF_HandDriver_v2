"""Cross-compile the hand control tests and run on the library's Cortex-M4 simulator."""

import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
LIB = ROOT.parents[1] / "Lib" / "XM430_STM_Library"
sys.dont_write_bytecode = True
sys.path.insert(0, str(LIB / "tests"))
from run_arm import execute


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default="arm-none-eabi-gcc")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="hand-control-") as directory:
        target = Path(directory) / "control.elf"
        subprocess.run([
            args.cc, "-std=c11", "-mcpu=cortex-m4", "-mthumb", "-mfloat-abi=hard",
            "-mfpu=fpv4-sp-d16", "-O2", "-Wall", "-Wextra", "-Werror",
            "-fshort-enums", "-funsigned-char", "-ffunction-sections", "-fdata-sections",
            "-ICore/Inc", "-IMy_Finger", "-IMy_TrajGen", "-IMy_ForceGen",
            "-I" + str(LIB), "-I" + str(LIB / "tests/hal"),
            *[str(LIB / src) for src in ("dxl_protocol2.c", "dxl_port_stm32.c",
                                         "dxl_bus.c", "dxl_instruction.c", "xm430.c", "tests/hal/fake.c")],
            "Core/Src/hand_control.c", "Core/Src/hand_feedback.c", "My_Finger/finger_control.c", "tests/test_control.c",
            "-nostartfiles", "-Wl,--gc-sections,-e,main", "-specs=nosys.specs",
            "-lm", "-lc", "-lgcc", "-o", str(target),
        ], cwd=ROOT, check=True)
        execute(target)


if __name__ == "__main__":
    run()
