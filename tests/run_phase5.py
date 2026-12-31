"""Cross-compile the hand control tests and run on the library's Cortex-M4 simulator."""

import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
LIB = ROOT.parent / "Lib" / "XM430_STM_Library"
sys.dont_write_bytecode = True
sys.path.insert(0, str(LIB / "tests"))
from run_arm import execute


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default="arm-none-eabi-gcc")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="hand-control-") as directory:
        sources = sorted(ROOT.glob("My_*/*.c"))
        # Keep fault-injection scenarios reproducible when the board is retuned.
        idle = ["-DHAND_DXL_MODE_MASK=1", "-DHAND_DXL_MAX_HOLD_MA=0.0f",
                "-DHAND_DXL_MAX_CONSECUTIVE_ERRORS=1"]
        all_modes = ["-DHAND_DXL_MODE_MASK=7", "-DHAND_DXL_MAX_HOLD_MA=500.0f",
                     "-DHAND_DXL_MAX_CONSECUTIVE_ERRORS=2", "-DHAND_DXL_MAX_STALE_US=4300",
                     "-DHAND_DXL_ALLOW_TIMEOUT=0"]
        cases = [
            ("app", ["-DTEST_BUTTON_MONITOR", "-DAPP_BUTTON_ESTOP_ENABLE=0"]),
            ("app", ["-DTEST_BUTTON_BOOT"]),
            ("app", ["-DTEST_BUTTON_WAIT=500"]),
            ("app", ["-DTEST_BUTTON_ENABLE"]),
            ("app", ["-DTEST_BUTTON_WAIT=100"]),
            ("app", ["-DTEST_BUTTON_RUNNING"]),
            ("app", ["-DTEST_BUTTON_DEGRADED", *idle]),
            ("control", []), ("app", []),
            ("app", ["-DTEST_FIRST_CRC", "-DHAND_DXL_MODE_MASK=0"]),
            ("app", ["-DTEST_CRC_RECOVERY", *idle]),
            ("app", ["-DTEST_CRC_RECOVERY", *all_modes]),
            ("app", ["-DTEST_BOOT_FAULT"]),
            ("app", ["-DTEST_CAN_PRESSURE"]), ("app", ["-DTEST_BUS_OFF"]),
            ("app", ["-DTEST_CAN_RX_OVERRUN"]),
            ("app", ["-DTEST_CAN_RX_IRQ=CAN_DETAIL_RX_QUEUE_FULL"]),
            ("app", ["-DTEST_CAN_RX_IRQ=CAN_DETAIL_RX_READ_FAILED"]),
            ("recovery", ["-DHAND_DXL_MODE_MASK=3", "-DHAND_DXL_ALLOW_TIMEOUT=1",
                          "-DHAND_DXL_MAX_HOLD_MA=5.0f", "-DHAND_DXL_MAX_CONSECUTIVE_ERRORS=1"]),
            ("recovery", ["-DTEST_HOLD_LIMIT", *all_modes]),
        ]
        for name, policy in cases:
            print("Testing", name, *policy, flush=True)
            target = Path(directory) / (name + ".elf")
            subprocess.run([
                args.cc, *policy, "-std=c11", "-mcpu=cortex-m4", "-mthumb", "-mfloat-abi=hard",
                "-mfpu=fpv4-sp-d16", "-O2", "-Wall", "-Wextra", "-Werror",
                "-fshort-enums", "-funsigned-char", "-ffunction-sections", "-fdata-sections",
                "-IMy_App", "-IMy_CANBus", "-IMy_Hand", "-IMy_Finger", "-IMy_TrajGen", "-IMy_ForceGen",
                "-I" + str(LIB), "-I" + str(LIB / "tests/hal"),
                *[str(LIB / src) for src in ("dxl_protocol2.c", "dxl_port_stm32.c",
                                             "dxl_bus.c", "dxl_instruction.c", "xm430.c", "tests/hal/fake.c")],
                *sources, f"tests/test_{name}.c",
                "-nostartfiles", "-Wl,--gc-sections,-e,main", "-specs=nosys.specs",
                "-lm", "-lc", "-lgcc", "-o", str(target),
            ], cwd=ROOT, check=True)
            execute(target)


if __name__ == "__main__":
    run()
