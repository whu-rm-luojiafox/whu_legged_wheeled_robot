"""Run board-independent regressions. Use --firmware to clean-build both boards too."""
import argparse
import csv
import sys
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
BOARD = ROOT / "src/chassis"
COMMON = ROOT / "src/common"
HOST = ROOT / "tests/host"


def run_tests(compiler):
    local = ROOT / "build/host-cc.txt"
    if not compiler and local.is_file():
        compiler = local.read_text(encoding="utf-8-sig").strip()
    cc = shutil.which(compiler or "gcc")
    if not cc:
        raise SystemExit("Host GCC or Clang required. Set CC or pass --cc <path>.")
    os.environ["PATH"] = str(Path(cc).parent) + os.pathsep + os.environ["PATH"]
    # These modules must compile without board drivers, CAN, or RTOS include paths.
    pure_includes = (HOST, COMMON / "include", COMMON / "protocols", BOARD / "application",
                     BOARD / "module", BOARD / "components/algorithm")
    pure_sources = [BOARD / "module" / f"chassis_{unit}.c" for unit in
                    ("contact", "collision", "climb", "motion", "reference")]
    subprocess.run([cc, "-std=c11", "-fsyntax-only", "-Werror=implicit-function-declaration",
                    "-fshort-enums", *("-I" + str(p) for p in pure_includes), *pure_sources], check=True)
    print("PASS: behavior modules without board or CAN headers", flush=True)

    includes = [HOST, COMMON / "bsp/boards", COMMON / "include", COMMON / "protocols", COMMON / "components/controller"]
    includes.extend(BOARD / name for name in (
        "service", "application", "module", "protocols", "service/can_service", "components/devices",
        "components/controller", "components/algorithm"))
    flags = [cc, "-std=c11", "-O2", "-fshort-enums", "-Wall", "-Werror=implicit-function-declaration",
             "-fno-strict-aliasing", *("-I" + str(p) for p in includes)]
    sources = [BOARD / name for name in (
        "module/chassis_command.c", "module/chassis_position.c", "module/chassis_reference.c",
        "module/chassis_motion.c", "module/chassis_climb.c", "module/chassis_collision.c",
        "module/chassis_step.c", "module/chassis_follow.c", "module/chassis_contact.c",
        "module/chassis_mode.c", "module/chassis_recovery.c", "module/chassis_control.c",
        "application/motor_cmd.c", "application/chassis_diagnostics.c", "application/chassis_tuning.c",
        "components/algorithm/chassis_leg_math.c", "components/algorithm/lqr.c",
        "components/controller/chassis_balance.c", "components/algorithm/user_lib.c")]
    sources.append(COMMON / "components/controller/pid.c")
    with tempfile.TemporaryDirectory() as tmp:
        for name, board, files in (("control", "CHASSIS", [HOST / "control.c", *sources]),
                                   ("uart52", "CHASSIS", [HOST / "uart.c"]),
                                   ("uart8", "GIMBAL", [HOST / "uart.c"])):
            exe = Path(tmp) / (name + ".exe")
            subprocess.run([*flags, "-DROBOT_BOARD_" + board, *files, "-lm", "-o", exe], check=True)
            if name == "control":
                dump, output = Path(tmp) / "startup.bin", Path(tmp) / "startup.csv"
                subprocess.run([exe, dump], check=True, timeout=15)
                subprocess.run([sys.executable, ROOT / "tools/chassis/startup_csv.py", dump, output], check=True)
                with output.open(encoding="utf-8-sig") as stream:
                    rows = list(csv.DictReader(stream))
                stages = [row["stage"] for row in rows]
                if list(dict.fromkeys(stages)) != ["SYNC", "SWING", "RETRACT", "BLEND", "IDLE"]:
                    raise RuntimeError(f"unexpected stages {set(stages)}")
                first = rows[stages.index("RETRACT")]
                if first["mit_ready"] != "15" or abs(float(first["left_ref_m"]) - .26) > 1e-6:
                    raise RuntimeError("unsynchronized retraction in exported trace")
            else:
                subprocess.run([exe], check=True, timeout=15)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--cc", default=os.getenv("CC"))
    parser.add_argument("--firmware", action="store_true")
    args = parser.parse_args()
    run_tests(args.cc)
    if args.firmware:
        for preset in ("chassis", "gimbal"):
            subprocess.run(["cmake", "--preset", preset], cwd=ROOT, check=True)
            subprocess.run(["cmake", "--build", "--preset", preset, "--clean-first"], cwd=ROOT, check=True)
