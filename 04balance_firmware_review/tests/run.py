"""Run board-independent regressions. Use --firmware to clean-build both boards too."""
import argparse
import csv
import re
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


def check_module_dependencies():
    """Keep the application responsible for wiring the chassis together."""
    app_headers = {p.name for p in (BOARD / "application").rglob("*.h")}
    forbidden = []
    for path in (BOARD / "module").rglob("*"):
        if path.suffix not in (".c", ".h"):
            continue
        for header in re.findall(r'^\s*#\s*include\s*[<"]([^>"]+)', path.read_text(encoding="utf-8-sig"), re.M):
            if Path(header).name in app_headers:
                forbidden.append(f"{path.relative_to(ROOT)} -> {header}")
    if forbidden:
        raise RuntimeError("Module includes an application header: " + ", ".join(forbidden))
    print("PASS: no application headers in chassis modules", flush=True)


def run_tests(compiler):
    check_module_dependencies()
    local = ROOT / "build/host-cc.txt"
    if not compiler and local.is_file():
        compiler = local.read_text(encoding="utf-8-sig").strip()
    cc = shutil.which(compiler or "gcc")
    if not cc:
        raise SystemExit("Host GCC or Clang required. Set CC or pass --cc <path>.")
    os.environ["PATH"] = str(Path(cc).parent) + os.pathsep + os.environ["PATH"]
    modules = [BOARD / "module" / name for name in ("state", "motion", "estimation", "behavior", "control")]
    # Compile portable modules with neither application nor hardware include directories.
    pure_includes = [HOST, COMMON / "include", COMMON / "protocols", BOARD / "config",
                     BOARD / "components/algorithm", *modules]
    pure_sources = [BOARD / "module" / f"{unit}.c" for unit in (
        "estimation/chassis_contact", "behavior/chassis_collision", "behavior/chassis_climb",
        "motion/chassis_motion", "motion/chassis_position", "motion/chassis_follow",
        "control/chassis_reference", "state/chassis_command")]
    subprocess.run([cc, "-std=c11", "-fsyntax-only", "-Werror=implicit-function-declaration",
                    "-fshort-enums", *("-I" + str(p) for p in pure_includes), *pure_sources], check=True)
    print("PASS: behavior modules without board or CAN headers", flush=True)

    includes = [HOST, COMMON / "bsp/boards", COMMON / "include", COMMON / "protocols", COMMON / "components/controller"]
    includes.extend(BOARD / name for name in (
        "service", "application/runtime", "application/communication", "config", "protocols", "service/can_service", "components/devices",
        "components/controller", "components/algorithm"))
    includes.extend(modules)
    flags = [cc, "-std=c11", "-O2", "-fshort-enums", "-Wall", "-Werror=implicit-function-declaration",
             "-fno-strict-aliasing", *("-I" + str(p) for p in includes)]
    sources = [BOARD / name for name in (
        "module/state/chassis_command.c", "module/motion/chassis_position.c", "module/control/chassis_reference.c",
        "module/motion/chassis_motion.c", "module/behavior/chassis_climb.c", "module/behavior/chassis_collision.c",
        "application/runtime/chassis_step.c", "module/motion/chassis_follow.c", "module/estimation/chassis_contact.c",
        "module/behavior/chassis_mode.c", "module/behavior/chassis_recovery.c", "module/control/chassis_control.c",
        "service/motor_cmd.c", "application/runtime/chassis_diagnostics.c", "config/chassis_tuning.c",
        "components/algorithm/chassis_leg_math.c", "components/algorithm/lqr.c",
        "components/controller/chassis_balance.c", "components/algorithm/user_lib.c")]
    sources.append(COMMON / "components/controller/pid.c")
    with tempfile.TemporaryDirectory() as tmp:
        for name, board, files in (("control", "CHASSIS", [HOST / "control.c", *sources]),
                                   ("behavior", "CHASSIS", [HOST / "behavior.c",
                                        BOARD / "module/behavior/chassis_climb.c",
                                        BOARD / "module/behavior/chassis_collision.c",
                                        BOARD / "components/algorithm/user_lib.c"]),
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
