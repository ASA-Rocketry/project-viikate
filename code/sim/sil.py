#!/usr/bin/env python3
"""Build, run and test the Viikate software-in-the-loop simulation.

The unmodified firmware in code/app is built for Zephyr's native_sim board
together with the sim module in code/sim, which provides simulated sensors
and servos driven by a plant model. Linux x86_64 only (use the Dockerfile on
other hosts).

    python3 code/sim/sil.py build
    python3 code/sim/sil.py run --stop-at 20 --plant-param thrust_scale=0.9
    python3 code/sim/sil.py run --rocket viikate_v1 --stop-at 20
    python3 code/sim/sil.py run --plant toy --stop-at 6 \
        --plant-param kick_roll_rate_radps=2
    python3 code/sim/sil.py run --stop-at 20 \
        --sensor-noise accel_noise_mps2=0.05 --sensor-noise seed=random
    python3 code/sim/sil.py test

The default plant is the rocket generated from Simulink
(simulation/plant_codegen); --plant toy selects the one-axis roll plant.

The firmware reads ideal sensor values unless --sensor-noise sets a noise
level (parameters and how to choose them: src/sim_noise.h). A noisy run
repeats exactly for the same seed; seed=random picks one and prints it.

Each plant gets its own build directory, build/sil-<plant>.
"""

import argparse
import csv
import math
import os
import secrets
import subprocess
import sys
import unittest
from dataclasses import dataclass, field
from pathlib import Path

SIM_DIR = Path(__file__).resolve().parent
CODE_DIR = SIM_DIR.parent
REPO_DIR = CODE_DIR.parent
BUILD_ROOT = REPO_DIR / "build"
PLANTS = ("toy", "rocket")
ROCKET_DIR = SIM_DIR / "plant" / "rocket"
CODEGEN_DIR = REPO_DIR / "simulation" / "plant_codegen"
ROCKETS_DIR = REPO_DIR / "simulation" / "rockets"
REPLAY_BUILD_DIR = BUILD_ROOT / "sil-replay"
BOARD = "native_sim/native/64"
RUN_TIMEOUT_S = 300


class SilError(RuntimeError):
    pass


@dataclass
class SimResult:
    plant: str
    interface_version: int
    columns: list
    rows: list = field(default_factory=list)
    log: str = ""
    # Reason from a SIMEND line if the run stopped early, else None.
    end_reason: str = None
    # Design name from the SIMROCKET line (plants with designs), else None.
    rocket: str = None
    # Settings from the SIMNOISE line (the sigmas as floats, the seed as an
    # int) if sensor noise was on, else None.
    sensor_noise: dict = None

    def column(self, name):
        return [row[name] for row in self.rows]

    def between(self, t0_ms, t1_ms):
        return [row for row in self.rows if t0_ms <= row["t_ms"] <= t1_ms]

    def write_csv(self, path):
        with open(path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=self.columns)
            writer.writeheader()
            writer.writerows(self.rows)


def _check_plant(plant):
    if plant not in PLANTS:
        raise SilError(f"unknown plant {plant!r}, expected one of {PLANTS}")


def build_dir(plant):
    _check_plant(plant)
    return BUILD_ROOT / f"sil-{plant}"


def exe_path(plant):
    return build_dir(plant) / "zephyr" / "zephyr.exe"


def build(plant="rocket", pristine=False):
    """Build code/app for native_sim with the sim module and the given
    plant. Returns the path of zephyr.exe."""
    cmd = [
        "west",
        "build",
        "-b",
        BOARD,
        "-d",
        str(build_dir(plant)),
        "-p",
        "always" if pristine else "auto",
        str(CODE_DIR / "app"),
        "--",
        f"-DZEPHYR_EXTRA_MODULES={SIM_DIR}",
        f"-DDTC_OVERLAY_FILE={SIM_DIR / 'native_sim.overlay'}",
        f"-DEXTRA_CONF_FILE={SIM_DIR / 'native_sim.conf'}",
        f"-DCONFIG_VIIKATE_SIM_PLANT_{plant.upper()}=y",
    ]
    env = dict(os.environ, ZEPHYR_TOOLCHAIN_VARIANT="host")
    subprocess.run(cmd, check=True, env=env)
    return exe_path(plant)


def _host_cc(sources, output, extra_args):
    """Compile with the host C compiler (outside Zephyr)."""
    output.parent.mkdir(parents=True, exist_ok=True)
    cmd = [
        os.environ.get("CC", "cc"),
        "-std=c11",
        "-O2",
        "-Wall",
        "-Wextra",
        *extra_args,
        *[str(s) for s in sources],
        "-o",
        str(output),
        "-lm",
    ]
    subprocess.run(cmd, check=True)
    return output


def build_frames_lib():
    """Shared library of the adapter's frame and atmosphere functions, for
    tests/test_frames.py."""
    return _host_cc(
        [ROCKET_DIR / "rocket_frames.c"],
        REPLAY_BUILD_DIR / "librocket_frames.so",
        ["-shared", "-fPIC"],
    )


def build_design_lib():
    """Shared library of the rocket design parser, for tests/test_design.py."""
    return _host_cc(
        [ROCKET_DIR / "rocket_design.c"],
        REPLAY_BUILD_DIR / "librocket_design.so",
        ["-shared", "-fPIC"],
    )


def build_noise_lib():
    """Shared library of the sensor noise generator, for tests/test_noise.py."""
    return _host_cc(
        [SIM_DIR / "src" / "sim_noise.c"],
        REPLAY_BUILD_DIR / "libsim_noise.so",
        ["-shared", "-fPIC"],
    )


def build_replay():
    """plant_replay: the rocket plant adapter and generated code stepped
    without Zephyr. Returns the executable."""
    generated = sorted(CODEGEN_DIR.glob("*.c"))
    if not generated:
        raise SilError(
            f"generated rocket plant not found in {CODEGEN_DIR}; "
            "run generate_plant.m"
        )
    return _host_cc(
        [
            SIM_DIR / "tools" / "plant_replay.c",
            ROCKET_DIR / "rocket_plant.c",
            ROCKET_DIR / "rocket_frames.c",
            ROCKET_DIR / "rocket_design.c",
            ROCKET_DIR / "rocket_io_stdio.c",
            *generated,
        ],
        REPLAY_BUILD_DIR / "plant_replay",
        [f"-I{SIM_DIR / 'include'}", f"-I{ROCKET_DIR}", f"-I{CODEGEN_DIR}"],
    )


def run_replay(exe, args):
    """Run plant_replay and return its CSV rows as dicts of floats."""
    cmd = [str(exe), *[str(a) for a in args]]
    proc = subprocess.run(
        cmd, capture_output=True, text=True, timeout=RUN_TIMEOUT_S
    )
    if proc.returncode != 0:
        raise SilError(
            f"{' '.join(cmd)} exited with {proc.returncode}\n"
            f"{proc.stderr[-2000:]}"
        )
    reader = csv.DictReader(proc.stdout.splitlines())
    return [{k: float(v) for k, v in row.items()} for row in reader]


def parse_log(text):
    header = None
    rows = []
    end_reason = None
    rocket = None
    sensor_noise = None
    for line in text.splitlines():
        if line.startswith("SIMEND,"):
            end_reason = line.split(",", 1)[1].strip()
            continue
        if line.startswith("SIMROCKET,"):
            rocket = line.split(",")[1]
            continue
        if line.startswith("SIMNOISE,"):
            sensor_noise = {}
            for item in line.strip().split(",")[1:]:
                name, _, value = item.partition("=")
                sensor_noise[name] = (
                    int(float(value)) if name == "seed" else float(value)
                )
            continue
        if line.startswith("SIMHDR,"):
            fields = line.split(",")
            header = (fields[1], int(fields[2]), fields[3:])
        elif line.startswith("SIM,"):
            if header is None:
                raise SilError("SIM line before SIMHDR")
            values = [float(v) for v in line.split(",")[1:]]
            if len(values) != len(header[2]):
                raise SilError(f"malformed SIM line: {line!r}")
            rows.append(dict(zip(header[2], values)))
    if header is None:
        raise SilError("no SIMHDR line in output, did the sim start?")
    return SimResult(
        header[0],
        header[1],
        header[2],
        rows,
        text,
        end_reason,
        rocket,
        sensor_noise,
    )


def rocket_path(rocket):
    """A design file path, or a bare name for simulation/rockets/<name>.rocket,
    as an absolute path."""
    path = Path(rocket)
    if path.suffix != ".rocket" and path.parent == Path("."):
        path = ROCKETS_DIR / f"{rocket}.rocket"
    return path.resolve()


def _resolve_sensor_noise(sensor_noise):
    """The sensor noise settings as numbers: a seed of "random" becomes a
    seed from the operating system, reported on stderr so the run can be
    repeated."""
    resolved = {}
    for name, value in sensor_noise.items():
        if name == "seed" and value == "random":
            value = secrets.randbelow(2**32)
            print(f"sensor noise seed: {value}", file=sys.stderr)
        elif isinstance(value, bool) or not isinstance(value, (int, float)):
            raise SilError(
                f"sensor noise {name}: expected a number, got {value!r}"
            )
        resolved[name] = value
    return resolved


def run(
    exe,
    stop_at_s,
    plant_params=None,
    servo_signs=None,
    rocket=None,
    sensor_noise=None,
):
    """Run zephyr.exe in simulated time and return the parsed log. rocket
    is a design file path or name (see rocket_path); None flies the plant's
    built-in design. sensor_noise maps the parameters in src/sim_noise.h to
    numbers; None or all sigmas 0 feeds the firmware ideal sensor values.
    A seed of "random" is chosen here and printed on stderr."""
    cmd = [str(exe), "--no-rt", f"--stop_at={stop_at_s}"]
    if rocket is not None:
        cmd.append(f"--rocket={rocket_path(rocket)}")
    if plant_params:
        cmd.append(
            "--plant-params="
            + ",".join(f"{k}={v}" for k, v in plant_params.items())
        )
    if servo_signs:
        cmd.append("--servo-signs=" + ",".join(f"{s:+d}" for s in servo_signs))
    if sensor_noise:
        cmd.append(
            "--sensor-noise="
            + ",".join(
                f"{k}={v}"
                for k, v in _resolve_sensor_noise(sensor_noise).items()
            )
        )
    proc = subprocess.run(
        cmd, capture_output=True, text=True, timeout=RUN_TIMEOUT_S
    )
    if proc.returncode != 0:
        raise SilError(
            f"{' '.join(cmd)} exited with {proc.returncode}\n"
            f"{proc.stdout[-2000:]}{proc.stderr[-2000:]}"
        )
    return parse_log(proc.stdout)


def _key_value(text):
    name, sep, value = text.partition("=")
    if not sep:
        raise argparse.ArgumentTypeError(f"expected name=value, got {text!r}")
    return name, float(value)


def _noise_key_value(text):
    """name=value for --sensor-noise; seed may also be the word random."""
    name, sep, value = text.partition("=")
    if sep and value == "random":
        if name != "seed":
            raise argparse.ArgumentTypeError(
                f"only seed can be random, got {text!r}"
            )
        return name, value
    return _key_value(text)


def _signs(text):
    try:
        signs = [int(s) for s in text.split(",")]
    except ValueError:
        signs = []
    if len(signs) != 4 or any(s not in (1, -1) for s in signs):
        raise argparse.ArgumentTypeError("expected four of +1/-1, e.g. 1,1,-1,-1")
    return signs


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)

    p_build = sub.add_parser("build", help="build zephyr.exe for native_sim")
    p_build.add_argument("--plant", choices=PLANTS, default="rocket")
    p_build.add_argument("--pristine", action="store_true")

    p_run = sub.add_parser("run", help="run one scenario")
    p_run.add_argument("--plant", choices=PLANTS, default="rocket")
    p_run.add_argument("--stop-at", type=float, default=6.0, help="seconds")
    p_run.add_argument(
        "--plant-param", type=_key_value, action="append", default=[]
    )
    p_run.add_argument(
        "--rocket",
        help="design: a name in simulation/rockets or a .rocket file path "
        "(rocket plant only; default: the built-in viikate_v1)",
    )
    p_run.add_argument("--servo-signs", type=_signs)
    p_run.add_argument(
        "--sensor-noise",
        type=_noise_key_value,
        action="append",
        default=[],
        help="sensor noise, off by default: accel_noise_mps2, gyro_noise_dps "
        "or baro_noise_pa (standard deviation per sample), or seed "
        "(a whole number, or random to pick one and print it)",
    )
    p_run.add_argument("--csv", type=Path, help="write the SIM rows here")
    p_run.add_argument("--no-build", action="store_true")

    sub.add_parser(
        "test",
        help="check plant provenance, build both plants and the replay "
        "tool, then run the tests in code/sim/tests",
    )

    args = parser.parse_args(argv)

    if args.command == "build":
        build(args.plant, args.pristine)
        return 0

    if args.command == "run":
        exe = exe_path(args.plant) if args.no_build else build(args.plant)
        result = run(
            exe,
            args.stop_at,
            dict(args.plant_param),
            args.servo_signs,
            args.rocket,
            dict(args.sensor_noise) or None,
        )
        if args.csv:
            result.write_csv(args.csv)
        else:
            print(",".join(result.columns))
            for row in result.rows:
                # 10 significant digits: every digit the log carries.
                print(",".join(f"{row[c]:.10g}" for c in result.columns))
        return 0

    sys.path.insert(0, str(SIM_DIR / "tools"))
    import check_provenance

    problems = check_provenance.check(
        CODEGEN_DIR / "PROVENANCE", REPO_DIR
    )
    if problems:
        for problem in problems:
            print(problem, file=sys.stderr)
        return 1
    os.environ["SIL_EXE_TOY"] = str(build("toy"))
    os.environ["SIL_EXE_ROCKET"] = str(build("rocket"))
    os.environ["SIL_REPLAY"] = str(build_replay())
    suite = unittest.defaultTestLoader.discover(
        str(SIM_DIR / "tests"), top_level_dir=str(SIM_DIR)
    )
    outcome = unittest.TextTestRunner(verbosity=2).run(suite)
    return 0 if outcome.wasSuccessful() else 1


if __name__ == "__main__":
    sys.exit(main())
