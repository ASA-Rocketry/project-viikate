"""Sensor noise through the whole loop: the bridge adds it to what the
firmware reads (--sensor-noise), and logs what was fed next to the ideal
values.

Noise is fed minus ideal in the same log row, whatever the rocket is doing.
The seeds are fixed, so the statistical checks give the same result on every
run.
"""

import argparse
import contextlib
import csv
import io
import math
import subprocess
import tempfile
import unittest
from pathlib import Path

from tests import common
from tests.common import sil

TOY = None
ROCKET = None
NOISE = {
    "accel_noise_mps2": 0.05,
    "gyro_noise_dps": 0.1,
    "baro_noise_pa": 1.5,
    "seed": 7,
}
FED = [
    "imu_ax_mps2",
    "imu_ay_mps2",
    "imu_az_mps2",
    "imu_gx_dps",
    "imu_gy_dps",
    "imu_gz_dps",
    "baro_pa",
]
# Fed column -> the ideal column it equals without noise. The IMU mounting in
# sim_bridge.c (body_to_imu) is the identity.
IDEAL = {
    "imu_ax_mps2": "sf_x_mps2",
    "imu_ay_mps2": "sf_y_mps2",
    "imu_az_mps2": "sf_z_mps2",
    "imu_gx_dps": "roll_rate_dps",
    "imu_gy_dps": "pitch_rate_dps",
    "imu_gz_dps": "yaw_rate_dps",
    "baro_pa": "pressure_pa",
}
SIGMA = {
    "imu_ax_mps2": 0.05,
    "imu_ay_mps2": 0.05,
    "imu_az_mps2": 0.05,
    "imu_gx_dps": 0.1,
    "imu_gy_dps": 0.1,
    "imu_gz_dps": 0.1,
    "baro_pa": 1.5,
}
BOOT_MS = 900  # the firmware commands nothing during its 1 s boot delay
V1 = sil.ROCKETS_DIR / "viikate_v1.rocket"


def setUpModule():
    global TOY, ROCKET
    TOY = common.exe("toy")
    ROCKET = common.exe("rocket")


def raw(exe, *args):
    """Run zephyr.exe briefly with option texts sil.run() cannot produce."""
    return subprocess.run(
        [str(exe), "--no-rt", "--stop_at=0.1", *args],
        capture_output=True,
        text=True,
        timeout=sil.RUN_TIMEOUT_S,
    )


def mean(x):
    return sum(x) / len(x)


def std(x):
    m = mean(x)
    return math.sqrt(sum((v - m) ** 2 for v in x) / len(x))


class SensorNoiseTest(unittest.TestCase):
    def test_columns_are_appended(self):
        result = sil.run(TOY, 1)
        self.assertEqual(result.columns[-7:], FED)

    def test_default_feeds_ideal_values(self):
        result = sil.run(ROCKET, 5)
        self.assertIsNone(result.sensor_noise)
        for row in result.rows:
            for fed, ideal in IDEAL.items():
                self.assertLess(
                    abs(row[fed] - row[ideal]), 2e-4, f"{fed} at {row['t_ms']} ms"
                )

    def test_noise_spread_matches_sigma(self):
        result = sil.run(TOY, 3, sensor_noise=NOISE)
        for fed, ideal in IDEAL.items():
            d = [row[fed] - row[ideal] for row in result.rows]
            sigma = SIGMA[fed]
            self.assertLess(abs(std(d) - sigma), 0.2 * sigma, fed)
            self.assertLess(abs(mean(d)), 0.25 * sigma, fed)

    def test_noise_does_not_reach_the_ideal_columns(self):
        clean = sil.run(ROCKET, 1).between(0, BOOT_MS)
        noisy = sil.run(ROCKET, 1, sensor_noise=NOISE).between(0, BOOT_MS)
        self.assertGreater(len(clean), 50)
        self.assertEqual(len(clean), len(noisy))

        def without_fed(rows):
            return [{k: v for k, v in row.items() if k not in FED} for row in rows]

        self.assertEqual(without_fed(noisy), without_fed(clean))
        self.assertNotEqual(noisy, clean)

    def test_noise_reaches_the_firmware(self):
        """The fed columns are not only a log entry: the firmware's servo
        commands change when its sensors are noisy."""
        cmds = ["cmd0_deg", "cmd1_deg", "cmd2_deg", "cmd3_deg"]
        clean = sil.run(TOY, 3)
        noisy = sil.run(TOY, 3, sensor_noise=NOISE)
        self.assertNotEqual(
            [[row[c] for c in cmds] for row in noisy.rows],
            [[row[c] for c in cmds] for row in clean.rows],
        )

    def test_same_seed_same_rows(self):
        first = sil.run(TOY, 2, sensor_noise=NOISE)
        second = sil.run(TOY, 2, sensor_noise=NOISE)
        self.assertEqual(first.rows, second.rows)

    def test_different_seed_different_rows(self):
        first = sil.run(TOY, 2, sensor_noise=NOISE)
        second = sil.run(TOY, 2, sensor_noise=dict(NOISE, seed=8))
        self.assertNotEqual(first.rows, second.rows)

    def test_settings_are_logged(self):
        result = sil.run(TOY, 1, sensor_noise=NOISE)
        self.assertEqual(result.sensor_noise, NOISE)
        self.assertIs(type(result.sensor_noise["seed"]), int)

    def test_seed_alone_is_noise_off(self):
        seeded = sil.run(TOY, 1, sensor_noise={"seed": 5})
        self.assertIsNone(seeded.sensor_noise)
        self.assertEqual(seeded.rows, sil.run(TOY, 1).rows)

    def test_unknown_name_is_rejected(self):
        with self.assertRaises(sil.SilError) as ctx:
            sil.run(TOY, 1, sensor_noise={"no_such": 1.0})
        self.assertIn("--sensor-noise", str(ctx.exception))
        self.assertIn("no_such", str(ctx.exception))

    def test_negative_sigma_is_rejected(self):
        with self.assertRaises(sil.SilError) as ctx:
            sil.run(TOY, 1, sensor_noise={"baro_noise_pa": -1.0})
        self.assertIn("--sensor-noise", str(ctx.exception))
        self.assertIn("baro_noise_pa", str(ctx.exception))

    def test_last_value_wins(self):
        p = raw(TOY, "--sensor-noise=accel_noise_mps2=1,accel_noise_mps2=0.05")
        self.assertEqual(p.returncode, 0, p.stderr)
        noise = sil.parse_log(p.stdout).sensor_noise
        self.assertEqual(noise["accel_noise_mps2"], 0.05)

    def test_malformed_option_is_rejected(self):
        for text, message in (
            ("seed=random", "--sensor-noise: bad value for seed"),
            ("accel_noise_mps2", "--sensor-noise: missing '=' in accel_noise_mps2"),
        ):
            p = raw(TOY, f"--sensor-noise={text}")
            self.assertNotEqual(p.returncode, 0, text)
            self.assertIn(message, p.stderr, text)
            self.assertNotIn("SIMHDR", p.stdout, text)

    def test_noisy_rocket_flight_completes(self):
        result = sil.run(ROCKET, 20, rocket=V1, sensor_noise=dict(NOISE, seed=1))
        for row in result.rows:
            for name, value in row.items():
                self.assertTrue(math.isfinite(value), f"{name} at {row['t_ms']}")
        self.assertTrue(
            result.rows[-1]["t_ms"] >= 19000
            or result.end_reason == "ground_impact"
        )


def run_random(**noise):
    """A run with seed=random: the result and what sil.run printed on stderr."""
    err = io.StringIO()
    with contextlib.redirect_stderr(err):
        result = sil.run(TOY, 1, sensor_noise=dict(NOISE, seed="random", **noise))
    return result, err.getvalue()


class SeedTest(unittest.TestCase):
    """sil.py picks the seed when asked to (seed=random) and says which."""

    def test_random_seed_is_reported_and_replays(self):
        first, err = run_random()
        seed = first.sensor_noise["seed"]
        self.assertGreaterEqual(seed, 0)
        self.assertLess(seed, 2**32)
        self.assertIn(f"sensor noise seed: {seed}\n", err)
        again = sil.run(TOY, 1, sensor_noise=dict(NOISE, seed=seed))
        self.assertEqual(again.rows, first.rows)

    def test_random_seeds_differ(self):
        first, _ = run_random()
        second, _ = run_random()
        self.assertNotEqual(
            first.sensor_noise["seed"], second.sensor_noise["seed"]
        )

    def test_random_only_for_seed(self):
        with self.assertRaises(sil.SilError) as ctx:
            sil.run(TOY, 1, sensor_noise={"accel_noise_mps2": "random"})
        # Rejected by sil.py itself, before zephyr.exe is launched.
        self.assertIn(
            "sensor noise accel_noise_mps2: expected a number", str(ctx.exception)
        )
        with self.assertRaises(argparse.ArgumentTypeError):
            sil._noise_key_value("accel_noise_mps2=random")

    def test_key_value_parsing(self):
        self.assertEqual(sil._noise_key_value("seed=random"), ("seed", "random"))
        self.assertEqual(
            sil._noise_key_value("baro_noise_pa=1.5"), ("baro_noise_pa", 1.5)
        )
        with self.assertRaises(argparse.ArgumentTypeError):
            sil._noise_key_value("baro_noise_pa")

    def test_cli_passes_the_option(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "out.csv"
            code = sil.main(
                [
                    "run", "--plant", "toy", "--no-build", "--stop-at", "1",
                    "--sensor-noise", "accel_noise_mps2=0.05",
                    "--sensor-noise", "seed=3",
                    "--csv", str(out),
                ]
            )
            self.assertEqual(code, 0)
            with open(out, newline="") as f:
                reader = csv.DictReader(f)
                rows = list(reader)
                self.assertEqual(reader.fieldnames[-7:], FED)
        self.assertGreater(len({row["imu_ax_mps2"] for row in rows}), 1)

    def test_cli_stdout_keeps_the_logged_precision(self):
        """Without --csv the rows go to stdout; noise of a fraction of a
        pascal on a 101325 Pa reading must still be visible there."""
        noise = {"accel_noise_mps2": 0.05, "baro_noise_pa": 0.3, "seed": 3}
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = sil.main(
                ["run", "--plant", "toy", "--no-build", "--stop-at", "1"]
                + [f"--sensor-noise={k}={v}" for k, v in noise.items()]
            )
        self.assertEqual(code, 0)
        printed = [
            {k: float(v) for k, v in row.items()}
            for row in csv.DictReader(io.StringIO(out.getvalue()))
        ]
        self.assertEqual(printed, sil.run(TOY, 1, sensor_noise=noise).rows)


if __name__ == "__main__":
    unittest.main()
