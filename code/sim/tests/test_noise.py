"""Sensor noise generator (code/sim/src/sim_noise.c), called through ctypes.

The statistical tests use fixed seeds, so they pass or fail the same way on
every run.
"""

import ctypes
import math
import unittest

from tests.common import sil

LIB = None
CHANNELS = 7
ACCEL_X, ACCEL_Y, GYRO_X, BARO = 0, 1, 3, 6
SIGMAS = ["accel_noise_mps2", "gyro_noise_dps", "baro_noise_pa"]
N = 200000

# Published reference output: splitmix64 from state 1234567, and
# xoshiro256++ from state [1, 2, 3, 4].
SPLITMIX_1234567 = [
    6457827717110365317,
    3203168211198807973,
    9817491932198370423,
    4593380528125082431,
    16408922859458223821,
]
XOSHIRO_1_2_3_4 = [
    41943041,
    58720359,
    3588806011781223,
    3591011842654386,
    9228616714210784205,
    9973669472204895162,
    14011001112246962877,
    12406186145184390807,
    15849039046786891736,
    10450023813501588000,
]
# First draws of the accelerometer x stream at seed 0. Pinned so a change to
# the seeding or to the Gaussian step, which would change every old run,
# cannot go unnoticed.
SEED0_ACCEL_X = [
    -1.5411826072230725,
    -0.004041182672357505,
    0.11165681497434186,
]


def setUpModule():
    global LIB
    LIB = ctypes.CDLL(str(sil.build_noise_lib()))
    LIB.sim_noise_splitmix64.argtypes = [ctypes.POINTER(ctypes.c_uint64)]
    LIB.sim_noise_splitmix64.restype = ctypes.c_uint64
    LIB.sim_noise_xoshiro256pp.argtypes = [ctypes.c_uint64 * 4]
    LIB.sim_noise_xoshiro256pp.restype = ctypes.c_uint64
    LIB.sim_noise_set_param.argtypes = [ctypes.c_char_p, ctypes.c_double]
    LIB.sim_noise_set_param.restype = ctypes.c_int
    LIB.sim_noise_param_name.argtypes = [ctypes.c_int]
    LIB.sim_noise_param_name.restype = ctypes.c_char_p
    LIB.sim_noise_param_value.argtypes = [ctypes.c_int]
    LIB.sim_noise_param_value.restype = ctypes.c_double
    LIB.sim_noise_init.argtypes = []
    LIB.sim_noise_init.restype = None
    LIB.sim_noise_enabled.argtypes = []
    LIB.sim_noise_enabled.restype = ctypes.c_int
    LIB.sim_noise_gauss.argtypes = [ctypes.c_int]
    LIB.sim_noise_gauss.restype = ctypes.c_double
    LIB.sim_noise_apply.argtypes = [ctypes.c_int, ctypes.c_double]
    LIB.sim_noise_apply.restype = ctypes.c_double


def set_param(name, value):
    return LIB.sim_noise_set_param(name.encode(), value)


def start(**params):
    """Set parameters (the rest stay as they are) and restart the streams."""
    for name, value in params.items():
        if set_param(name, value) != 0:
            raise AssertionError(f"cannot set {name}={value}")
    LIB.sim_noise_init()


def reset():
    start(accel_noise_mps2=0, gyro_noise_dps=0, baro_noise_pa=0, seed=0)


def draws(channel, n):
    return [LIB.sim_noise_gauss(channel) for _ in range(n)]


def mean(x):
    return sum(x) / len(x)


def std(x):
    m = mean(x)
    return math.sqrt(sum((v - m) ** 2 for v in x) / len(x))


def correlation(a, b):
    ma, mb = mean(a), mean(b)
    cov = sum((x - ma) * (y - mb) for x, y in zip(a, b))
    return cov / (len(a) * std(a) * std(b))


class GeneratorTest(unittest.TestCase):
    def test_splitmix64_reference_output(self):
        state = ctypes.c_uint64(1234567)
        out = [LIB.sim_noise_splitmix64(ctypes.byref(state)) for _ in range(5)]
        self.assertEqual(out, SPLITMIX_1234567)

    def test_xoshiro256pp_reference_output(self):
        state = (ctypes.c_uint64 * 4)(1, 2, 3, 4)
        out = [LIB.sim_noise_xoshiro256pp(state) for _ in range(10)]
        self.assertEqual(out, XOSHIRO_1_2_3_4)


class NoiseTest(unittest.TestCase):
    def setUp(self):
        reset()

    def test_first_draws_are_pinned(self):
        for got, want in zip(draws(ACCEL_X, 3), SEED0_ACCEL_X):
            self.assertAlmostEqual(got, want, delta=1e-12)

    def test_mean_and_spread(self):
        x = draws(ACCEL_X, N)
        self.assertLess(abs(mean(x)), 0.01)
        self.assertLess(abs(std(x) - 1.0), 0.01)

    def test_tails_are_gaussian(self):
        x = draws(ACCEL_X, N)
        for k, share, tol in ((1, 0.3173, 0.005), (2, 0.0455, 0.003), (3, 0.0027, 0.0006)):
            got = sum(abs(v) > k for v in x) / N
            self.assertAlmostEqual(got, share, delta=tol, msg=f"beyond {k} sigma")

    def test_consecutive_draws_uncorrelated(self):
        x = draws(ACCEL_X, N)
        self.assertLess(abs(correlation(x[:-1], x[1:])), 0.01)

    def test_channels_uncorrelated(self):
        a = draws(ACCEL_X, N)
        b = draws(ACCEL_Y, N)
        self.assertLess(abs(correlation(a, b)), 0.01)

    def test_neighbouring_seeds_uncorrelated(self):
        a = draws(ACCEL_X, N)
        start(seed=1)
        b = draws(ACCEL_X, N)
        self.assertLess(abs(correlation(a, b)), 0.01)

    def test_same_seed_same_sequence(self):
        start(seed=7)
        first = draws(ACCEL_X, 100)
        LIB.sim_noise_init()
        self.assertEqual(draws(ACCEL_X, 100), first)
        start(seed=8)
        self.assertNotEqual(draws(ACCEL_X, 100), first)

    def test_channels_do_not_disturb_each_other(self):
        start(seed=7)
        alone = draws(ACCEL_X, 100)

        start(seed=7)
        interleaved = draws(ACCEL_X, 50)
        draws(GYRO_X, 50)
        interleaved += draws(ACCEL_X, 50)
        self.assertEqual(interleaved, alone)

        start(seed=7, gyro_noise_dps=0.1)
        self.assertEqual(draws(ACCEL_X, 100), alone)

    def test_zero_sigma_passes_through(self):
        for channel in range(CHANNELS):
            self.assertEqual(LIB.sim_noise_apply(channel, 9.819), 9.819)
        # No draw was used on the way.
        self.assertAlmostEqual(
            LIB.sim_noise_gauss(ACCEL_X), SEED0_ACCEL_X[0], delta=1e-12
        )

    def test_apply_scales_by_sigma(self):
        start(accel_noise_mps2=0.05)
        self.assertAlmostEqual(
            LIB.sim_noise_apply(ACCEL_X, 1.0) - 1.0,
            0.05 * SEED0_ACCEL_X[0],
            delta=1e-12,
        )

        reset()
        g = LIB.sim_noise_gauss(GYRO_X)
        start(gyro_noise_dps=0.1)
        self.assertAlmostEqual(
            LIB.sim_noise_apply(GYRO_X, 0.0),
            0.1 * math.pi / 180.0 * g,
            delta=1e-12,
        )

        reset()
        g = LIB.sim_noise_gauss(BARO)
        start(baro_noise_pa=1.5)
        self.assertAlmostEqual(
            LIB.sim_noise_apply(BARO, 101325.0) - 101325.0, 1.5 * g, delta=1e-9
        )

    def test_enabled(self):
        self.assertEqual(LIB.sim_noise_enabled(), 0)
        start(seed=5)
        self.assertEqual(LIB.sim_noise_enabled(), 0)
        start(baro_noise_pa=1.5)
        self.assertEqual(LIB.sim_noise_enabled(), 1)

    def test_set_param_rejects_bad_input(self):
        self.assertEqual(set_param("no_such", 1.0), -1)
        for name in SIGMAS:
            for bad in (-0.1, math.nan, math.inf):
                self.assertEqual(set_param(name, bad), -2, f"{name}={bad}")
        for bad in (1.5, -1.0, 4294967296.0, math.nan, math.inf):
            self.assertEqual(set_param("seed", bad), -2, f"seed={bad}")
        self.assertEqual(set_param("seed", 4294967295.0), 0)

    def test_param_table_order(self):
        start(accel_noise_mps2=0.05, gyro_noise_dps=0.1, baro_noise_pa=1.5, seed=7)
        names = [LIB.sim_noise_param_name(i) for i in range(5)]
        self.assertEqual(
            names,
            [b"accel_noise_mps2", b"gyro_noise_dps", b"baro_noise_pa", b"seed", None],
        )
        values = [LIB.sim_noise_param_value(i) for i in range(4)]
        self.assertEqual(values, [0.05, 0.1, 1.5, 7.0])


if __name__ == "__main__":
    unittest.main()
