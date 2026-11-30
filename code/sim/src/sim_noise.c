/* Sensor noise for the simulated IMU and barometer; see sim_noise.h. */

#include "sim_noise.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define NOISE_PI 3.14159265358979323846
#define DEG2RAD (NOISE_PI / 180.0)
#define SEED_MAX 4294967295.0

enum {
    PARAM_ACCEL,
    PARAM_GYRO,
    PARAM_BARO,
    PARAM_SEED,
    PARAM_COUNT,
};

static const char *const param_names[PARAM_COUNT] = {
    "accel_noise_mps2",
    "gyro_noise_dps",
    "baro_noise_pa",
    "seed",
};

static double params[PARAM_COUNT];

/* In effect since the last sim_noise_init(). */
static struct {
    int started;
    double sigma[SIM_NOISE_CHANNELS]; /* in the unit the sensor reports */
    uint64_t stream[SIM_NOISE_CHANNELS][4];
} noise;

/*
 * splitmix64 and xoshiro256++ are the public-domain reference generators by
 * Sebastiano Vigna and David Blackman (https://prng.di.unimi.it/,
 * splitmix64.c and xoshiro256plusplus.c), unchanged apart from the names and
 * taking the state as an argument.
 */
uint64_t sim_noise_splitmix64(uint64_t *state) {
    uint64_t z = (*state += 0x9e3779b97f4a7c15);

    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9;
    z = (z ^ (z >> 27)) * 0x94d049bb133111eb;
    return z ^ (z >> 31);
}

static uint64_t rotl(uint64_t x, int k) {
    return (x << k) | (x >> (64 - k));
}

uint64_t sim_noise_xoshiro256pp(uint64_t s[4]) {
    const uint64_t result = rotl(s[0] + s[3], 23) + s[0];
    const uint64_t t = s[1] << 17;

    s[2] ^= s[0];
    s[3] ^= s[1];
    s[1] ^= s[2];
    s[0] ^= s[3];
    s[2] ^= t;
    s[3] = rotl(s[3], 45);
    return result;
}

int sim_noise_set_param(const char *name, double value) {
    for (int i = 0; i < PARAM_COUNT; i++) {
        if (strcmp(name, param_names[i]) != 0) {
            continue;
        }
        if (!isfinite(value) || value < 0.0) {
            return -2;
        }
        if (i == PARAM_SEED && (value > SEED_MAX || value != floor(value))) {
            return -2;
        }
        params[i] = value;
        return 0;
    }
    return -1;
}

const char *sim_noise_param_name(int index) {
    return index >= 0 && index < PARAM_COUNT ? param_names[index] : NULL;
}

double sim_noise_param_value(int index) {
    return index >= 0 && index < PARAM_COUNT ? params[index] : 0.0;
}

void sim_noise_init(void) {
    const uint64_t seed = (uint64_t)params[PARAM_SEED];

    for (int c = 0; c < SIM_NOISE_CHANNELS; c++) {
        /* The seed is below 2^32, so every (seed, channel) is distinct. */
        uint64_t mix = ((uint64_t)c << 32) | seed;

        for (int i = 0; i < 4; i++) {
            noise.stream[c][i] = sim_noise_splitmix64(&mix);
        }
        if (c <= SIM_NOISE_ACCEL_Z) {
            noise.sigma[c] = params[PARAM_ACCEL];
        } else if (c <= SIM_NOISE_GYRO_Z) {
            noise.sigma[c] = DEG2RAD * params[PARAM_GYRO];
        } else {
            noise.sigma[c] = params[PARAM_BARO];
        }
    }
    noise.started = 1;
}

int sim_noise_enabled(void) {
    for (int c = 0; c < SIM_NOISE_CHANNELS; c++) {
        if (noise.sigma[c] > 0.0) {
            return 1;
        }
    }
    return 0;
}

/* Uniform in [0, 1) from the top 53 bits. */
static double uniform(uint64_t s[4]) {
    return (double)(sim_noise_xoshiro256pp(s) >> 11) * 0x1.0p-53;
}

/* Marsaglia polar method; the second variate of each pair is not used. */
double sim_noise_gauss(int channel) {
    uint64_t *s;
    double u;
    double q;

    if (!noise.started) {
        sim_noise_init();
    }
    s = noise.stream[channel];
    do {
        const double a = uniform(s);
        const double b = uniform(s);
        const double v = 2.0 * b - 1.0;

        u = 2.0 * a - 1.0;
        q = u * u + v * v;
    } while (q >= 1.0 || q == 0.0);
    return u * sqrt(-2.0 * log(q) / q);
}

double sim_noise_apply(int channel, double ideal) {
    if (!(noise.sigma[channel] > 0.0)) {
        return ideal;
    }
    return ideal + noise.sigma[channel] * sim_noise_gauss(channel);
}
