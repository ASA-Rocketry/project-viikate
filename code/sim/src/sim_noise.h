/*
 * Sensor noise for the simulated IMU and barometer: seeded Gaussian white
 * noise, added by the plant bridge to what the firmware reads. Off unless a
 * sigma is set.
 *
 * Parameters, all 0 by default:
 *   accel_noise_mps2  standard deviation per sample, each accelerometer axis
 *   gyro_noise_dps    standard deviation per sample, each gyro axis (deg/s)
 *   baro_noise_pa     standard deviation per sample, pressure
 *   seed              whole number 0..4294967295, selects the noise sequence
 *
 * Each of the seven channels has its own random stream, derived from the
 * seed and the channel, so changing one sensor's sigma does not change the
 * noise of the others. The same seed always gives the same streams.
 *
 * Choosing values
 *
 * A sigma is the standard deviation of one sample. The sim publishes IMU
 * samples at 1 kHz, so white noise covers a 500 Hz band and a datasheet
 * noise density converts as
 *
 *   sigma = density * sqrt(500 Hz)
 *
 * Examples from the datasheets of the sensors the firmware uses. They are
 * the sensor's own noise on a still bench; vibration in flight is not
 * included.
 *
 *   ISM330DHCX (ST DS13012 Rev 7, Table 2 "Mechanical characteristics",
 *   high-performance mode, any ODR and full scale):
 *     accelerometer  60 ug/sqrt(Hz) typ, 100 max
 *                    -> accel_noise_mps2 = 0.013 typ, 0.022 max
 *     gyro           5 mdps/sqrt(Hz) typ, 8 max
 *                    -> gyro_noise_dps = 0.11 typ, 0.18 max
 *
 *   BME280 (Bosch BST-BME280-DS001-24 rev 1.24, Table 12 "Noise and current
 *   for pressure", typical RMS noise of one reading, IIR filter off):
 *     1.3 Pa at x16 pressure oversampling, 3.3 Pa at x1
 *                    -> baro_noise_pa = 1.3 to 3.3
 *   With the sensor's IIR filter on, the real noise is smaller (down to
 *   0.2 Pa) but no longer white, which this model does not reproduce.
 *
 * No Zephyr dependencies: also built for the host by sil.build_noise_lib()
 * for code/sim/tests/test_noise.py.
 */

#ifndef VIIKATE_SIM_NOISE_H_
#define VIIKATE_SIM_NOISE_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SIM_NOISE_CHANNELS 7

enum sim_noise_channel {
    SIM_NOISE_ACCEL_X,
    SIM_NOISE_ACCEL_Y,
    SIM_NOISE_ACCEL_Z,
    SIM_NOISE_GYRO_X,
    SIM_NOISE_GYRO_Y,
    SIM_NOISE_GYRO_Z,
    SIM_NOISE_BARO,
};

/*
 * The published generators the streams are built from, exposed so the tests
 * can check them against their reference output. splitmix64 advances *state,
 * xoshiro256++ advances s.
 */
uint64_t sim_noise_splitmix64(uint64_t *state);
uint64_t sim_noise_xoshiro256pp(uint64_t s[4]);

/*
 * Set a parameter by name. Returns 0 on success, -1 if there is no such
 * parameter, -2 if the value is out of range for it. Takes effect at the
 * next sim_noise_init().
 */
int sim_noise_set_param(const char *name, double value);

/*
 * The parameters in a fixed order: accel_noise_mps2, gyro_noise_dps,
 * baro_noise_pa, seed. The name is NULL past the end.
 */
const char *sim_noise_param_name(int index);
double sim_noise_param_value(int index);

/* Start all streams from the current seed and take over the sigmas. */
void sim_noise_init(void);

/* 1 if any sigma is above 0. */
int sim_noise_enabled(void);

/* Next standard normal draw of a channel's stream. */
double sim_noise_gauss(int channel);

/*
 * ideal + sigma * draw, in the unit the sensor reports: m/s^2 for the
 * accelerometer, rad/s for the gyro, Pa for the barometer. Returns ideal
 * itself, without a draw, when the channel's sigma is 0.
 */
double sim_noise_apply(int channel, double ideal);

#ifdef __cplusplus
}
#endif

#endif /* VIIKATE_SIM_NOISE_H_ */
