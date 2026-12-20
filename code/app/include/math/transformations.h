#include <math.h>

#include "sensors.h"

double pressure_to_altitude(double pressure_pa) {
    const double P0 = 101325.0;  // Sea level pressure (Pa)
    const double T0 = 288.15;  // Sea level temperature (K)
    const double L = 0.0065;  // Temperature lapse rate (K/m)
    const double g = 9.80665;  // Gravity (m/s²)
    const double R = 287.05;  // Specific gas constant (J/(kg·K))

    // Barometric formula: h = (T0 / L) * (1 - (P / P0)^(R*L/g))
    double exponent = (R * L) / g;
    double altitude = (T0 / L) * (1.0 - pow(pressure_pa / P0, exponent));

    return altitude;
}

/* Transforms the IMU's coordinate frame to the vehicles local coordinate frame*/
void transform_coords(imu_sample_t *imu_sample) {
    vec3 acc_old;
    vec3 gyro_old;
    vec3_dup(acc_old, imu_sample->acceleration);
    vec3_dup(gyro_old, imu_sample->angular_rate);

    imu_sample->acceleration[0] = acc_old[2];  // xlocal = zimu
    imu_sample->acceleration[1] = -acc_old[1];  // ylocal = -yimu
    imu_sample->acceleration[2] = acc_old[0];  // zlocal = ximu

    imu_sample->angular_rate[0] = gyro_old[2];  // xlocal = zimu
    imu_sample->angular_rate[1] = -gyro_old[1];  // ylocal = -yimu
    imu_sample->angular_rate[2] = gyro_old[0];  // zlocal = ximu
}