#ifndef CARGOBOB_SENSOR_SAMPLES_H
#define CARGOBOB_SENSOR_SAMPLES_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t completed_ms;
    int32_t temperature_centi_c;
    uint32_t humidity_centi_pct;
    bool valid;
} EnvironmentalSample;

typedef struct {
    uint32_t completed_ms;
    uint32_t light_raw;
    uint32_t proximity_raw;
    int32_t accel_raw[3]; // X, Y, Z
    int32_t gyro_raw[3];  // X, Y, Z
    bool light_valid;
    bool proximity_valid;
    bool motion_valid;
    bool object_near;
} OpticalMotionSample;

typedef struct {
    uint32_t sequence;
    uint32_t uptime_ms;
    EnvironmentalSample environment;
    OpticalMotionSample optical_motion;
} SensorSnapshot;

#ifdef __cplusplus
extern "C" {
#endif

void publish_environment_sample(const EnvironmentalSample *sample);
void publish_optical_motion_sample(const OpticalMotionSample *sample);

#ifdef __cplusplus
}
#endif

#endif
