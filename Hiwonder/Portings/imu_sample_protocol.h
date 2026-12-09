#ifndef IMU_SAMPLE_PROTOCOL_H
#define IMU_SAMPLE_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#define IMU_SAMPLE_WIRE_VERSION 3u
#define IMU_SAMPLE_WIRE_LENGTH 54u

/* Canonical raw order: accel XYZ, temperature, gyro XYZ. */
size_t imu_encode_sample_v3(uint8_t payload[IMU_SAMPLE_WIRE_LENGTH],
                            uint64_t timestamp_us, uint32_t sequence,
                            const int16_t canonical_raw[7],
                            const uint32_t diagnostics[6],
                            uint8_t sensor_type, uint8_t revision_id);

#endif
