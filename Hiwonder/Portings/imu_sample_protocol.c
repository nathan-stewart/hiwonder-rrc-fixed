#include "imu_sample_protocol.h"

static void put_u32_le(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)value;
    out[1] = (uint8_t)(value >> 8);
    out[2] = (uint8_t)(value >> 16);
    out[3] = (uint8_t)(value >> 24);
}

static void put_u64_le(uint8_t *out, uint64_t value)
{
    for(uint8_t i = 0u; i < 8u; ++i) out[i] = (uint8_t)(value >> (8u * i));
}

size_t imu_encode_sample_v3(uint8_t payload[IMU_SAMPLE_WIRE_LENGTH],
                            uint64_t timestamp_us, uint32_t sequence,
                            const int16_t canonical_raw[7],
                            const uint32_t diagnostics[6],
                            uint8_t sensor_type, uint8_t revision_id)
{
    if(payload == NULL || canonical_raw == NULL || diagnostics == NULL) return 0u;
    size_t offset = 0u;
    payload[offset++] = 2u; /* IMU_REPORT_SAMPLE */
    payload[offset++] = IMU_SAMPLE_WIRE_VERSION;
    put_u64_le(&payload[offset], timestamp_us); offset += 8u;
    put_u32_le(&payload[offset], sequence); offset += 4u;
    for(uint8_t i = 0u; i < 7u; ++i) {
        uint16_t value = (uint16_t)canonical_raw[i];
        payload[offset++] = (uint8_t)value;
        payload[offset++] = (uint8_t)(value >> 8);
    }
    for(uint8_t i = 0u; i < 6u; ++i) {
        put_u32_le(&payload[offset], diagnostics[i]);
        offset += 4u;
    }
    payload[offset++] = sensor_type;
    payload[offset++] = revision_id;
    return offset;
}
