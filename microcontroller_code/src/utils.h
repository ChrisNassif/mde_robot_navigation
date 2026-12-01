#ifndef UTILS_H
#define UTILS_H

#include <tuple>
#include <math.h>
#include <stdint.h>
#include <stddef.h>


// returns the values in w, x, y, z order for the quaternion
// see the following resource for more information about quaternions and the formula used here
// https://en.wikipedia.org/wiki/Conversion_between_quaternions_and_Euler_angles#Angles_(in_ZYX_sequence)_to_quaternion_conversion
std::tuple<float, float, float, float> roll_pitch_yaw_to_quaternion(float roll, float pitch, float yaw) {
    float cr = cos(roll / 2.0f);
    float sr = sin(roll / 2.0f);

    float cp = cos(pitch / 2.0f);
    float sp = sin(pitch / 2.0f);

    float cy = cos(yaw / 2.0f);
    float sy = sin(yaw / 2.0f);


    return {
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy
    };
}


inline uint8_t update_crc8(uint8_t crc, const void *data, size_t len) {
    const uint8_t *bytes = static_cast<const uint8_t *>(data);
    for (size_t i = 0; i < len; i++) {
        crc ^= bytes[i];
        for (uint8_t bit = 0; bit < 8; bit++) {
            if (crc & 0x80) {
                crc = (uint8_t)((crc << 1) ^ 0x07);
            }
            else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

// Just a function to compute crc8 (8 bit error correction) that can be found literally anywhere online
inline uint8_t compute_crc8(const void *data, size_t len) {
    return update_crc8(0xFF, data, len);
}

// Helper to compute CRC over (opcode + payload) without using a temporary variable length buffer
inline uint8_t compute_packet_crc8(uint8_t opcode, const void *payload, size_t payload_len) {
    uint8_t crc = compute_crc8(&opcode, 1);
    return update_crc8(crc, payload, payload_len);
}

#endif
