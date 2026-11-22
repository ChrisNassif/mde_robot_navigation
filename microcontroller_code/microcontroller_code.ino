#include <Arduino.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "src/microcontroller_drivers.h"

#define JETSON_COMMUNICATION_BAUD_RATE          57600
#define SYNC_BYTE          0xAA

#define OPCODE_RX_VELOCITY 0x00
#define OPCODE_TX_IMU      0x00
#define OPCODE_TX_GPS      0x01



// Just a function to compute crc8 (8 bit error correction) that can be found literally anywhere online
uint8_t compute_crc8(const uint8_t *data, size_t len) {
    uint8_t crc = 0xFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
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

// Helper to compute CRC over (opcode + payload) without using a temporary variable length buffer
uint8_t compute_packet_crc8(uint8_t opcode, const uint8_t *payload, size_t payload_len) {
    uint8_t crc = compute_crc8(&opcode, 1);

    for (size_t i = 0; i < payload_len; i++) {
        crc ^= payload[i];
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





void send_packet(uint8_t opcode, const void *payload, size_t payload_size) {
    const uint8_t *payload_bytes = static_cast<const uint8_t *>(payload);
    uint8_t crc = compute_packet_crc8(opcode, payload_bytes, payload_size);

    Serial.write(SYNC_BYTE);
    Serial.write(opcode);
    Serial.write(payload_bytes, payload_size);
    Serial.write(crc);
}

void send_imu_data() {
    ImuPayload imu_data;
    if (read_imu(imu_data)) {
        send_packet(OPCODE_TX_IMU, &imu_data, sizeof(ImuPayload));
    }
}

void send_gps_data() {
    GpsPayload gps_data;
    if (read_gps(gps_data)) {
        send_packet(OPCODE_TX_GPS, &gps_data, sizeof(GpsPayload));
    }
}





enum RxState {
    WAIT_SYNC,
    WAIT_OPCODE,
    WAIT_PAYLOAD,
    WAIT_CRC
};

RxState rx_state = WAIT_SYNC;
uint8_t rx_opcode = 0;
uint8_t rx_buffer[sizeof(VelocityPayload)];
size_t  rx_index = 0;

void read_incoming_packets() {
    while (Serial.available() > 0) {
        uint8_t byte_in = Serial.read();

        switch (rx_state) {
            case WAIT_SYNC:
                if (byte_in == SYNC_BYTE) {
                    rx_state = WAIT_OPCODE;
                }
                break;

            case WAIT_OPCODE:
                rx_opcode = byte_in;
                if (rx_opcode == OPCODE_RX_VELOCITY) {
                    rx_index = 0;
                    rx_state = WAIT_PAYLOAD;
                }
                else {
                    // Unknown opcode, so we should go back to hunting for sync byte
                    rx_state = WAIT_SYNC;
                }
                break;

            case WAIT_PAYLOAD:
                rx_buffer[rx_index++] = byte_in;
                if (rx_index >= sizeof(VelocityPayload)) {
                    rx_state = WAIT_CRC;
                }
                break;

            case WAIT_CRC: {
                uint8_t expected_crc = compute_packet_crc8(rx_opcode, rx_buffer, sizeof(VelocityPayload));

                if (byte_in == expected_crc) {
                    VelocityPayload cmd;
                    memcpy(&cmd, rx_buffer, sizeof(VelocityPayload));
                    set_robot_desired_velocity(cmd.linear_x, cmd.angular_z);
                }

                rx_state = WAIT_SYNC;
                break;
            }
        }
    }
}








void setup() {
    Serial.begin(JETSON_COMMUNICATION_BAUD_RATE);

    initIMU();
    initGPS();
}



unsigned long last_imu_time_ms = 0;
unsigned long last_gps_time_ms = 0;

void loop() {
    // Continuously parse incoming velocity commands whenever they are available
    read_incoming_packets();

    // parse incoming GPS serial as quickly as possible
    while (Serial1.available() > 0) {
        gps.encode(Serial1.read());
    }

    unsigned long time_now = millis();

    // Transmit IMU data at 100 Hz
    if (time_now - last_imu_time_ms >= IMU_SAMPLE_RATE_MS) {
        last_imu_time_ms = time_now;
        send_imu_data();
    }

    // Transmit GPS data at 10 Hz
    if (time_now - last_gps_time_ms >= GPS_SAMPLE_RATE_MS) {
        last_gps_time_ms = time_now;
        send_gps_data();
    }
}
