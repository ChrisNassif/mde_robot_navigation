#include <Arduino.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "src/microcontroller_drivers.h"
#include "src/utils.h"

#define JETSON_COMMUNICATION_BAUD_RATE 57600
#define SYNC_BYTE 0xAA

#define OPCODE_RX_VELOCITY 0x00
#define OPCODE_RX_RTCM 0x01
#define OPCODE_TX_IMU 0x00
#define OPCODE_TX_GPS 0x01

#define MAX_RTCM_PAYLOAD_SIZE 1024


#define CALIBRATE_IMU false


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
    WAIT_RTCM_LEN_LOW,
    WAIT_RTCM_LEN_HIGH,
    WAIT_PAYLOAD,
    WAIT_CRC
};

RxState  rx_state = WAIT_SYNC;
uint8_t  rx_opcode = 0;
uint16_t rx_expected_len = 0;
uint8_t  rx_buffer[MAX_RTCM_PAYLOAD_SIZE];
size_t   rx_index = 0;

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
                    rx_expected_len = sizeof(VelocityPayload);
                    rx_index = 0;
                    rx_state = WAIT_PAYLOAD;
                }
                else if (rx_opcode == OPCODE_RX_RTCM) {
                    rx_index = 0;
                    rx_state = WAIT_RTCM_LEN_LOW;
                }
                else {
                    // Unknown opcode, so we should go back to hunting for sync byte
                    rx_state = WAIT_SYNC;
                }
                break;

            case WAIT_RTCM_LEN_LOW:
                rx_expected_len = byte_in;
                rx_state = WAIT_RTCM_LEN_HIGH;
                break;

            case WAIT_RTCM_LEN_HIGH:
                rx_expected_len |= ((uint16_t)byte_in << 8);
                if (rx_expected_len == 0 || rx_expected_len > MAX_RTCM_PAYLOAD_SIZE) {
                    // Invalid length, reset to hunting for sync byte
                    rx_state = WAIT_SYNC;
                }
                else {
                    rx_index = 0;
                    rx_state = WAIT_PAYLOAD;
                }
                break;

            case WAIT_PAYLOAD:
                rx_buffer[rx_index++] = byte_in;
                if (rx_index >= rx_expected_len) {
                    rx_state = WAIT_CRC;
                }
                break;

            case WAIT_CRC: {
                uint8_t expected_crc = 0xFF;

                if (rx_opcode == OPCODE_RX_VELOCITY) {
                    expected_crc = compute_packet_crc8(rx_opcode, rx_buffer, sizeof(VelocityPayload));
                }
                else if (rx_opcode == OPCODE_RX_RTCM) {
                    // Compute CRC over opcode (1B) + length (2B) + payload (N B)
                    uint8_t header[3] = {rx_opcode, (uint8_t)(rx_expected_len & 0xFF), (uint8_t)((rx_expected_len >> 8) & 0xFF)};
                    expected_crc = update_crc8(compute_crc8(header, 3), rx_buffer, rx_expected_len);
                }

                if (byte_in == expected_crc) {
                    if (rx_opcode == OPCODE_RX_VELOCITY) {
                        VelocityPayload cmd;
                        memcpy(&cmd, rx_buffer, sizeof(VelocityPayload));
                        set_robot_desired_velocity(cmd.linear_x, cmd.angular_z);
                    }
                    else if (rx_opcode == OPCODE_RX_RTCM) {
                        // Forward RTCM corrections directly to Quectel LC29HDA RX
                        write_gps_rtcm(rx_buffer, rx_expected_len);
                    }
                }

                rx_state = WAIT_SYNC;
                break;
            }
        }
    }
}




void setup() {
    Serial.begin(JETSON_COMMUNICATION_BAUD_RATE);

    bool imu_initialization_success = init_imu();
    init_gps();
    init_motors();

    if (!imu_initialization_success) {
        while (true);
    }
}

void loop_normal() {
    read_incoming_packets();

    send_imu_data();
    send_gps_data();
}



void loop_calibration() {
    RawImuData raw;
    if (!read_raw_imu_data(raw)) return;

    char body[176];
    int body_length = snprintf(body, sizeof(body), "IMUCAL,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f", raw.ax, raw.ay, raw.az, raw.gx, raw.gy, raw.gz, raw.mx, raw.my, raw.mz);
    if (body_length <= 0 || body_length >= (int)sizeof(body)) return;

    const uint8_t checksum = compute_crc8(body, (size_t)body_length);
    char out[192];
    snprintf(out, sizeof(out), "$%s*%02X\r\n", body, checksum);
    Serial.print(out);
}


void loop() {
    if (CALIBRATE_IMU) loop_calibration();
    else loop_normal();
}
