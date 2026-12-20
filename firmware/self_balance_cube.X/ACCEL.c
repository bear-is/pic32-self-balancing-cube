#include <p32xxxx.h>
#include <stdint.h>
#include "delay.h"
#include "SPI.h"
#include "ACCEL.h"

// LSM6DSO IMU (WHO_AM_I = 0x6C) on SPI1, CS = RA3

volatile float gyro[3];
volatile float acc[3];
float gx_offset = 0.0f, gy_offset = 0.0f, gz_offset = 0.0f;

static int16_t data[6];

void init_imu(void) {
    initSPI();
    delay_ms(20);
    send_command(0x12, 0, 0x44); // CTRL3_C: BDU=1, IF_INC=1
    send_command(0x10, 0, 0x50); // CTRL1_XL: 208 Hz, +/-2 g
    send_command(0x11, 0, 0x54); // CTRL2_G: 208 Hz, 500 deg/s
    delay_ms(70);
}

uint8_t imu_who_am_i(void) {
    return send_command(0x0F, 1, 0);
}

static void read_raw(void) {
    uint8_t raw[12];
    read_spi_burst(0x22, raw, 12); // OUTX_L_G .. OUTZ_H_A
    for (int i = 0; i < 6; i++) {
        data[i] = (int16_t)(((uint16_t)raw[2 * i + 1] << 8) | raw[2 * i]);
    }
}

void read_imu(void) {
    read_raw();
    gyro[0] = (data[0] - gx_offset) * 0.0175f; // 500 deg/s range: 17.5 mdps per bit
    gyro[1] = (data[1] - gy_offset) * 0.0175f;
    gyro[2] = (data[2] - gz_offset) * 0.0175f;
    acc[0] = (float)data[3];
    acc[1] = (float)data[4];
    acc[2] = (float)data[5];
}

void offset_calibration(void) {
    const int samples = 1024;
    int32_t sum_x = 0, sum_y = 0, sum_z = 0;

    for (int i = 0; i < samples; i++) {
        read_raw();
        sum_x += data[0];
        sum_y += data[1];
        sum_z += data[2];
        delay_ms(6); // a new sample arrives about every 4.8 ms at 208 Hz
    }

    gx_offset = sum_x / (float)samples;
    gy_offset = sum_y / (float)samples;
    gz_offset = sum_z / (float)samples;
}
