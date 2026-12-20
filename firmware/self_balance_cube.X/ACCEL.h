#ifndef ACCEL_H
#define ACCEL_H

void init_imu(void);
uint8_t imu_who_am_i(void);
void read_imu(void);            // reads gx gy gz ax ay az into gyro[] and acc[]
void offset_calibration(void);  // cube must sit still for ~6 s

extern volatile float gyro[3];  // deg/s, offset removed
extern volatile float acc[3];   // raw counts (only the direction is used)
extern float gx_offset, gy_offset, gz_offset;

#endif // ACCEL_H
