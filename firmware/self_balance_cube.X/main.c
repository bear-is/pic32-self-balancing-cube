#include <p32xxxx.h>
#include <xc.h>
#include <sys/attribs.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "config_bits.h"
#include "delay.h"
#include "SPI.h"
#include "ACCEL.h"
#include "PWM.h"
#include "serial.h"
#include "bluetooth.h"
#include "ADC.h"

/*
 * Self-balancing reaction wheel cube, PIC32MZ.
 *
 * Every 10 ms (Timer 3) the cube reads the IMU, works out which way is "up",
 * finds the nearest balance point (edge A, B, C or the corner) and drives
 * the wheels. Edges use one wheel, the corner uses all three.
 *
 * Bluetooth commands:
 *   d           start (hold it near a balance point); any key stops, then the plot is sent
 *   k K1 K2 K3  edge gains          c K1 K2 K3  corner gains
 *   y v         corner yaw gain     m tau beta  corner motor model (m 0 = off)
 *   n a b       move the last balance point by a (and b) degrees    r  reset the points
 *   v           battery             g           show the gains
 */

// Gains (reference project's units, PWM +/-255; K1 and K2 are scaled by 5000/255)
float K1 = 160.0f, K2 = 10.5f, K3 = 0.016f;     // edges (one wheel)
float CK1 = 100.0f, CK2 = 12.0f, CK3 = 0.016f;  // corner (three wheels)
float Kyaw = 0.002f;                            // corner: slows the yaw spin
float bemf_tau = 0.7f, bemf_beta = 1.0f;        // corner motor model (tau 0 = off)

// Direction the cube turns when wheel A, B or C gets a positive PWM (IMU frame)
const float axis[3][3] = {
    { 0.4096f, -0.7089f, 0.5742f},  // A
    {-0.8134f,  0.0012f, 0.5817f},  // B
    { 0.4131f,  0.7053f, 0.5761f},  // C
};

// Balance points: the accelerometer's "up" direction when balanced there
#define CORNER 3
const float up_default[4][3] = {
    { 0.29956311f,  -0.489997745f,  -0.818635464f},  // edge A (measured)
    {-0.5817312f,    0.00254556094f, -0.813377142f}, // edge B (geometry)
    { 0.285529792f,  0.500419617f,  -0.817345023f},  // edge C (geometry)
    {-0.0057f,       0.0254f,       -0.9997f},       // corner (measured)
};
const char *const point_name[4] = {"edge A", "edge B", "edge C", "corner"};
const char *const point_tag[4] = {"eA", "eB", "eC", "cor"}; // short names for the tuners
float up_target[4][3];       // balance points in use ('n' moves them)
float e1[4][3], e2[4][3];    // the two tilt directions at each point

// Control loop
#define STOPPED 0            // loop off
#define ARMED   1            // waiting to be held near a balance point
#define RUNNING 2            // balancing
#define FALLEN  3            // fell over
volatile int state = STOPPED;
volatile uint32_t tick = 0;  // +1 every 10 ms

float up[3];                 // estimated "up" direction
int up_initialized = 0;
float tilt1, tilt2;          // degrees away from the balance point
float rate1, rate2;          // deg/s, filtered
int target = CORNER;         // balance point in use
int last_target = CORNER;    // last one that started ('n' moves it)
int engage_count = 0;
int32_t wheel_speed[3];      // summed PWM (what K3 multiplies)
int pwm[3];
float speed_model[3];        // corner motor model
bool model_on = false;
int sat_ticks = 0;           // corner: how long a wheel has been at full PWM

// Plot log: 30 s of tilt
float angle_log[3000], angle_log2[3000];
volatile int log_count = 0;

// Battery
bool bat_cutoff = false;
int bat_low_count = 0;

void stop_all_motors(void) {
    set_PWM(0, 0);
    set_PWM(1, 0);
    set_PWM(2, 0);
    LATJbits.LATJ13 = 0; // brake
}

float dot(const float *a, const float *b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

void normalize(float *a) {
    float l = sqrtf(dot(a, a));
    a[0] /= l; a[1] /= l; a[2] /= l;
}

// e1 = the wheel's axis (corner: wheel A's) made perpendicular to up, e2 = up x e1
void make_tilt_axes(int t) {
    float *u = up_target[t];
    const float *ref = axis[(t == CORNER) ? 0 : t];
    normalize(u);
    float d = dot(ref, u);
    for (int k = 0; k < 3; k++) e1[t][k] = ref[k] - d * u[k];
    normalize(e1[t]);
    e2[t][0] = u[1] * e1[t][2] - u[2] * e1[t][1];
    e2[t][1] = u[2] * e1[t][0] - u[0] * e1[t][2];
    e2[t][2] = u[0] * e1[t][1] - u[1] * e1[t][0];
}

void reset_points(void) {
    for (int t = 0; t < 4; t++) {
        for (int k = 0; k < 3; k++) up_target[t][k] = up_default[t][k];
        make_tilt_axes(t);
    }
}

// Measure the battery now (only while the loop is stopped)
void battery_check(void) {
    battery_update_now();
    bat_cutoff = (battery_volts >= 6.0f && battery_volts < 9.9f);
    bat_low_count = bat_cutoff ? 20 : 0;
}

// Send PWM to motor m and update its wheel speed
void motor_out(int m, int p) {
    const float dt = 10 * 0.001f;
    if (p > 5000) p = 5000;
    if (p < -5000) p = -5000;
    if (model_on) {
        // corner motor model: the wheel settles at the speed this PWM holds
        speed_model[m] += ((float)p - speed_model[m]) * (dt / bemf_tau);
        wheel_speed[m] = (int32_t)(speed_model[m] * (bemf_tau / dt));
    } else {
        wheel_speed[m] += p;
    }
    pwm[m] = p;
    set_PWM(m, p);
}

void __ISR(_TIMER_3_VECTOR, IPL5SRS) T3Interrupt(void) {
    const float dt = 10 * 0.001f;
    const float scale = 5000.0f / 255.0f;
    IFS0bits.T3IF = 0;
    read_imu();
    tick++;

    // Battery: motors off after 2 s below 9.9 V (3.3 V per cell)
    if (tick % 10 == 0) {
        battery_update();
        if (battery_volts >= 6.0f && battery_volts < 9.9f) {
            if (bat_low_count < 20 && ++bat_low_count >= 20) bat_cutoff = true;
        } else if (bat_low_count > 0) {
            bat_low_count--;
        }
    }

    // 1. Which way is up: turn it with the gyro, pull it slowly towards the accelerometer
    float Gyro_amount = (state == RUNNING) ? 0.996f : 0.98f;
    float a[3] = {acc[0], acc[1], acc[2]};
    float w[3] = {gyro[0], gyro[1], gyro[2]};
    float al = sqrtf(dot(a, a));
    if (al > 1.0f) { // skip a bad read (all zeros)
        a[0] /= al; a[1] /= al; a[2] /= al;
        if (!up_initialized) {
            up[0] = a[0]; up[1] = a[1]; up[2] = a[2];
            up_initialized = 1;
        } else {
            float wr[3] = {w[0] * 0.01745329f, w[1] * 0.01745329f, w[2] * 0.01745329f}; // rad/s
            float c0 = up[1] * wr[2] - up[2] * wr[1];
            float c1 = up[2] * wr[0] - up[0] * wr[2];
            float c2 = up[0] * wr[1] - up[1] * wr[0];
            up[0] += c0 * dt; up[1] += c1 * dt; up[2] += c2 * dt;
            float k = 1.0f - Gyro_amount;
            up[0] += k * (a[0] - up[0]);
            up[1] += k * (a[1] - up[1]);
            up[2] += k * (a[2] - up[2]);
            normalize(up);
        }
    }

    // 2. Nearest balance point
    int best = 0;
    for (int t = 1; t < 4; t++) {
        if (dot(up, up_target[t]) > dot(up, up_target[best])) best = t;
    }
    float near_deg = acosf(fminf(dot(up, up_target[best]), 1.0f)) * 57.29578f;

    // 3. Tilt (deg) and tilt rate (deg/s) away from the balance point
    int t = (state == RUNNING) ? target : best;
    float *us = up_target[t];
    float th[3] = {up[1] * us[2] - up[2] * us[1],
                   up[2] * us[0] - up[0] * us[2],
                   up[0] * us[1] - up[1] * us[0]};
    float t1 = dot(th, e1[t]) * 57.29578f;
    float t2 = dot(th, e2[t]) * 57.29578f;
    float r1 = dot(w, e1[t]);
    float r2 = dot(w, e2[t]);
    rate1 = 0.4f * r1 + (1.0f - 0.4f) * rate1;
    rate2 = 0.4f * r2 + (1.0f - 0.4f) * rate2;
    tilt1 = t1; tilt2 = t2;

    // 4. Start once it is held within 4 deg of a balance point for 0.2 s
    if (state == ARMED) {
        if (near_deg < 4.0f && !bat_cutoff) engage_count++;
        else engage_count = 0;
        if (engage_count >= 20) {
            target = best;
            last_target = best;
            model_on = (bemf_tau > 0.0f) && (best == CORNER);
            for (int m = 0; m < 3; m++) { wheel_speed[m] = 0; pwm[m] = 0; speed_model[m] = 0.0f; }
            sat_ticks = 0;
            rate1 = r1; rate2 = r2;
            log_count = 0; // plot the latest try
            set_PWM(0, 0); set_PWM(1, 0); set_PWM(2, 0);
            LATJbits.LATJ13 = 1; // brake off
            LATHbits.LATH2 = 1;  // LED on
            state = RUNNING;
        }
        return;
    }
    if (state != RUNNING) return;

    // 5. Fallen? Edges: past 25 deg, the run is over.
    //    Corner: past 10 deg or a wheel at full power for 0.6 s; then it waits
    //    to be put back on a balance point.
    bool corner = (target == CORNER);
    if (corner && (abs(pwm[0]) >= 5000 || abs(pwm[1]) >= 5000 || abs(pwm[2]) >= 5000)) sat_ticks++;
    else sat_ticks = 0;
    if (sqrtf(t1 * t1 + t2 * t2) > (corner ? 10.0f : 25.0f) || sat_ticks >= 60 || bat_cutoff) {
        stop_all_motors();
        LATHbits.LATH2 = 0;
        engage_count = 0;
        state = (corner && !bat_cutoff) ? ARMED : FALLEN;
        return;
    }

    if (!corner) {
        // 6a. Edge, one wheel:  PWM = -(K1*tilt + K2*rate) + K3*wheel speed
        //     (tilt here is balance point minus measured, so this is the README's
        //     K1*error + K2*error rate + K3*wheel speed with error = -tilt)
        int m = target;
        float u = -(K1 * scale * t1 + K2 * scale * rate1) + K3 * (float)wheel_speed[m];
        motor_out(m, (int)u);
    } else {
        // 6b. Corner: wanted torque T = -(K1*tilt + K2*rate), shared over the
        //     three wheels by projecting it onto each wheel's axis. K3 acts on
        //     the tilt part of the wheel speeds, Kyaw on the yaw part.
        float p1 = CK1 * scale * t1 + CK2 * scale * rate1;
        float p2 = CK1 * scale * t2 + CK2 * scale * rate2;
        float T[3], S[3] = {0, 0, 0};
        for (int k = 0; k < 3; k++) {
            T[k] = -(p1 * e1[CORNER][k] + p2 * e2[CORNER][k]);
            for (int m = 0; m < 3; m++) S[k] += (float)wheel_speed[m] * axis[m][k];
        }
        float sy = dot(S, us);
        float Sp[3] = {S[0] - sy * us[0], S[1] - sy * us[1], S[2] - sy * us[2]};
        int p[3];
        for (int m = 0; m < 3; m++) {
            float u = dot(T, axis[m]) + CK3 * dot(Sp, axis[m]) - Kyaw * sy * dot(axis[m], us)
                    + (model_on ? bemf_beta * speed_model[m] : 0.0f);
            p[m] = (int)u;
        }
        for (int m = 0; m < 3; m++) motor_out(m, p[m]);
    }

    // 7. Plot log
    if (log_count < 3000) {
        angle_log2[log_count] = t2;
        angle_log[log_count++] = t1;
    }
}

void init_T3INT(void) {
    T3CON = 0x0070;  // off, 1:256
    TMR3 = 0;
    PR3 = 3905;      // 100 MHz / 256 / 3906 = 100 Hz (10 ms)
    IFS0bits.T3IF = 0;
    IPC3bits.T3IP = 5;
    PRISSbits.PRI5SS = 5;
    INTCONbits.MVEC = 1;
    IEC0bits.T3IE = 0;
    asm("ei");
}

void wait_ticks(uint32_t n) {
    uint32_t from = tick;
    while ((uint32_t)(tick - from) < n) { }
}

// 'd': balance until a key is pressed or it falls off an edge, then send the plot
void run(void) {
    delay_ms(50);
    pollU2();
    discardRxU2(); // drop the rest of "d\r\n"
    battery_check();

    bt_printf("AUTO run: hold it near a balance point. Any key = stop");
    flushU2();
    log_count = 0;
    engage_count = 0;
    up_initialized = 0;
    state = ARMED;
    IEC0bits.T3IE = 1; // start the 10 ms loop
    T3CONbits.ON = 1;

    bool killed = false;
    int seconds = 0;
    while ((state == ARMED || state == RUNNING) && !bat_cutoff) {
        wait_ticks(5); // check Bluetooth every 50 ms
        if (pollU2() > 0) { killed = true; break; }
        if (tick % 100 < 5) { // once a second
            if (state == RUNNING)
                bt_printf("RUN %s t=%.1f/%.1f p=%d/%d/%d s=%ld/%ld/%ld", point_tag[target], tilt1, tilt2,
                          pwm[0], pwm[1], pwm[2], (long)(wheel_speed[0] / 1000),
                          (long)(wheel_speed[1] / 1000), (long)(wheel_speed[2] / 1000));
            else
                bt_printf("ARM");
            if (++seconds % 5 == 0) bt_printf("BAT:%.2f", battery_volts);
            flushU2();
        }
    }

    IEC0bits.T3IE = 0; // stop the loop
    T3CONbits.ON = 0;
    state = STOPPED;
    stop_all_motors();
    LATHbits.LATH2 = 0;
    discardRxU2();
    bt_printf(killed ? "KILLED by user!" : bat_cutoff ? "STOPPED: battery low." : "Fell over (past cut-off angle).");

    int n = log_count;
    if (n == 0) { bt_printf("It never engaged, nothing to dump."); return; }
    bt_send_plot(angle_log, n, "Tilt 1:");
    if (target == CORNER) {
        delay_ms(500);
        bt_send_plot(angle_log2, n, "Tilt 2:");
    }
}

int main(void) {
    char s[96];
    float v1, v2, v3;

    TRISHbits.TRISH2 = 0;  // LED
    LATHbits.LATH2 = 0;
    TRISJbits.TRISJ13 = 0; // brake for all motors (low = brake)

    initDelay();
    delay_ms(1);
    init_PWM();
    stop_all_motors();
    init_imu();
    initU2();              // Bluetooth
    init_adc();
    battery_check();

    bt_printf("Calibrating gyro: keep the cube STILL (6 s)...");
    flushU2();
    offset_calibration();
    init_T3INT();
    reset_points();

    while (1) {
        bt_printf("Commands: d | k K1 K2 K3 | c K1 K2 K3 | y v | m tau beta | n a b | r | v | g");
        getsU2(s, sizeof(s));
        int count = sscanf(s + 1, "%f %f %f", &v1, &v2, &v3); // numbers after the letter

        if (s[0] == 'd') {
            run();
        } else if (s[0] == 'k' && count == 3) {
            K1 = v1; K2 = v2; K3 = v3;
            bt_printf("Updated -> K1=%.3f, K2=%.3f, K3=%.5f", K1, K2, K3);
        } else if (s[0] == 'c' && count == 3) {
            CK1 = v1; CK2 = v2; CK3 = v3;
            bt_printf("Corner -> CK1=%.3f, CK2=%.3f, CK3=%.5f", CK1, CK2, CK3);
        } else if (s[0] == 'y' && count >= 1) {
            Kyaw = v1;
            bt_printf("Updated Kyaw = %.4f", Kyaw);
        } else if (s[0] == 'm' && count >= 1) {
            bemf_tau = v1;
            if (count >= 2) bemf_beta = v2;
            if (v1 > 0.0f) bt_printf("Motor model -> tau=%.2f s, beta=%.2f", bemf_tau, bemf_beta);
            else bt_printf("Motor model off");
        } else if (s[0] == 'n' && count >= 1) {
            // move the last balance point so the plot reads v1 (v2) degrees lower
            int t = last_target;
            if (count < 2 || t != CORNER) v2 = 0.0f;
            for (int k = 0; k < 3; k++)
                up_target[t][k] += v1 * 0.01745329f * e2[t][k] - v2 * 0.01745329f * e1[t][k];
            make_tilt_axes(t);
            bt_printf("%s balance point moved by %.2f / %.2f deg", point_name[t], v1, v2);
        } else if (s[0] == 'r') {
            reset_points();
            bt_printf("Balance points reset.");
        } else if (s[0] == 'v') {
            battery_check();
            bt_printf("BAT:%.2f", battery_volts);
        } else if (s[0] == 'g') {
            bt_printf("Current -> K1=%.3f, K2=%.3f, K3=%.5f", K1, K2, K3);
            bt_printf("Corner -> CK1=%.3f, CK2=%.3f, CK3=%.5f, Kyaw=%.4f", CK1, CK2, CK3, Kyaw);
            bt_printf("Motor model -> tau=%.2f s, beta=%.2f", bemf_tau, bemf_beta);
        } else {
            bt_printf("Unknown command");
        }
    }
}
