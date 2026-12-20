#include <p32xxxx.h>
#include <stdbool.h>
#include <stdlib.h>

void init_PWM(void) {
    TRISJbits.TRISJ13 = 0;
    LATJbits.LATJ13 = 0; // Brake bar engaged

    ANSELBbits.ANSB3 = 0; // Disable analog mode on RB3 (AN3)

    // Motor A (index 0) -> OC4 on RB3
    TRISBbits.TRISB3 = 0;
    RPB3R = 11; // 0b1011 = OC4 on RPB3

    // Motor B (index 1) -> OC2 on RB14 (was UART2 TX). RB14 is also AN9,
    // so switch it to digital first.
    ANSELBbits.ANSB14 = 0;
    LATBbits.LATB14 = 1;  // idle high = motor stopped until OC2 takes over
    TRISBbits.TRISB14 = 0;
    RPB14R = 11; // 0b1011 = OC2 on RPB14 (PPS output group 4)

    // Motor C (index 2) -> OC1 on RF2
    TRISFbits.TRISF2 = 0;
    RPF2R = 12; // 0b1100 = OC1 on RPF2 (11 selects OC2)

    // Direction pins
    TRISHbits.TRISH9 = 0; // A cc/ccw
    LATHbits.LATH9 = 0;

    TRISKbits.TRISK4 = 0; // B cc/ccw
    LATKbits.LATK4 = 0;

    TRISKbits.TRISK5 = 0; // C cc/ccw
    LATKbits.LATK5 = 0;

    // Timer 2 @ ~20 kHz (assuming 100 MHz PBCLK3)
    T2CON = 0x0000;
    PR2 = 5000;

    OC4R = 5000; OC4RS = 5000;
    OC2R = 5000; OC2RS = 5000;
    OC1R = 5000; OC1RS = 5000;

    // All three in PWM mode without fault pin (OCM = 0b110), Timer 2 source
    OC4CON = 0x8006; // A
    OC2CON = 0x8006; // B
    OC1CON = 0x8006; // C

    T2CON = 0x8000;
}

void set_PWM(int motor, int speed) {
    if (speed > 5000) speed = 5000;
    if (speed < -5000) speed = -5000;

    bool dir = (speed < 0) ? 0 : 1;
    int duty = 5000 - abs(speed);

    switch (motor) {
        case 0:
            LATHbits.LATH9 = dir;
            OC4RS = duty;
            break;
        case 1:
            LATKbits.LATK4 = dir;
            OC2RS = duty;
            break;
        case 2:
            LATKbits.LATK5 = dir;
            OC1RS = duty;
            break;
    }
}
