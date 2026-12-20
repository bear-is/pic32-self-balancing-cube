#include <p32xxxx.h>
#include "ADC.h"

volatile float battery_volts = 0.0f;

void init_adc(void) {
    // 1. AN14 / RG6 as analog input
    ANSELGbits.ANSG6 = 1;
    TRISGbits.TRISG6 = 1;

    // 2. Configure while the ADC is off
    ADCCON1 = 0;
    ADCCON2 = 0;
    ADCCON3 = 0;
    ADCTRGMODE = 0;
    ADCTRG1 = 0;
    ADCTRG2 = 0;
    ADCTRG3 = 0;
    ADCIMCON1 = 0; // single-ended, unsigned
    ADCIMCON2 = 0;
    ADCIMCON3 = 0;
    ADC7CFG = DEVADC7;          // factory calibration for the shared core
    ADCCON1bits.SELRES = 3;     // 12-bit
    ADCCON1bits.STRGSRC = 1;    // software trigger starts a scan
    ADCCON2bits.ADCDIV = 4;     // TAD = 80 ns
    ADCCON2bits.SAMC = 63;      // 5.2 us sample time (high-impedance divider)
    ADCCSS1 = 0;
    ADCCSS2 = 0;
    ADCCSS1bits.CSS14 = 1;      // scan AN14 only
    ADCANCONbits.WKUPCLKCNT = 5;

    // 3. Turn on, wait for the reference, then enable core 7
    ADCCON1bits.ON = 1;
    while (!ADCCON2bits.BGVRRDY) {}
    while (ADCCON2bits.REFFLT) {}
    ADCANCONbits.ANEN7 = 1;
    while (!ADCANCONbits.WKRDY7) {}
    ADCCON3bits.DIGEN7 = 1;

    read_adc_raw(); // throw away the first conversion
}

uint16_t read_adc_raw(void) {
    ADCCON3bits.GSWTRG = 1;
    while (!ADCDSTAT1bits.ARDY14) {}
    return (uint16_t)(ADCDATA14 & 0x0FFF);
}

// counts -> pack volts: 3.3 V reference, 4.3:1 divider
float counts_to_volts(float counts) {
    return (counts / 4095.0f) * 3.30f * 4.30f;
}

void battery_update_now(void) {
    uint32_t sum = 0;
    for (int i = 0; i < 32; i++) sum += read_adc_raw();
    battery_volts = counts_to_volts((float)sum / 32.0f);
}

void battery_update(void) {
    // low-pass, ~1 s time constant (ignores dips from motor current)
    battery_volts += 0.1f * (counts_to_volts((float)read_adc_raw()) - battery_volts);
}
