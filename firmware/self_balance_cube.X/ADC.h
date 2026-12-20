#ifndef ADC_H
#define ADC_H

#include <xc.h>
#include <stdint.h>

// Battery: 3S LiPo -> 4.3:1 divider -> LM741 follower -> AN14 (RG6)

void init_adc(void);
uint16_t read_adc_raw(void);   // one conversion, 0..4095
void battery_update(void);     // one reading into the filtered voltage (every 100 ms)
void battery_update_now(void); // 32-reading average (only while the loop is stopped)

extern volatile float battery_volts;

#endif
