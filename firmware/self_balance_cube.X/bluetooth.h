#ifndef BLUETOOTH_H
#define BLUETOOTH_H

// Text and plots sent to the tuner app over Bluetooth (uses serial.c).

void bt_printf(const char *fmt, ...);                  // send one line, printf style
void bt_send_plot(float *buf, int n, const char *name); // send a logged plot

#endif
