#include <stdio.h>
#include <stdarg.h>
#include <stdbool.h>
#include "serial.h"
#include "bluetooth.h"

void bt_printf(const char *fmt, ...) {
    char s[160];
    va_list args;
    va_start(args, fmt);
    vsnprintf(s, sizeof(s), fmt, args);
    va_end(args);
    putsU2(s);
}

// "index,value" lines: the tuners plot them, and a lost line shows as a gap
void bt_send_plot(float *buf, int n, const char *name) {
    bt_reliable = true; // retry instead of dropping lines
    bt_printf("%s Dumping %d samples...", name, n);
    for (int i = 0; i < n; i++) {
        bt_printf("%d,%.2f", i, buf[i]);
    }
    bt_printf("Dump finished!");
    flushU2();
    bt_reliable = false;
}
