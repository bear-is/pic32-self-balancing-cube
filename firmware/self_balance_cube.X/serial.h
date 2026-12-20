#ifndef SERIAL_H
#define SERIAL_H
#include <stdbool.h>

// Bluetooth text in and out (Bluefruit LE SPI Friend). The names are the
// same as the old UART2 functions, so the rest of the code reads the same.

void initU2(void);               // Bluefruit reset + 1 s boot
void putsU2(char *s);            // queue one line (adds \r\n), sent in 16-byte packets
void flushU2(void);              // send whatever is queued now
int pollU2(void);                // ask the Bluefruit once; returns bytes waiting
unsigned char getU2(void);       // wait for one received byte
void discardRxU2(void);          // drop everything received
void getsU2(char *s, int len);   // wait for one line

extern volatile bool bt_reliable; // true = retry slow packets (plot dumps)

#endif
