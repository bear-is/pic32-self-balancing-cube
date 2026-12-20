#ifndef SPI_H
#define SPI_H
#include <stdint.h>

void    initSPI(void);
int     writeSPI(int i);
uint8_t send_command(int address, int type, int val);           /* IMU only */
void    read_spi_burst(int address, uint8_t *buffer, int length); /* IMU only */

#endif
