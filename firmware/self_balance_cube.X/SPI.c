#include <p32xxxx.h>
#include <stdint.h>
#include "delay.h"
#include "SPI.h"

/* SPI1 is shared:  IMU  CS = RA3,  Bluefruit CS = RA2 (both active low).
 * Bluefruit also uses RST = RD0 (active low) and IRQ = RJ5 (input).
 * Only one CS may be low at a time. Main-loop code that talks on SPI1 must
 * mask the Timer 3 interrupt while its CS is low (serial.c does this).    */
void initSPI(void)
{
    static int done = 0;
    if (done) return;           /* init_imu() and initU2() both call this */
    done = 1;

    TRISAbits.TRISA3 = 0; LATAbits.LATA3 = 1;   /* IMU CS idle high       */
    TRISAbits.TRISA2 = 0; LATAbits.LATA2 = 1;   /* Bluefruit CS idle high */
    TRISDbits.TRISD0 = 0; LATDbits.LATD0 = 1;   /* Bluefruit RST high     */
    TRISJbits.TRISJ5 = 1;                       /* Bluefruit IRQ input    */

    RPD10R = 5;             /* SDO1 (MOSI) on RPD10 */
    SDI1R  = 13;            /* SDI1 (MISO) on RPA14 */
    TRISDbits.TRISD1 = 0;   /* SCK1 */

    SPI1CON = 0;
    SPI1BRG = 19;           /* 100 MHz / (2*(19+1)) = 2.5 MHz (Bluefruit max) */
    SPI1STATbits.SPIROV = 0;
    SPI1CON = 0x8120;       /* ON, CKE=1 (mode 0), master, 8-bit */
    while (SPI1STATbits.SPIRBF) { (void)SPI1BUF; }
}

int writeSPI(int i)
{
    SPI1BUF = i;
    while (!SPI1STATbits.SPIRBF);
    return SPI1BUF & 0xFF;
}

uint8_t send_command(int address, int type, int val)
{
    uint8_t data = 0xFF;
    int command = (type == 1) ? (0x80 | address) : address;
    LATAbits.LATA2 = 1;     /* never talk to IMU with Bluefruit selected */
    LATAbits.LATA3 = 0;
    writeSPI(command);
    if (type) data = (uint8_t)writeSPI(0);
    else      writeSPI(val);
    LATAbits.LATA3 = 1;
    return data;
}

void read_spi_burst(int address, uint8_t *buffer, int length)
{
    int command = 0x80 | (address & 0x7F);
    LATAbits.LATA2 = 1;
    LATAbits.LATA3 = 0;
    writeSPI(command);
    for (int i = 0; i < length; i++) buffer[i] = (uint8_t)writeSPI(0);
    LATAbits.LATA3 = 1;
}
