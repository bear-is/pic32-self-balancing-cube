#include <p32xxxx.h>
#include <xc.h>
#include <stdint.h>
#include <stdbool.h>
#include "SPI.h"
#include "serial.h"

/*
 * Bluetooth: Adafruit Bluefruit LE SPI Friend on SPI1 (shared with the IMU).
 * CS = RA2, RST = RD0, IRQ = RJ5. It speaks SDEP, Adafruit's SPI protocol:
 *
 *   send:  0x10, command low byte, command high byte, length, up to 16 bytes
 *   reply: 0x20, command low byte, command high byte, length, up to 16 bytes
 *
 *   commands: 0x0A01 = send text over BLE, 0x0A02 = read received text
 *   0xFE as the first byte = Bluefruit busy (try again)
 *   0xFF while reading     = nothing ready yet (try again)
 *
 * IRQ only goes high when a reply is ready, so received text has to be
 * polled with 0x0A02 (the IRQ does not tell us about it).
 *
 * All waits use the core timer (100 ticks per microsecond) and time out,
 * so nothing here can hang the PIC. Timer 3 (the control loop, which also
 * uses SPI1) is masked only while the Bluefruit CS is low (~0.15 ms).
 */

static uint8_t tx_buf[16];
static uint8_t tx_len = 0;
static uint8_t rx_fifo[128];
static uint8_t rx_head = 0, rx_tail = 0; // head = write, tail = read
static uint32_t tx_backoff_until = 0;
static bool tx_backoff = false;

volatile bool bt_reliable = false; // true during plot dumps: retry instead of dropping

static bool expired(uint32_t start, uint32_t ticks) {
    return (uint32_t)(_CP0_GET_COUNT() - start) >= ticks;
}

static void wait_us(uint32_t us) {
    uint32_t t0 = _CP0_GET_COUNT();
    while (!expired(t0, us * 100u)) { }
}

static uint32_t bus_lock(void) { // stop the control loop from using SPI1
    uint32_t saved = IEC0bits.T3IE;
    IEC0bits.T3IE = 0;
    return saved;
}

static void bus_unlock(uint32_t saved) {
    if (saved) IEC0bits.T3IE = 1;
}

static void cs_low(void) {
    LATAbits.LATA3 = 1; // IMU CS off
    LATAbits.LATA2 = 0; // Bluefruit CS on
    wait_us(50);
}

static void cs_high(void) {
    LATAbits.LATA2 = 1;
}

// Send one SDEP command. Returns false if the Bluefruit stayed busy for 50 ms.
static bool sdep_send(uint16_t cmd, const uint8_t *payload, uint8_t len) {
    uint32_t t0 = _CP0_GET_COUNT();
    if (len > 16) len = 16;

    for (;;) {
        uint32_t s = bus_lock();
        cs_low();
        uint8_t first = (uint8_t)writeSPI(0x10);
        if (first != 0xFE) {
            writeSPI(cmd & 0xFF);
            writeSPI(cmd >> 8);
            writeSPI(len);
            for (uint8_t i = 0; i < len; i++) writeSPI(payload[i]);
            cs_high();
            bus_unlock(s);
            return true;
        }
        cs_high();
        bus_unlock(s);
        if (expired(t0, 5000000)) return false; // 50 ms
        wait_us(50);
    }
}

// Read one SDEP reply. Waits up to timeout_ms for IRQ (bus unlocked).
// Returns true for a reply packet (0x20); *cmd, payload, *len, *more filled.
static bool sdep_read(uint16_t *cmd, uint8_t *payload, uint8_t *len, bool *more,
                      uint32_t timeout_ms) {
    uint32_t t0 = _CP0_GET_COUNT();
    while (!PORTJbits.RJ5) {
        if (expired(t0, timeout_ms * 100000u)) return false;
    }

    uint32_t s = bus_lock();
    cs_low();

    // skip "busy" / "nothing yet" bytes, for up to 50 ms
    uint8_t type = 0xFE;
    t0 = _CP0_GET_COUNT();
    for (;;) {
        type = (uint8_t)writeSPI(0xFF);
        if (type != 0xFE && type != 0xFF) break;
        cs_high();
        bus_unlock(s);
        if (expired(t0, 5000000)) return false;
        wait_us(50);
        s = bus_lock();
        cs_low();
    }

    // look for a valid start byte: 0x20 reply, 0x40 alert, 0x80 error
    for (int i = 0; i < 24 && type != 0x20 && type != 0x80 && type != 0x40; i++) {
        type = (uint8_t)writeSPI(0xFF);
    }

    uint8_t lo = (uint8_t)writeSPI(0xFF);
    uint8_t hi = (uint8_t)writeSPI(0xFF);
    uint8_t lb = (uint8_t)writeSPI(0xFF);
    uint8_t n = lb & 0x7F;        // bit 7 = more packets follow
    bool ok = (type == 0x20 || type == 0x40);

    if (type == 0x80) n = 0;      // an error header has no payload
    if (n > 16) { n = 0; ok = false; }
    for (uint8_t i = 0; i < n; i++) {
        uint8_t b = (uint8_t)writeSPI(0xFF);
        if (payload) payload[i] = b;
    }
    cs_high();
    bus_unlock(s);

    if (cmd) *cmd = (uint16_t)((hi << 8) | lo);
    if (len) *len = n;
    if (more) *more = ok && (lb & 0x80);
    return ok && type == 0x20;
}

// Throw away any old reply still waiting (keeps us in step with the Bluefruit).
static void sdep_drain(void) {
    for (int i = 0; i < 8 && PORTJbits.RJ5; i++) {
        uint8_t junk[16];
        sdep_read(0, junk, 0, 0, 1);
    }
}

static void rx_push(uint8_t b) {
    uint8_t next = (uint8_t)((rx_head + 1) % sizeof(rx_fifo));
    if (next == rx_tail) return; // full: drop
    rx_fifo[rx_head] = b;
    rx_head = next;
}

static int rx_count(void) {
    return (int)((rx_head + sizeof(rx_fifo) - rx_tail) % sizeof(rx_fifo));
}

// Send a command and read back its reply (all parts).
// Received text (command 0x0A02) goes into rx_fifo.
static bool sdep_transact(uint16_t cmd, const uint8_t *tx, uint8_t txlen) {
    sdep_drain();
    if (!sdep_send(cmd, tx, txlen)) return false;

    for (int pkt = 0; pkt < 16; pkt++) {
        uint16_t rcmd = 0;
        uint8_t buf[16];
        uint8_t n = 0;
        bool more = false;
        if (!sdep_read(&rcmd, buf, &n, &more, 250)) return false;
        if (rcmd != cmd) continue; // an old reply, keep going
        if (cmd == 0x0A02) {
            for (uint8_t i = 0; i < n; i++) rx_push(buf[i]);
        }
        if (!more) return true;
    }
    return false;
}

void initU2(void) {
    initSPI();
    LATAbits.LATA2 = 1;
    // Same start-up as Adafruit's library: init command (0xBEEF), reset pulse,
    // then 1 s for the module to boot.
    sdep_send(0xBEEF, 0, 0);
    LATDbits.LATD0 = 1; wait_us(100);
    LATDbits.LATD0 = 0; wait_us(10000);
    LATDbits.LATD0 = 1;
    for (int i = 0; i < 1000; i++) wait_us(1000);
    sdep_drain();
    tx_len = 0;
    rx_head = rx_tail = 0;
}

void flushU2(void) {
    static uint8_t fail_streak = 0;
    if (tx_len == 0) return;
    if (bt_reliable) { // plot dump: retry for up to ~5 s so no sample is lost
        for (int tries = 0; tries < 20; tries++) {
            if (sdep_transact(0x0A01, tx_buf, tx_len)) { tx_len = 0; return; }
            wait_us(20000);
        }
        tx_len = 0;
        return;
    }
    if (tx_backoff && !expired(tx_backoff_until, 30000000)) { // 300 ms
        tx_len = 0; // link is struggling: drop the text, don't stall
        return;
    }
    tx_backoff = false;
    if (!sdep_transact(0x0A01, tx_buf, tx_len)) {
        // One slow reply is normal while the motors run (the text usually
        // went out anyway). Back off only after 3 in a row.
        if (++fail_streak >= 3) {
            fail_streak = 0;
            tx_backoff = true;
            tx_backoff_until = _CP0_GET_COUNT();
        }
    } else {
        fail_streak = 0;
    }
    tx_len = 0;
}

static void putU2(unsigned char c) {
    tx_buf[tx_len++] = c;
    if (tx_len >= 16) flushU2();
}

void putsU2(char *s) {
    while (*s) putU2((unsigned char)*s++);
    putU2('\r');
    putU2('\n');
}

int pollU2(void) {
    if (rx_count() > 0) return rx_count();
    sdep_transact(0x0A02, 0, 0);
    return rx_count();
}

void discardRxU2(void) {
    rx_head = rx_tail = 0;
}

unsigned char getU2(void) {
    flushU2();
    while (rx_count() == 0) {
        pollU2();
        if (rx_count() == 0) wait_us(50000); // poll every ~50 ms; faster starves the Bluefruit
    }
    uint8_t b = rx_fifo[rx_tail];
    rx_tail = (uint8_t)((rx_tail + 1) % sizeof(rx_fifo));
    return b;
}

// Wait for one full line of text (ends at \r or \n).
void getsU2(char *s, int len) {
    int i = 0;
    while (i < len - 1) {
        char c = (char)getU2();
        if (c == '\r' || c == '\n') {
            if (i == 0) continue; // skip a leftover \r or \n
            break;
        }
        s[i++] = c;
    }
    s[i] = '\0';
}
