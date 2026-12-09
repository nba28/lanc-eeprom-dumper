/* lanc_dumper: read a Sony camcorder's service-mode memory over LANC (EEPROM
 * backup, usage records, model info), acting as the RM-95 adjustment remote.
 * READ-ONLY: see gate.h for the only commands that can reach the camera.
 *
 * Talks to host/lancdump.py over USB serial (115200), one line each way:
 *   PC -> board:  "?"     -> "INFO lanc-dumper v3 pagesel=on addrpages=FD01 records=7A7"
 *                 "FF38"  -> "OK FF38" (sent for 4 frames) or "ERR FF38 <reason>"
 *   board -> PC:  every LANC frame as 16 hex digits, "NOLANC" (once a second
 *                 while there is no signal), "COLLISION ..." (read-back mismatch)
 *
 * LANC: 9600 baud, 8-byte frame per video field, LSB first, line LOW = 1.
 * The remote owns bytes 0-1, the camera bytes 2-7. Open-drain: the camera pulls
 * the line up to ~5 V, we only ever pull it low.
 *
 * WIRING (see README): LANC tip = data, sleeve = GND, ring (camera supply) unused.
 *   5 V boards (Uno, Nano, Pro Micro, Mega): tip -> LANC_PIN directly.
 *   STM32 boards: a 5 V tolerant (FT) pin, directly.
 *   3.3 V-only boards (RP2040, ESP32, ...): through a BSS138 level-shifter module.
 *
 * LED_BUILTIN blinks about twice a second while frames arrive, and is dark without a camera.
 *
 * Portable Arduino API only (pinMode/digitalRead/micros), plus the chip's watchdog
 * where the core has one: if the firmware ever hangs, the chip resets and the pin
 * goes back to an input, which releases the line.
 */
#include "gate.h"

/* ---- settings --------------------------------------------------------------- */
#ifndef LANC_PIN
#if defined(ARDUINO_DISCO_F407VG)
#define LANC_PIN PD1          /* STM32F4 Discovery: a 5 V tolerant pin */
#elif defined(ARDUINO_ARCH_ESP32)
#define LANC_PIN 4            /* GPIO 2 is a boot strapping pin on ESP32 */
#else
#define LANC_PIN 2
#endif
#endif

/* Pages where the address may move (bit n = page n): page 0 and the EEPROM pages
 * from your model's service manual, NEVER a RAM/command-register page. Other
 * pages can still be read: the PC sets the address on one of these pages and then
 * only steps the page. Default: DCR-TRV940/TRV950 (pages 0, 8, A-F). */
#ifndef ADDR_PAGES
#define ADDR_PAGES GATE_ADDR_PAGES_TRV950
#endif

/* Usage records on a command-register page (see gate.h): the cursor may move there
 * only between 00 and RECORDS_LO going down through FF, never onto 01..RECORDS_LO-1.
 * RECORDS_PAGE 0xFF = off. Default: DCR-TRV940/TRV950, page 7 from A7. */
#ifndef RECORDS_PAGE
#define RECORDS_PAGE GATE_REC_PAGE_TRV950
#endif
#ifndef RECORDS_LO
#define RECORDS_LO GATE_REC_LO_TRV950
#endif

/* 1 = allow the page-select switch 0:10 (00 <-> 01, RAM, never stored). The host only
 * uses it when asked ("dump full", "dump-ext", "pagesel") to read EEPROM pages
 * 1B/1E/1F, and always sets it back. Nothing else can ever change.
 * 0 = strictly read-only: no value can change at all, even if the PC asks. */
#ifndef ALLOW_PAGE_SELECT
#define ALLOW_PAGE_SELECT 1
#endif
/* ------------------------------------------------------------------------------ */

#define FW_VERSION  3
#define CMD_REPEATS 4         /* frames per command; the camera acts after 3-4 */

#if defined(__AVR__)
#include <avr/wdt.h>
#define WATCHDOG_START() wdt_enable(WDTO_500MS)
#define WATCHDOG_KICK()  wdt_reset()
#elif defined(ARDUINO_ARCH_STM32)
#include <IWatchdog.h>
#define WATCHDOG_START() IWatchdog.begin(500000)
#define WATCHDOG_KICK()  IWatchdog.reload()
#elif defined(ARDUINO_ARCH_RP2040) && !defined(ARDUINO_ARCH_MBED)
#define WATCHDOG_START() rp2040.wdt_begin(500)
#define WATCHDOG_KICK()  rp2040.wdt_reset()
#else
#define WATCHDOG_START() /* none on this core (the line is released on every exit path) */
#define WATCHDOG_KICK()
#endif

static gate_state cam;
static const gate_cfg cfg = {ADDR_PAGES, RECORDS_PAGE, RECORDS_LO, ALLOW_PAGE_SELECT};
static uint8_t cmd[2];
static int repeats;

/* Status LED: blinks ~2x per second while frames arrive, dark without a camera. */
static void led(bool on)
{
#ifdef LED_BUILTIN
    if (LED_BUILTIN != LANC_PIN)   /* never touch the LANC pin */
        digitalWrite(LED_BUILTIN, on ? HIGH : LOW);
#else
    (void)on;
#endif
}

static inline bool line_high() { return digitalRead(LANC_PIN) == HIGH; }
/* Open-drain by hand: "release" = input (no pull-up), "pull" = output low. Every core
 * starts the output latch low, so switching to output never drives the line high. */
static inline void pull_low() { pinMode(LANC_PIN, OUTPUT); digitalWrite(LANC_PIN, LOW); }
static inline void release()  { pinMode(LANC_PIN, INPUT); }

static void wait_until(uint32_t t)
{
    while ((int32_t)(micros() - t) < 0) {}
}

/* One frame into out[8]; if send, drive cmd into bytes 0-1. false = no camera. */
static bool lanc_frame(uint8_t out[8], bool send)
{
    /* Sync on the gap between frames: >= 3 ms of idle high (gaps between bytes are
     * < 0.5 ms). Give up after 100 ms. */
    uint32_t start = micros(), idle = start;
    while (micros() - idle < 3000) {
        if (!line_high()) idle = micros();
        if (micros() - start > 100000UL) return false;
    }
    for (int b = 0; b < 8; b++) {
        uint32_t w = micros(), limit = b == 0 ? 20000UL : 2000UL;
        while (line_high())
            if (micros() - w > limit) { release(); return false; }
        uint32_t edge = micros();   /* falling edge = start bit */
        uint8_t v = 0;
        for (int i = 0; i < 8; i++) {
            uint32_t t = edge + (uint32_t)(i + 1) * 10417UL / 100UL;   /* 104.17 us per bit */
            wait_until(t);
            if (send && b < 2) {
                if (cmd[b] >> i & 1) pull_low(); else release();
            }
            wait_until(t + 52);
            if (!line_high()) v |= (uint8_t)(1u << i);
        }
        wait_until(edge + 9UL * 10417UL / 100UL);   /* into the stop bit */
        release();
        out[b] = v;
    }
    release();
    return true;
}

static void handle_line(const char *line)
{
    uint8_t c[2];
    if (strcmp(line, "?") == 0) {
        Serial.print(F("INFO lanc-dumper v"));
        Serial.print(FW_VERSION);
        Serial.print(ALLOW_PAGE_SELECT ? F(" pagesel=on") : F(" pagesel=off"));
        char mask[24];
        snprintf(mask, sizeof mask, " addrpages=%04X", (unsigned)(ADDR_PAGES & 0xFFFF));
        Serial.print(mask);
        if (RECORDS_PAGE < 16) {
            snprintf(mask, sizeof mask, " records=%X%02X", (unsigned)RECORDS_PAGE, (unsigned)RECORDS_LO);
            Serial.print(mask);
        }
        Serial.println();
    } else if (!gate_parse_cmd(line, c)) {
        Serial.println(F("ERR bad line"));
    } else if (repeats > 0) {
        Serial.println(F("ERR busy"));   /* never cut a command short */
    } else {
        const char *why = gate_check(&cam, c, millis(), &cfg);
        char msg[16];
        snprintf(msg, sizeof msg, "%02X%02X", c[0], c[1]);
        if (why) {
            Serial.print(F("ERR "));
            Serial.print(msg);
            Serial.print(' ');
            Serial.println(why);
        } else {
            cmd[0] = c[0];
            cmd[1] = c[1];
            repeats = CMD_REPEATS;
            Serial.print(F("OK "));
            Serial.println(msg);
        }
    }
}

static void poll_serial()
{
    static char buf[24];
    static uint8_t len;
    while (Serial.available()) {
        char ch = (char)Serial.read();
        if (ch == '\r' || ch == '\n') {
            if (len) {
                buf[len] = '\0';
                handle_line(buf);
            }
            len = 0;
        } else if (len < sizeof buf - 1) {
            buf[len++] = ch;
        }
    }
}

void setup()
{
    release();
#ifdef LED_BUILTIN
    if (LED_BUILTIN != LANC_PIN) pinMode(LED_BUILTIN, OUTPUT);
#endif
    led(false);
    Serial.begin(115200);
    WATCHDOG_START();
}

void loop()
{
    static uint32_t last_nolanc;
    static uint8_t failed;
    WATCHDOG_KICK();
    poll_serial();

    bool sending = repeats > 0;
    uint8_t f[8];
    if (!lanc_frame(f, sending)) {
        repeats = 0;   /* drop the command; never carry it over to a reconnected camera */
        /* one damaged frame (noise, a wiggled plug) is not "no camera": 3 in a row are */
        if (failed < 3) failed++;
        if (failed >= 3) led(false);
        if (failed >= 3 && millis() - last_nolanc > 1000) {
            last_nolanc = millis();
            Serial.println(F("NOLANC"));
        }
        return;
    }
    failed = 0;
    static uint8_t frames;
    led(++frames / 15 & 1);
    /* replies during a moving command can still show the old position; FF00 moves nothing */
    if (!sending || (cmd[0] == 0xFF && cmd[1] == 0x00))
        gate_track(&cam, f, millis());
    if (sending) {
        repeats--;
        /* We read the line back while driving it. Anything else means another
         * device or a wiring fault: stop at once. */
        if (f[0] != cmd[0] || f[1] != cmd[1]) {
            repeats = 0;
            char msg[40];
            snprintf(msg, sizeof msg, "COLLISION %02X%02X read back %02X%02X", cmd[0], cmd[1], f[0], f[1]);
            Serial.println(msg);
        }
    }
    char hex[17];
    for (int i = 0; i < 8; i++) {
        hex[2 * i] = "0123456789ABCDEF"[f[i] >> 4];
        hex[2 * i + 1] = "0123456789ABCDEF"[f[i] & 15];
    }
    hex[16] = '\0';
    Serial.println(hex);
}
