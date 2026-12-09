/* Command gate for lanc-service-reader. Plain C, no Arduino calls, so
 * tests/test_gate.c compiles the exact same code on a PC.
 *
 * Every command from the PC passes gate_check() before it reaches the LANC
 * line. Anything not listed here is refused. There is no STORE (FF32) and no
 * write path in this project at all.
 *
 * RM-95 service-remote codes (Sony service manuals, "Adjustment remote
 * commander", HOLD switch on SERVICE: byte 0 = FF):
 *   FF00         read the current page:address:data, changes nothing
 *   FF67 / FF65  page + / -        (EDIT SEARCH +/-)
 *   FF38 / FF36  address + / -     (FF / REW)
 *   FF34 / FF30  data + / -        (PLAY / STOP)   only for 0:10, see below
 * The camera answers with byte 5 = Fx: page = byte 4 >> 4, address = byte 6,
 * data = byte 7.
 */
#ifndef LANC_GATE_H
#define LANC_GATE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool valid;          /* page:address seen in two identical replies since the last move */
    bool data_ok;        /* ...and the data matched too (live cells never do) */
    bool have_cand;
    uint32_t when_ms;    /* when it was last confirmed */
    uint8_t page, addr, data;
    uint8_t cand[3];     /* last reply, waiting for a second identical one */
} gate_state;

/* Feed every frame, except those received while a moving command is still being
 * repeated (the camera acts on the 3rd-4th repeat, so those can show the old
 * position). Position is confirmed by two identical replies. */
static void gate_track(gate_state *s, const uint8_t f[8], uint32_t now_ms)
{
    if ((f[5] & 0xF0) != 0xF0) return;   /* not a service-mode reply */
    uint8_t r[3] = {(uint8_t)(f[4] >> 4), f[6], f[7]};
    if (s->have_cand && r[0] == s->cand[0] && r[1] == s->cand[1]) {
        s->valid = true;
        s->data_ok = r[2] == s->cand[2];
        s->when_ms = now_ms;
        s->page = r[0];
        s->addr = r[1];
        s->data = r[2];
    }
    s->cand[0] = r[0];
    s->cand[1] = r[1];
    s->cand[2] = r[2];
    s->have_cand = true;
}

static bool gate_fresh(const gate_state *s, uint32_t now_ms)
{
    return s->valid && now_ms - s->when_ms <= 500;
}

/* Address +/- (38/36) is one bit away from data -/STORE (30/32): a glitch on the
 * line could turn one into the other, and on RAM/command pages a data change acts
 * at once (on the DCR-TRV940/950, some of those registers start factory
 * initialization). So address +/- only goes out on a freshly confirmed page whose
 * bit is set in addr_pages: page 0 (switches) and the EEPROM pages, where changes
 * stay in RAM until a STORE, which this project never sends. Elsewhere only
 * page +/- and FF00 are sent. DCR-TRV940/950: pages 0, 8, A-F = 0xFD01. */
#define GATE_ADDR_PAGES_TRV950 0xFD01u

static bool gate_addr_page(uint8_t page, uint16_t addr_pages)
{
    return page < 16 && (addr_pages >> page & 1);
}

/* Usage records on a command-register page (DCR-TRV940/950: page 7, A7-CD). The
 * camera puts the cursor at address 00 when it enters a page, and 00-03 there are
 * the registers that matter (initialization triggers, NTSC/PAL). So on rec_page the
 * cursor may only travel 00 -> FF -> ... -> rec_lo and back: address - from 00 or
 * from above rec_lo, address + from rec_lo or above (FF + 1 = 00). It never reaches
 * 01 .. rec_lo - 1. rec_page = 0xFF: off. */
#define GATE_REC_PAGE_TRV950 0x7
#define GATE_REC_LO_TRV950   0xA7

static bool gate_records_move(const gate_state *s, uint8_t key, uint8_t rec_page, uint8_t rec_lo)
{
    if (s->page != rec_page || rec_lo == 0)
        return false;
    if (key == 0x36) return s->addr == 0x00 || s->addr > rec_lo;
    if (key == 0x38) return s->addr >= rec_lo;
    return false;
}

/* Optional (allow_page_select): the page-select switch 0:10, 00 <-> 01, which
 * makes pages B/E/F show 1B/1E/1F. It's a RAM switch (no STORE needed), changed
 * one step at a time and only from a fresh, stable reading of exactly 0:10 = 00
 * (for +) or 01 (for -), so it can never go anywhere else. */
static bool gate_page_select(const gate_state *s, uint8_t key, uint32_t now_ms)
{
    if (!gate_fresh(s, now_ms) || !s->data_ok || s->page != 0x0 || s->addr != 0x10) return false;
    return (key == 0x34 && s->data == 0x00) || (key == 0x30 && s->data == 0x01);
}

/* NULL = the command may be sent, otherwise the reason it is refused.
 * Accepting anything other than FF00 forgets the position until new replies. */
typedef struct {
    uint16_t addr_pages;     /* bit n: address +/- allowed on page n */
    uint8_t rec_page, rec_lo;
    bool page_select;        /* 0:10, 00 <-> 01 */
} gate_cfg;

static const char *gate_check(gate_state *s, const uint8_t cmd[2], uint32_t now_ms,
                              const gate_cfg *cfg)
{
    const char *why = 0;
    uint8_t k = cmd[1];
    if (cmd[0] != 0xFF)
        why = "only service-mode commands (FF..)";
    else if (k == 0x00 || k == 0x67 || k == 0x65)
        why = 0;
    else if (k == 0x38 || k == 0x36)
        why = gate_fresh(s, now_ms) && (gate_addr_page(s->page, cfg->addr_pages) ||
                                        gate_records_move(s, k, cfg->rec_page, cfg->rec_lo))
                  ? 0 : "address +/- only on a confirmed ADDR_PAGES page or records window";
    else if (k == 0x34 || k == 0x30)
        why = !cfg->page_select ? "data +/- is off (ALLOW_PAGE_SELECT = 0)"
              : gate_page_select(s, k, now_ms) ? 0 : "data +/- only for 0:10, 00 <-> 01";
    else
        why = "not allowed";
    if (!why && k != 0x00)
        s->valid = s->have_cand = false;   /* it may move: re-confirm before the next step */
    return why;
}

static int gate_hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* "FF38" -> {0xFF, 0x38}. Exactly 4 hex digits, nothing else. */
static bool gate_parse_cmd(const char *s, uint8_t out[2])
{
    for (int i = 0; i < 2; i++) {
        int hi = gate_hexval(s[2 * i]), lo = hi < 0 ? -1 : gate_hexval(s[2 * i + 1]);
        if (hi < 0 || lo < 0) return false;
        out[i] = (uint8_t)(hi << 4 | lo);
    }
    return s[4] == '\0';
}

#endif
