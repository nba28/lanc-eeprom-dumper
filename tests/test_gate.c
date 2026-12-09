/* PC-side check of the command gate:
 *   cc -Wall -Wextra tests/test_gate.c -o /tmp/test_gate && /tmp/test_gate
 */
#include "../firmware/lanc_dumper/gate.h"
#include <assert.h>
#include <stdio.h>

static int ok(gate_state *s, uint8_t a, uint8_t b, uint32_t t, bool ps)
{
    uint8_t c[2] = {a, b};
    return gate_check(s, c, t, GATE_ADDR_PAGES_TRV950, ps) == NULL;
}

static void reply(gate_state *s, uint8_t p, uint8_t a, uint8_t d, uint32_t t)
{
    uint8_t f[8] = {0, 0, 0, 0, (uint8_t)(p << 4), 0xF0, a, d};
    gate_track(s, f, t);
}

static void at(gate_state *s, uint8_t p, uint8_t a, uint8_t d, uint32_t t)
{
    reply(s, p, a, d, t);
    reply(s, p, a, d, t);
}

static int count(const gate_state *s, uint32_t t, bool ps)   /* every 2-byte command, each on a copy */
{
    int n = 0;
    for (int a = 0; a < 256; a++)
        for (int b = 0; b < 256; b++) {
            gate_state c = *s;
            n += ok(&c, (uint8_t)a, (uint8_t)b, t, ps);
        }
    return n;
}

int main(void)
{
    gate_state s = {0};
    uint8_t c[2];
    assert(gate_parse_cmd("ff38", c) && c[0] == 0xFF && c[1] == 0x38);
    assert(!gate_parse_cmd("FF3", c) && !gate_parse_cmd("FF388", c) && !gate_parse_cmd("FG38", c));

    /* tracking: two replies with the same page:address; glitches and status frames don't count */
    reply(&s, 5, 0x0A, 0x03, 100);
    assert(!s.valid);
    uint8_t status[8] = {0, 0, 0, 0, 0x01, 0x42, 0xFF, 0x7F};
    gate_track(&s, status, 110);
    reply(&s, 5, 0x0A, 0x03, 117);
    assert(s.valid && s.page == 5 && s.addr == 0x0A && s.data == 0x03 && s.data_ok);
    reply(&s, 7, 0x00, 0x20, 134);
    assert(s.page == 5);
    reply(&s, 8, 0x10, 0x01, 150);
    reply(&s, 8, 0x10, 0x02, 167);
    assert(s.valid && s.page == 8 && !s.data_ok);   /* live cell */

    /* only FF.. commands; nothing that writes, ever */
    at(&s, 8, 0x00, 0, 200);
    for (int b = 0; b < 256; b++) {
        gate_state t = s;
        assert(!ok(&t, 0x18, (uint8_t)b, 201, true));   /* normal remote buttons */
    }
    assert(!ok(&s, 0xFF, 0x32, 201, true));              /* STORE */
    assert(!ok(&s, 0xFF, 0x01, 201, true));

    /* address +/- only on a fresh, confirmed page 0, 8, A-F */
    for (int p = 0; p < 16; p++) {
        int want = p == 0 || p == 8 || p >= 0xA;
        at(&s, (uint8_t)p, 0x00, 0, 300);
        assert(ok(&s, 0xFF, 0x38, 301, false) == want);
        at(&s, (uint8_t)p, 0x00, 0, 300);
        assert(ok(&s, 0xFF, 0x36, 301, false) == want);
    }
    at(&s, 8, 0x00, 0, 400);
    assert(!ok(&s, 0xFF, 0x38, 1000, false));            /* stale */
    at(&s, 8, 0x00, 0, 1100);
    assert(ok(&s, 0xFF, 0x00, 1101, false) && s.valid);  /* FF00 keeps the position */
    assert(ok(&s, 0xFF, 0x65, 1102, false) && !s.valid); /* a move forgets it */
    assert(!ok(&s, 0xFF, 0x38, 1103, false));
    reply(&s, 8, 0x00, 0, 1110);
    assert(!ok(&s, 0xFF, 0x38, 1111, false));            /* one reply isn't enough */
    at(&s, 8, 0x00, 0, 1120);
    assert(ok(&s, 0xFF, 0x38, 1121, false));

    /* 0:10 page select: off unless allowed; + only from a stable 00, - only from a stable 01 */
    at(&s, 0x0, 0x10, 0x00, 2000);
    assert(!ok(&s, 0xFF, 0x34, 2001, false));
    assert(!ok(&s, 0xFF, 0x30, 2001, true));
    assert(ok(&s, 0xFF, 0x34, 2002, true) && !s.valid);
    assert(!ok(&s, 0xFF, 0x30, 2003, true));             /* must re-read first */
    at(&s, 0x0, 0x10, 0x01, 2010);
    assert(!ok(&s, 0xFF, 0x34, 2011, true));             /* never past 01 */
    assert(ok(&s, 0xFF, 0x30, 2012, true));
    at(&s, 0x0, 0x10, 0x02, 2020);
    assert(!ok(&s, 0xFF, 0x34, 2021, true) && !ok(&s, 0xFF, 0x30, 2021, true));
    reply(&s, 0x0, 0x10, 0x00, 2030);
    reply(&s, 0x0, 0x10, 0x01, 2031);                    /* unstable */
    assert(!ok(&s, 0xFF, 0x34, 2032, true) && !ok(&s, 0xFF, 0x30, 2032, true));
    at(&s, 0x0, 0x10, 0x00, 2040);
    assert(!ok(&s, 0xFF, 0x34, 2600, true));             /* stale */
    const uint8_t other[][2] = {{0x0, 0x11}, {0x0, 0x0F}, {0x0, 0x01}, {0x8, 0x10}, {0xD, 0x10}, {0x7, 0x10}};
    for (int i = 0; i < 6; i++) {
        at(&s, other[i][0], other[i][1], 0x00, 3000);
        assert(!ok(&s, 0xFF, 0x34, 3001, true));
    }

    /* the whole command space, per state */
    at(&s, 8, 0x00, 0, 4000);
    assert(count(&s, 4001, true) == 5);     /* FF00, FF67, FF65, FF38, FF36 */
    at(&s, 5, 0x00, 0, 4000);
    assert(count(&s, 4001, true) == 3);     /* no address +/- on command pages */
    at(&s, 0, 0x10, 0, 4000);
    assert(count(&s, 4001, false) == 5 && count(&s, 4001, true) == 6);
    /* another model's page map: address +/- follows the mask, nothing else changes */
    for (int p = 0; p < 16; p++) {
        uint8_t up[2] = {0xFF, 0x38};
        at(&s, (uint8_t)p, 0x00, 0, 5000);
        assert((gate_check(&s, up, 5001, 0x0005, false) == NULL) == (p == 0 || p == 2));
    }
    at(&s, 0, 0x00, 0, 5100);
    assert(gate_check(&s, (uint8_t[]){0xFF, 0x38}, 5101, 0x0000, false) != NULL);   /* empty mask */
    printf("gate ok: 5 commands on EEPROM pages, 3 on command pages, +1 at 0:10 only with ALLOW_PAGE_SELECT\n");
    return 0;
}
