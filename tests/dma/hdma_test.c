#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "snes/dma.h"
#include "snes/ppu.h"
#include "snes/snes.h"

Ppu *g_ppu;
bool g_fail;

static uint8_t bus[0x1000000];
static uint8_t bbus[0x100];
static unsigned bbus_writes;

static int check(bool condition, const char *message) {
    if (!condition) fprintf(stderr, "FAIL: %s\n", message);
    return condition ? 0 : 1;
}

/* The PPU write journal (ppu.c) is not linked into this harness; dma.c only
 * tags who is writing. */
uint8_t g_ppu_wlog_src;

uint8_t snes_read(Snes *snes, uint32_t adr) {
    (void)snes;
    return bus[adr & 0xffffffu];
}

void snes_write(Snes *snes, uint32_t adr, uint8_t val) {
    (void)snes;
    bus[adr & 0xffffffu] = val;
}

uint8_t snes_readBBus(Snes *snes, uint8_t adr) {
    (void)snes;
    return bbus[adr];
}

void snes_writeBBus(Snes *snes, uint8_t adr, uint8_t val) {
    (void)snes;
    bbus[adr] = val;
    bbus_writes++;
}

static void clear_bus(void) {
    memset(bus, 0, sizeof bus);
    memset(bbus, 0, sizeof bbus);
    bbus_writes = 0;
}

static int test_direct_hdma(void) {
    Snes snes = {0};
    Dma *dma = dma_init(&snes);
    int failures = 0;
    if (!dma) return 1;
    snes.dma = dma;
    dma_reset(dma);
    clear_bus();

    bus[0x808000] = 0x82; /* two lines, transfer on each line */
    bus[0x808001] = 0x11;
    bus[0x808002] = 0x22;
    bus[0x808003] = 0x00;

    dma_write(dma, 0x4300, 0x00);
    dma_write(dma, 0x4301, 0x26);
    dma_write(dma, 0x4302, 0x00);
    dma_write(dma, 0x4303, 0x80);
    dma_write(dma, 0x4304, 0x80);
    dma_startDma(dma, 0x01, true);
    dma_initHdma(dma);

    failures += check(dma->channel[0].hdmaActive, "frame init must not clear hdmaActive");
    failures += check(!dma->channel[0].terminated, "enabled channel should start active");

    dma_doHdma(dma);
    failures += check(bbus[0x26] == 0x11, "direct line 1 wrote first table byte");
    failures += check(dma->channel[0].tableAdr == 0x8002, "direct line 1 advanced table");
    failures += check(dma->channel[0].repCount == 0x81, "direct line 1 decremented repeat count");
    failures += check(dma->channel[0].doTransfer, "direct line 1 reports transfer");

    dma_doHdma(dma);
    failures += check(bbus[0x26] == 0x22, "direct line 2 wrote second table byte");
    failures += check(dma->channel[0].tableAdr == 0x8004, "direct line 2 consumed terminator");
    failures += check(dma->channel[0].repCount == 0x00, "direct line 2 loaded zero line count");
    failures += check(dma->channel[0].terminated, "direct line 2 terminates channel");
    failures += check(!dma->channel[0].doTransfer, "direct terminator reports no transfer");

    dma_doHdma(dma);
    failures += check(dma->channel[0].terminated, "zero line count terminates channel");
    failures += check(!dma->channel[0].doTransfer, "terminator reports no transfer");
    failures += check(bbus_writes == 2, "terminator does not write B-bus");

    dma_free(dma);
    return failures;
}

static int test_indirect_hdma(void) {
    Snes snes = {0};
    Dma *dma = dma_init(&snes);
    int failures = 0;
    if (!dma) return 1;
    snes.dma = dma;
    dma_reset(dma);
    clear_bus();

    bus[0x818100] = 0x81; /* one line, mode 1 transfers two bytes */
    bus[0x818101] = 0x34;
    bus[0x818102] = 0x12;
    bus[0x7e1234] = 0xaa;
    bus[0x7e1235] = 0xbb;

    dma_write(dma, 0x4310, 0x41);
    dma_write(dma, 0x4311, 0x0d);
    dma_write(dma, 0x4312, 0x00);
    dma_write(dma, 0x4313, 0x81);
    dma_write(dma, 0x4314, 0x81);
    dma_write(dma, 0x4317, 0x7e);
    dma_startDma(dma, 0x02, true);
    dma_initHdma(dma);
    dma_doHdma(dma);

    failures += check(bbus[0x0d] == 0xaa, "indirect mode wrote first byte");
    failures += check(bbus[0x0e] == 0xbb, "indirect mode wrote offset byte");
    failures += check(dma->channel[1].terminated, "indirect line consumed terminator");
    failures += check(!dma->channel[1].doTransfer, "indirect terminator reports no transfer");
    failures += check(dma->channel[1].size == 0x1236, "indirect pointer advanced by transfer length");
    failures += check(dma->channel[1].tableAdr == 0x8104, "indirect table consumed terminator");

    dma_free(dma);
    return failures;
}

static int test_repeat_skip_hdma(void) {
    Snes snes = {0};
    Dma *dma = dma_init(&snes);
    int failures = 0;
    if (!dma) return 1;
    snes.dma = dma;
    dma_reset(dma);
    clear_bus();

    bus[0x828200] = 0x02; /* two lines, transfer only on first line */
    bus[0x828201] = 0x77;
    bus[0x828202] = 0x00;
    bus[0x828203] = 0x00;

    dma_write(dma, 0x4320, 0x00);
    dma_write(dma, 0x4321, 0x2c);
    dma_write(dma, 0x4322, 0x00);
    dma_write(dma, 0x4323, 0x82);
    dma_write(dma, 0x4324, 0x82);
    dma_startDma(dma, 0x04, true);
    dma_initHdma(dma);

    dma_doHdma(dma);
    failures += check(bbus[0x2c] == 0x77, "non-repeat descriptor transfers first line");
    failures += check(!dma->channel[2].doTransfer, "non-repeat first line arms skip");
    failures += check(dma->channel[2].repCount == 0x01, "non-repeat first line decremented count");

    dma_doHdma(dma);
    failures += check(bbus[0x2c] == 0x77, "non-repeat descriptor skips second line");
    failures += check(dma->channel[2].terminated, "non-repeat skipped line consumed terminator");
    failures += check(!dma->channel[2].doTransfer, "non-repeat terminator reports no transfer");
    failures += check(dma->channel[2].tableAdr == 0x8203, "skipped line consumed terminator only");
    failures += check(dma->channel[2].repCount == 0x00, "non-repeat second line loaded zero line count");

    dma_doHdma(dma);
    failures += check(dma->channel[2].terminated, "non-repeat terminator reached after skipped line");
    failures += check(bbus_writes == 1, "non-repeat descriptor wrote once");

    dma_free(dma);
    return failures;
}

static int test_mid_frame_enable_disable(void) {
    Snes snes = {0};
    Dma *dma = dma_init(&snes);
    int failures = 0;
    if (!dma) return 1;
    snes.dma = dma;
    dma_reset(dma);
    clear_bus();

    bus[0x838300] = 0x81;
    bus[0x838301] = 0x55;
    bus[0x838302] = 0x00;

    dma_write(dma, 0x4330, 0x00);
    dma_write(dma, 0x4331, 0x2d);
    dma_write(dma, 0x4332, 0x00);
    dma_write(dma, 0x4333, 0x83);
    dma_write(dma, 0x4334, 0x83);

    dma_startDma(dma, 0x00, true);
    dma_initHdma(dma);
    dma_startDma(dma, 0x08, true);
    dma_doHdma(dma);
    failures += check(bbus_writes == 0, "mid-frame enable spends first slot on init");
    failures += check(!dma->channel[3].terminated, "mid-frame enabled channel initializes live");
    failures += check(dma->channel[3].doTransfer, "mid-frame enabled channel arms transfer");
    failures += check(dma->channel[3].tableAdr == 0x8301, "mid-frame init loaded table header");

    dma_initHdma(dma);
    dma_doHdma(dma);
    failures += check(bbus[0x2d] == 0x55, "next frame init arms newly enabled channel");
    failures += check(bbus_writes == 1, "newly enabled channel writes after frame init");

    dma_startDma(dma, 0x00, true);
    dma_doHdma(dma);
    failures += check(bbus_writes == 1, "mid-frame disable suppresses further HDMA");
    failures += check(!dma->channel[3].hdmaActive, "mid-frame disable clears enable bit");

    dma_free(dma);
    return failures;
}

/* HDMA's CPU time as snes9x 1.63 charges it (dma.cpp S9xStartHDMA, S9xDoHDMA,
 * HDMAReadLineCount): 18 per step with a live channel, per live channel 8 per
 * byte moved and 8 for the line counter, or the descriptor load when the
 * entry runs out (8, plus 16 for an indirect address; an indirect terminator
 * 16 with a later channel live, else 8). A step with nothing live costs 0. */
static int test_hdma_cost(void) {
    Snes snes = {0};
    Dma *dma = dma_init(&snes);
    int failures = 0;
    uint32_t c;
    if (!dma) return 1;
    snes.dma = dma;
    dma_reset(dma);
    clear_bus();

    /* Direct, mode 0: two lines with a transfer on each, then the terminator. */
    bus[0x808000] = 0x82;
    bus[0x808001] = 0x11;
    bus[0x808002] = 0x22;
    bus[0x808003] = 0x00;
    dma_write(dma, 0x4300, 0x00);
    dma_write(dma, 0x4301, 0x26);
    dma_write(dma, 0x4302, 0x00);
    dma_write(dma, 0x4303, 0x80);
    dma_write(dma, 0x4304, 0x80);
    dma_startDma(dma, 0x01, true);
    c = dma_initHdma(dma);
    failures += check(c == 18u + 8u, "direct init: sync plus the line count");
    c = dma_doHdma(dma);
    failures += check(c == 18u + 8u + 8u, "direct line 1: sync, one byte, counter step");
    c = dma_doHdma(dma);
    failures += check(c == 18u + 8u + 8u, "direct line 2: sync, one byte, terminator load");
    c = dma_doHdma(dma);
    failures += check(c == 0u, "a terminated channel is not live and costs nothing");

    /* Nothing enabled: neither the init nor a step costs anything. */
    dma_startDma(dma, 0x00, true);
    failures += check(dma_initHdma(dma) == 0u, "init with no channel enabled is free");
    failures += check(dma_doHdma(dma) == 0u, "step with no channel enabled is free");

    /* Indirect, mode 3 (four bytes) on channel 1, one line, with channel 2
     * (direct, one long entry) still live when channel 1 terminates. */
    dma_reset(dma);
    clear_bus();
    bus[0x818100] = 0x81;
    bus[0x818101] = 0x00;
    bus[0x818102] = 0x90;
    bus[0x818103] = 0x00;
    bus[0x828200] = 0x7f;
    bus[0x828201] = 0x33;
    dma_write(dma, 0x4310, 0x43);
    dma_write(dma, 0x4311, 0x0d);
    dma_write(dma, 0x4312, 0x00);
    dma_write(dma, 0x4313, 0x81);
    dma_write(dma, 0x4314, 0x81);
    dma_write(dma, 0x4317, 0x7e);
    dma_write(dma, 0x4320, 0x00);
    dma_write(dma, 0x4321, 0x2c);
    dma_write(dma, 0x4322, 0x00);
    dma_write(dma, 0x4323, 0x82);
    dma_write(dma, 0x4324, 0x82);
    dma_startDma(dma, 0x06, true);
    c = dma_initHdma(dma);
    failures += check(c == 18u + (8u + 16u) + 8u, "init: indirect load 24, direct load 8");
    c = dma_doHdma(dma);
    failures += check(c == 18u + (32u + 8u + 16u) + (8u + 8u),
                      "line 1: indirect 4 bytes and a terminator with a later channel live, direct 1 byte and a counter step");
    c = dma_doHdma(dma);
    failures += check(c == 18u + 8u, "line 2: only the direct channel is live, no transfer");

    /* The same indirect channel alone: its terminator costs 8 + 8. */
    dma_reset(dma);
    dma_write(dma, 0x4310, 0x43);
    dma_write(dma, 0x4311, 0x0d);
    dma_write(dma, 0x4312, 0x00);
    dma_write(dma, 0x4313, 0x81);
    dma_write(dma, 0x4314, 0x81);
    dma_write(dma, 0x4317, 0x7e);
    dma_startDma(dma, 0x02, true);
    (void)dma_initHdma(dma);
    c = dma_doHdma(dma);
    failures += check(c == 18u + 32u + 8u + 8u, "indirect terminator with no later live channel");

    /* A channel switched on mid-frame spends its first slot on the load. */
    dma_reset(dma);
    dma_write(dma, 0x4310, 0x43);
    dma_write(dma, 0x4311, 0x0d);
    dma_write(dma, 0x4312, 0x00);
    dma_write(dma, 0x4313, 0x81);
    dma_write(dma, 0x4314, 0x81);
    dma_write(dma, 0x4317, 0x7e);
    dma_startDma(dma, 0x00, true);
    (void)dma_initHdma(dma);
    dma_startDma(dma, 0x02, true);
    c = dma_doHdma(dma);
    failures += check(c == 18u + 8u + 16u, "mid-frame enable: sync plus the indirect load");

    dma_free(dma);
    return failures;
}

/* dma_doHdmaNoTransfer advances the same state and returns the same cost as
 * dma_doHdma, and writes nothing to the B bus. */
static int test_hdma_no_transfer(void) {
    Snes snes = {0};
    Dma *real = dma_init(&snes);
    Dma *dry = dma_init(&snes);
    int failures = 0;
    if (!real || !dry) return 1;
    dma_reset(real);
    dma_reset(dry);
    clear_bus();

    /* Channel 0 direct mode 1 with a repeat entry and a skip entry, channel 1
     * indirect mode 4 with two entries. */
    bus[0x808000] = 0x83; bus[0x808001] = 0x01; bus[0x808002] = 0x02;
    bus[0x808003] = 0x03; bus[0x808004] = 0x04; bus[0x808005] = 0x05;
    bus[0x808006] = 0x06; bus[0x808007] = 0x02; bus[0x808008] = 0x07;
    bus[0x808009] = 0x08; bus[0x80800a] = 0x00;
    bus[0x818100] = 0x82; bus[0x818101] = 0x00; bus[0x818102] = 0x90;
    bus[0x818103] = 0x01; bus[0x818104] = 0x10; bus[0x818105] = 0x90;
    bus[0x818106] = 0x00;
    for (int k = 0; k < 32; k++) {
        bus[0x7e9000 + k] = (uint8_t)(0x40 + k);
        bus[0x7e9010 + k] = (uint8_t)(0x80 + k);
    }
    for (int n = 0; n < 2; n++) {
        Dma *d = n ? dry : real;
        dma_write(d, 0x4300, 0x01);
        dma_write(d, 0x4301, 0x0d);
        dma_write(d, 0x4302, 0x00);
        dma_write(d, 0x4303, 0x80);
        dma_write(d, 0x4304, 0x80);
        dma_write(d, 0x4310, 0x44);
        dma_write(d, 0x4311, 0x0f);
        dma_write(d, 0x4312, 0x00);
        dma_write(d, 0x4313, 0x81);
        dma_write(d, 0x4314, 0x81);
        dma_write(d, 0x4317, 0x7e);
        dma_startDma(d, 0x03, true);
    }
    failures += check(dma_initHdma(real) == dma_initHdma(dry), "init cost is the same");
    for (int line = 0; line < 8; line++) {
        unsigned before = bbus_writes;
        uint32_t dry_cost = dma_doHdmaNoTransfer(dry);
        bool dry_wrote = bbus_writes != before;
        uint32_t real_cost = dma_doHdma(real);
        failures += check(!dry_wrote, "the untransferred step writes nothing to the B bus");
        failures += check(dry_cost == real_cost, "the untransferred step costs what the real one costs");
        for (int ch = 0; ch < 2; ch++) {
            const DmaChannel *a = &real->channel[ch], *b = &dry->channel[ch];
            failures += check(a->tableAdr == b->tableAdr && a->size == b->size &&
                                  a->repCount == b->repCount &&
                                  a->doTransfer == b->doTransfer &&
                                  a->terminated == b->terminated,
                              "the untransferred step leaves the real step's channel state");
        }
    }
    failures += check(bbus_writes > 0, "the real steps did transfer");

    dma_free(real);
    dma_free(dry);
    return failures;
}

int main(void) {
    int failures = 0;
    failures += test_direct_hdma();
    failures += test_indirect_hdma();
    failures += test_repeat_skip_hdma();
    failures += test_mid_frame_enable_disable();
    failures += test_hdma_cost();
    failures += test_hdma_no_transfer();
    if (failures) return 1;
    puts("hdma_test: ok");
    return 0;
}
