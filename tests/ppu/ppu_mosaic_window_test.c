/* Regression: a mosaic block takes its pixel at the block start, also behind a window.
 *
 * The mosaic renderers drew a layer per window segment and fetched the pixel at the
 * segment's first x. When a window edge falls inside a mosaic block, the visible part
 * of that block showed the pixel at the edge instead of the one at the block start.
 * On hardware the window applies after the mosaic, so the block keeps its colour.
 * FF6 clips x 0-7 of the battlefield with a window; at mosaic sizes 13 and 15 (Warp)
 * the first block of a line then showed the pixel at x 8.
 *
 * Each case: mosaic size 4, window 1 hides the layer on x 0-1, the tile has a different
 * colour per column. x 2-3 must show the colour of column 0, x 4-7 that of column 4.
 *
 * No game ROM, generated data, or platform frontend is required. */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "snes/ppu.h"
#include "snes/snes.h"

Snes *g_snes;

/* ppu.c references these runtime globals, but this harness links ppu.c alone. */
int snes_frame_counter;
unsigned char g_snesrecomp_last_hdmaen;

uint16_t WsShadowTile(int layer, int screen_x, uint32_t wrapped_y,
                      uint16_t real_tile) {
    (void)layer;
    (void)screen_x;
    (void)wrapped_y;
    return real_tile;
}

bool WsShadowLayerActive(int layer) {
    (void)layer;
    return false;
}

uint32_t WsShadowWorldX(int layer) {
    (void)layer;
    return 0;
}

uint32_t WsShadowPresentWorldY(int layer, int screen_x) {
    (void)layer;
    (void)screen_x;
    return 0;
}

uint32_t WsShadowScrollY(int layer) {
    (void)layer;
    return 0;
}

void WsShadowOnVramWrite(uint16_t word_adr, uint16_t value) {
    (void)word_adr;
    (void)value;
}

enum { kPitch = kPpuXPixels * 4 };
static uint8_t pixels[kPitch * 8];

static int check(bool condition, const char *message) {
    if (!condition) fprintf(stderr, "FAIL: %s\n", message);
    return condition ? 0 : 1;
}

/* Colour index of tile column x in the 4bpp and Mode 7 cases (1-8) and in the 2bpp
 * case (1-3). CGRAM entry c holds red 3 * c, so every index has its own red. */
static int col4(int x) { return (x & 7) + 1; }
static int col2(int x) { return (x & 7) % 3 + 1; }

static void base_setup(Ppu *ppu, int bgmode) {
    ppu_reset(ppu);
    ppu->inidisp = 0x0f;
    ppu->bgmode = (uint8_t)bgmode;
    memset(ppu->vram, 0, sizeof ppu->vram);
    memset(ppu->cgram, 0, sizeof ppu->cgram);
    for (int c = 1; c <= 8; c++) ppu->cgram[c] = (uint16_t)(c * 3);
    ppu_write(ppu, 0x26, 0);     /* WH0 */
    ppu_write(ppu, 0x27, 1);     /* WH1: window 1 covers x 0-1 */
}

/* Red of pixel x on the first drawn line, against the red of colour index c. */
static bool red_is(const Ppu *ppu, int x, int c) {
    return pixels[(size_t)x * 4 + 2] == ppu->brightnessMult[c * 3];
}

static int check_line(const Ppu *ppu, int (*col)(int), const char *what) {
    char msg[160];
    bool hidden = pixels[2] == 0 && pixels[4 + 2] == 0;
    bool first = red_is(ppu, 2, col(0)) && red_is(ppu, 3, col(0));
    bool second = true;
    for (int x = 4; x < 8; x++) second = second && red_is(ppu, x, col(4));
    int failures = 0;
    snprintf(msg, sizeof msg, "%s: x 0-1 hidden by the window", what);
    failures += check(hidden, msg);
    snprintf(msg, sizeof msg, "%s: x 2-3 take the pixel at the block start x 0", what);
    failures += check(first, msg);
    snprintf(msg, sizeof msg, "%s: the next block x 4-7 takes the pixel at x 4", what);
    failures += check(second, msg);
    return failures;
}

static void draw_line(Ppu *ppu) {
    memset(pixels, 0, sizeof pixels);
    PpuBeginDrawing(ppu, pixels, kPitch, kPpuRenderFlags_NewRenderer);
    ppu_runLine(ppu, 1);
}

int main(void) {
    Ppu *ppu = ppu_init();
    int failures = 0;
    if (!ppu) return 2;

    /* 4bpp: BG1 in mode 1, tilemap at 0 (all entries tile 1), tiles at $1000. */
    base_setup(ppu, 1);
    ppu->bgXsc[0] = 0x00;
    ppu->bgTileAdr = 0x0001;
    for (int i = 0; i < 32 * 32; i++) ppu->vram[i] = 1;
    for (int row = 0; row < 8; row++) {
        uint16_t p[4] = {0, 0, 0, 0};
        for (int x = 0; x < 8; x++)
            for (int k = 0; k < 4; k++)
                if (col4(x) >> k & 1) p[k] |= (uint16_t)(0x80 >> x);
        ppu->vram[0x1000 + 16 + row] = (uint16_t)(p[0] | p[1] << 8);
        ppu->vram[0x1000 + 16 + 8 + row] = (uint16_t)(p[2] | p[3] << 8);
    }
    ppu_write(ppu, 0x06, 0x31);  /* mosaic size 4 on BG1 */
    ppu_write(ppu, 0x2c, 0x01);  /* TM: BG1 */
    ppu_write(ppu, 0x23, 0x02);  /* W12SEL: window 1 on BG1 */
    ppu_write(ppu, 0x2e, 0x01);  /* TMW: BG1 */
    draw_line(ppu);
    failures += check_line(ppu, col4, "4bpp BG1");

    /* 2bpp: BG3 in mode 1, the same tilemap, tiles at $1000 (8 words a tile). */
    base_setup(ppu, 1);
    ppu->bgXsc[2] = 0x00;
    ppu->bgTileAdr = 0x0100;
    for (int i = 0; i < 32 * 32; i++) ppu->vram[i] = 1;
    for (int row = 0; row < 8; row++) {
        uint16_t p[2] = {0, 0};
        for (int x = 0; x < 8; x++)
            for (int k = 0; k < 2; k++)
                if (col2(x) >> k & 1) p[k] |= (uint16_t)(0x80 >> x);
        ppu->vram[0x1000 + 8 + row] = (uint16_t)(p[0] | p[1] << 8);
    }
    ppu_write(ppu, 0x06, 0x34);  /* mosaic size 4 on BG3 */
    ppu_write(ppu, 0x2c, 0x04);  /* TM: BG3 */
    ppu_write(ppu, 0x24, 0x02);  /* W34SEL: window 1 on BG3 */
    ppu_write(ppu, 0x2e, 0x04);  /* TMW: BG3 */
    draw_line(ppu);
    failures += check_line(ppu, col2, "2bpp BG3");

    /* Mode 7: identity matrix, every map entry tile 0, tile 0 column x has colour
     * col4(x); the pixel bytes are the high bytes of VRAM words 0-63. */
    base_setup(ppu, 7);
    ppu->m7matrix[0] = 0x100;
    ppu->m7matrix[3] = 0x100;
    for (int i = 0; i < 64; i++) ppu->vram[i] = (uint16_t)(col4(i & 7) << 8);
    ppu_write(ppu, 0x06, 0x31);  /* mosaic size 4 on BG1 */
    ppu_write(ppu, 0x2c, 0x01);  /* TM: BG1 */
    ppu_write(ppu, 0x23, 0x02);  /* W12SEL: window 1 on BG1 */
    ppu_write(ppu, 0x2e, 0x01);  /* TMW: BG1 */
    draw_line(ppu);
    failures += check_line(ppu, col4, "Mode 7");

    ppu_free(ppu);
    if (failures) {
        fprintf(stderr, "%d check(s) failed\n", failures);
        return 1;
    }
    printf("ppu_mosaic_window_test: ok\n");
    return 0;
}
