/*
 * main_host.c - runs the whole firmware on the PC with the C models of the renderer and the SLAM engine
 * usage: slam_host <frames> <out.raw|-> [script] [every]
 *   script lines: <frame> <keys> <frames>   Key1 = 1, Key2 = 2, Key3 = 4, encoder push = 8 (held for <frames>),
 *                 turn = 16 (clockwise) or 32 (counter-clockwise), one detent per frame; DIP = 64..1024 (SW0..SW4)
 *   writes every n-th frame as 480 x 272 RGB565; prints the worst line cost of the renderer.
 *   env: PAGE=n start page, NOPOP no help popup, RUN=1 start running, STEPS=n steps per frame (default 3)
 */
#include <stdio.h>
#include <stdlib.h>
#include <xmmintrin.h>
#include "../fw/hw.h"
#include "../fw/ui.h"
#include "raster.h"
#include "slam_model.h"

uint32_t host_dl[2][1024], host_gd[2][1024];
uint16_t host_pal[32];
volatile uint32_t host_io[16];
void host_uart(int c) { fputc(c, stderr); }
uint32_t host_cycles(void) { return 0; }
void ui_init(void);
void ui_frame(int bank, int btn, int df);

typedef struct { int f, b, n; } press_t;

int main(int argc, char **argv)
{
    _mm_setcsr(_mm_getcsr() | 0x8040);
    int frames = atoi(argv[1]);
    FILE *fo = argv[2][0] == '-' ? NULL : fopen(argv[2], "wb");
    press_t ps[1024];
    int np = 0;
    if (argc > 3 && argv[3][0] != '-') {
        FILE *fs = fopen(argv[3], "r");
        while (np < 1024 && fscanf(fs, "%d %d %d", &ps[np].f, &ps[np].b, &ps[np].n) == 3) np++;
        fclose(fs);
    }
    int every = argc > 4 ? atoi(argv[4]) : 1;
    int spf = getenv("STEPS") ? atoi(getenv("STEPS")) : 3;
    static uint16_t fb[272 * 480];
    int worst = 0, worst_f = 0, maxcmd = 0;
    slam_model_reset();
    ui_init();
    if (getenv("CFG")) {                          /* CFG=world,slam,policy,seed */
        int w = 0, b = 2, p = 1, sd = 1;
        sscanf(getenv("CFG"), "%d,%d,%d,%d", &w, &b, &p, &sd);
        UC.world = (uint8_t)w; UC.back = (uint8_t)b; UC.pol = (uint8_t)p; UC.seed = (uint32_t)sd;
        run_restart();
    }
    if (getenv("NOPOP")) popup = 0;
    if (getenv("PAGE")) page = atoi(getenv("PAGE"));
    if (getenv("RUN")) run_on = 1;
    int bank = 0;
    for (int f = 0; f < frames; f++) {
        int btn = 0;
        for (int i = 0; i < np; i++)
            if (f >= ps[i].f && f < ps[i].f + ps[i].n) btn |= ps[i].b;
        static uint16_t q;
        if (btn & 16) q += 4;
        if (btn & 32) q -= 4;
        host_io[IO_ENC >> 2] = q | ((btn & 8) ? 1u << 16 : 0) | 3u << 17;
        host_io[IO_KEYS >> 2] = (uint32_t)(btn & 7) | (uint32_t)((btn >> 6) & 31) << 8;
        keys_sw = (btn >> 6) & 31;
        ui_frame(bank, btn & 7, 1);
        int n = 0;
        while (n < 256 && (host_dl[bank][4 * n] >> 28)) n++;
        if (n > maxcmd) maxcmd = n;
        int c = raster_frame(host_dl[bank], host_gd[bank], host_grid, host_io[IO_MAP0 >> 2], host_io[IO_MAP1 >> 2],
                             host_io[IO_MAPCTL >> 2], host_pal, (uint16_t)host_io[IO_BG >> 2], fb);
        if (c > worst) { worst = c; worst_f = f; }
        if (fo && f % every == 0) fwrite(fb, 2, 272 * 480, fo);
        for (int i = 0; i < 1024; i++) host_gd[bank][i] = 0;
        bank ^= 1;
        host_io[IO_FRAME >> 2]++;
        for (int i = 0; i < spf * 12 && bg_work(); i++) { }
    }
    if (fo) fclose(fo);
    fprintf(stderr, "%d frames, max %d commands, worst line cost %d clocks (frame %d) of 2600\n", frames, maxcmd, worst, worst_f);
    return 0;
}
