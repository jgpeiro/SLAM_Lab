/*
 * main.c - firmware main loop: build a frame into the back bank, hand it to the renderer, and run SLAM steps
 * (bg_work) until the renderer starts the next frame. SW3 during a Bench sweep: only every 16th frame is
 * built, the rest of the time goes to the runs.   SPDX-License-Identifier: MIT
 */
#include "hw.h"
#include "ui.h"

void ui_init(void);
void ui_frame(int bank, int btn, int df);

int main(void)
{
    ui_init();
    int bank = 1, skip = 0;                      /* the renderer starts on bank 0 (empty) */
    uint32_t last = IO(IO_FRAME);
    int df = 1;
    for (;;) {
        uint32_t k = IO(IO_KEYS);
        keys_sw = (k >> 8) & 31;
        if (!(bench_on && (keys_sw & 8) && (++skip & 15))) {
            ui_frame(bank, (int)(k & 7), df);
            IO(IO_BANK) = (uint32_t)bank;            /* used from the next frame on */
            bank ^= 1;
        }
        uint32_t f0 = IO(IO_FRAME);
        while (IO(IO_FRAME) == f0) bg_work();
        uint32_t now = IO(IO_FRAME);
        df = (int)(now - last);
        if (df > 4) df = 4;
        last = now;
    }
}

/* the compiler may emit calls to these */
void *memset(void *d, int c, unsigned n) { unsigned char *p = d; while (n--) *p++ = (unsigned char)c; return d; }
void *memcpy(void *d, const void *s, unsigned n) { unsigned char *p = d; const unsigned char *q = s; while (n--) *p++ = *q++; return d; }
