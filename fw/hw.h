/*
 * hw.h - memory map of the SLAM Lab SoC (I/O region; the SLAM engine is in slam.h)
 * SPDX-License-Identifier: MIT
 *
 *   0x0000_0000  RAM, 48 KB (code, data, stack)
 *   0x1000_0000  display list, 2 banks x 256 commands x 16 bytes (write only)
 *   0x2000_0000  gdata, 2 banks x 3 KB (at +0, +4 KB): text bytes and span words (write only)
 *   0x3000_0000  I/O
 *       +0x00  FRAME   (r)  frame counter, increments when the renderer starts a frame
 *       +0x04  KEYS    (r)  [2:0] Key1..Key3 (1 = pressed), [12:8] DIP SW0..SW4 (1 = on)
 *       +0x08  BANK    (w)  bank the renderer uses from the next frame on
 *       +0x0C  BG      (w)  background colour (RGB565)
 *       +0x10  LSTAT   (r)  [15:0] most clocks one line needed, [31:16] overrun lines
 *       +0x14  CYCLES  (r)  free-running clock counter (45 MHz)
 *       +0x18  ENC     (r)  rotary encoder: [15:0] quarter steps, [16] pressed, [18:17] A, B
 *       +0x1C  LED     (w)  [3:0] LED2..LED5 (1 = on)
 *       +0x20  UART    (w)  byte to the transmit FIFO (waits while full); (r) [4:0] FIFO level
 *       +0x24  UART_RX (r)  [8] a byte is there (cleared by the read), [7:0] the byte
 *       +0x28  MAPCTL  (w)  [2:0] map layer, [3] frontier overlay, [4] truth overlay (MAP*: used from the next BANK write on)
 *       +0x2C  MAP0    (w)  map window: [8:0] x0, [17:9] y0, [20:18] pixels per cell, [21] on
 *       +0x30  MAP1    (w)  [6:0] first cell column, [13:7] top grid row, [21:14] width, [28:22] height
 *       +0x34  SLBUSY  (r)  [0] the SLAM engine is busy
 *       +0x80  PALETTE (w)  32 colours (RGB565); the MAP layer uses 0..15
 */
#pragma once
#include <stdint.h>

#ifdef HOST
extern uint32_t host_dl[2][1024];
extern uint32_t host_gd[2][1024];
extern uint16_t host_pal[32];
extern volatile uint32_t host_io[16];
#define DL_BASE(b) (host_dl[b])
#define GD_BASE(b) (host_gd[b])
#define IO(n) (host_io[(n) >> 2])
#define PAL(i, c) (host_pal[i] = (uint16_t)(c))
void host_uart(int c);
#define UART_PUT(c) host_uart(c)
#else
#define DL_BASE(b) ((volatile uint32_t *)(0x10000000u + (b) * 4096u))
#define GD_BASE(b) ((volatile uint32_t *)(0x20000000u + (b) * 4096u))
#define IO(n) (*(volatile uint32_t *)(0x30000000u + (n)))
#define PAL(i, c) (*(volatile uint32_t *)(0x30000080u + 4 * (i)) = (uint32_t)(c))
#define UART_PUT(c) (IO(IO_UART) = (uint32_t)(c))
#endif

#define IO_FRAME  0x00
#define IO_KEYS   0x04
#define IO_BANK   0x08
#define IO_BG     0x0C
#define IO_LSTAT  0x10
#define IO_CYCLES 0x14
#define IO_ENC    0x18
#define IO_LED    0x1C
#define IO_UART   0x20
#define IO_UARTRX 0x24
#define IO_MAPCTL 0x28
#define IO_MAP0   0x2C
#define IO_MAP1   0x30
#define IO_SLBUSY 0x34
