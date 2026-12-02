/*
 * log.c - one CSV line per finished run on the UART (115 200 baud): configuration, metrics, clocks and the
 * CRC of the run.   SPDX-License-Identifier: MIT
 */
#include "run.h"
#include "gfx.h"
#ifndef HOST
#include "hw.h"
#else
void host_uart(int c);
#define UART_PUT(c) host_uart(c)
#endif

static void puts_(const char *s) { while (*s) UART_PUT(*s++); }

static void put_int(int v) { char b[12]; fmt_int(b, v); puts_(b); }

static void put_hex(uint32_t v)
{
    for (int i = 28; i >= 0; i -= 4) UART_PUT("0123456789abcdef"[(v >> i) & 15]);
}

void log_header(void)
{
    puts_("world,slam,policy,seed,noise,steps,reason,ate_mm,eth_mrad,nees_pm,cov250,cov500,cov1000,step90,coverage,"
          "accuracy,entropy,path_cm,collisions,closures,false_closures,dopt_e6,eng_clk_step,cpu_clk_step,crc\r\n");
}

/* ATE in mm, e_theta in mrad, shares per mille */
int run_ate_mm(void) { return R.step ? iround(fsqrt(R.se_xy / (float)R.step) * 1000.0f) : 0; }
int run_eth_mrad(void) { return R.step ? iround(fsqrt(R.se_t / (float)R.step) * 1000.0f) : 0; }

void log_run(void)
{
    int v[24] = {R.c.world, R.c.back, R.c.pol, (int)R.c.seed, R.c.noise, R.step, R.reason, run_ate_mm(), run_eth_mrad(),
                 R.nees_n ? R.nees_in * 1000 / R.nees_n : 0, R.cov_at[0], R.cov_at[1], R.cov_at[2], R.step90, R.coverage,
                 R.accuracy, (int)(R.hsum >> 7), iround(R.path * 100.0f), R.collisions, R.closures, R.false_closures,
                 iround(R.dopt * 1e6f), R.step ? (int)(R.eng_clk / (uint32_t)R.step) : 0, R.step ? (int)(R.cpu_clk / (uint32_t)R.step) : 0};
    for (int i = 0; i < 24; i++) { put_int(v[i]); UART_PUT(','); }
    put_hex(run_crc());
    puts_("\r\n");
}
