/*
 * pg_bench.c - page "Bench": the comparison. Sweeps SLAM back-end x world or policy x world over several
 * seeds, runs every run to its stop rule at full speed and shows the mean of a metric as grouped bars;
 * with UART on, every run sends its CSV line (log.c).   SPDX-License-Identifier: MIT
 */
#include "ui.h"
#include "hw.h"

void log_run(void);
void log_header(void);
int bench_on;
static int sweep, seeds = 4, stepi = 2, metric, uart_on = 1;
static int row, wld, seed, started, done_runs;
static const uint16_t STEPS_OPT[3] = {500, 1000, 1500};
static const char *const MET_N[5] = {"ATE (mm)", "coverage (%)", "path (m)", "steps", "accuracy (%)"};
static int16_t acc[4][4][5];                   /* sums over at most 8 seeds */
static uint8_t cnt[4][4];
static const uint16_t ROW_COL[4] = {C_PINK, C_YELLOW, C_CYAN, C_PURPLE};

static int nrows(void) { return sweep ? NPOL : 4; }

static void start_run(void)
{
    rcfg_t c = UC;
    c.world = (uint8_t)wld;
    c.seed = (uint32_t)(seed + 1);
    c.steps = STEPS_OPT[stepi];
    if (sweep) c.pol = (uint8_t)row; else c.back = (uint8_t)row;
    run_start(&c);
    started = 1;
}

static void bench_clear(void)
{
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) { cnt[i][j] = 0; for (int k = 0; k < 5; k++) acc[i][j][k] = 0; }
    row = wld = seed = started = done_runs = 0;
}

int bench_task(void)
{
    if (!started) start_run();
    if (run_step()) return 1;
    int16_t *a = acc[row][wld];
    a[0] += run_ate_mm(); a[1] += R.coverage; a[2] += iround(R.path * 10.0f); a[3] += R.step; a[4] += R.accuracy;
    cnt[row][wld]++;
    done_runs++;
    if (uart_on || (keys_sw & 4)) log_run();
    started = 0;
    if (++seed >= seeds) {
        seed = 0;
        if (++row >= nrows()) {
            row = 0;
            if (++wld >= NWORLD) { bench_on = 0; wld = NWORLD - 1; run_restart(); show_toast("Bench finished"); }
        }
    }
    return 1;
}

void pg_bench(void)
{
    char b[40], *p;
    int nr = nrows();
    card(4, 26, 258, 242);
    p = str_cat(b, MET_N[metric]); p = str_cat(p, sweep ? " by policy" : " by SLAM"); str_cat(p, ", mean of the seeds");
    title(10, 28, b);
    /* scale */
    int32_t mx = 1;
    for (int r = 0; r < nr; r++) for (int w = 0; w < 4; w++) if (cnt[r][w]) { int32_t v = acc[r][w][metric] / cnt[r][w]; if (v > mx) mx = v; }
    int gx0 = 12, gy0 = 50, gh = 150, gw = 60;
    for (int i = 0; i <= 4; i++) g_rect(gx0, gy0 + i * gh / 4, 244, 1, 0, C_GRID, i == 4 ? 16 : 8);
    for (int w = 0; w < 4; w++) {
        for (int r = 0; r < nr; r++) {
            int x = gx0 + w * gw + 4 + r * 13;
            if (!cnt[r][w]) continue;
            int32_t v = acc[r][w][metric] / cnt[r][w];
            int h = (int)(v * gh / mx);
            int live = bench_on && r == row && w == wld;
            g_rect(x, gy0 + gh - h, 11, h > 1 ? h : 1, 2, ROW_COL[r], live ? 16 : 13);
        }
        g_text(gx0 + w * gw + 28, gy0 + gh + 4, 0, C_TEXT, 16, WNAME[w], ALIGN_C);
    }
    p = str_cat(b, "max "); fmt_int(p, metric == 1 || metric == 4 ? (int)mx / 10 : metric == 2 ? (int)mx / 10 : (int)mx);
    g_text(256, 50, 0, C_FAINT, 16, b, ALIGN_R);
    for (int r = 0; r < nr; r++) {
        g_rect(12 + r * 62, 224, 10, 10, 2, ROW_COL[r], 16);
        static const char *const SHORT[4] = {"EKF", "Fast", "Grid", "Graph"}, *const PSHORT[3] = {"P1", "P2", "P3"};
        g_text(26 + r * 62, 221, 0, C_DIM, 16, sweep ? PSHORT[r] : SHORT[r], ALIGN_L);
    }
    int total = nr * NWORLD * seeds;
    p = str_cat(b, bench_on ? "running " : "stopped ");
    p = fmt_int(p, done_runs); p = str_cat(p, " / "); p = fmt_int(p, total);
    if (bench_on) { p = str_cat(p, ", step "); fmt_int(p, R.step); }
    g_text(10, 248, 0, bench_on ? C_ORANGE : C_DIM, 16, b, ALIGN_L);

    int x = 268, y = 26;
    ctl(1, x, y, 208, 22, "SWEEP", sweep ? "policy x world" : "SLAM x world", C_CYAN); y += 26;
    ctl(2, x, y, 208, 22, "METRIC", MET_N[metric], C_CYAN); y += 26;
    fmt_int(b, seeds); ctl(3, x, y, 208, 22, "SEEDS", b, C_TEXT); y += 26;
    fmt_int(b, STEPS_OPT[stepi]); ctl(4, x, y, 208, 22, "STEPS", b, C_TEXT); y += 26;
    ctl(7, x, y, 208, 22, "UART LOG", uart_on ? "on" : "off", C_TEXT); y += 30;
    ctl(5, x, y, 100, 26, 0, bench_on ? "stop" : "run", bench_on ? C_ORANGE : C_GREEN);
    ctl(6, x + 108, y, 100, 26, 0, "clear", C_TEXT); y += 34;
    p = str_cat(b, sweep ? "SLAM: " : "policy: "); str_cat(p, sweep ? BACK_NAME[UC.back] : POL_NAME[UC.pol]);
    g_text(x + 4, y, 0, C_DIM, 16, b, ALIGN_L); y += 15;
}

void act_bench(int k, int dir)
{
    switch (k) {
    case 1: if (!bench_on) { sweep = !sweep; bench_clear(); } break;
    case 2: metric = wrapi(metric + dir, 5); break;
    case 3: if (!bench_on) { seeds = clampi(seeds + dir, 1, 8); bench_clear(); } break;
    case 4: if (!bench_on) { stepi = clampi(stepi + dir, 0, 2); bench_clear(); } break;
    case 5:
        bench_on = !bench_on;
        if (bench_on) {
            run_on = 0;
            if (done_runs >= nrows() * NWORLD * seeds) bench_clear();
            if (uart_on || (keys_sw & 4)) log_header();
        } else { started = 0; run_restart(); }
        break;
    case 6: if (!bench_on) bench_clear(); break;
    case 7: uart_on = !uart_on; break;
    }
}
