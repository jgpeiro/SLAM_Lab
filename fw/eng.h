/* eng.h - driver of the SLAM engine: parameters, jobs, VRAM floats.  SPDX-License-Identifier: MIT */
#pragma once
#include <stdint.h>
#include "slam.h"

void eng_init(void);                         /* ranges, log-odds, score table */
void eng_pose(float x, float y, float t);    /* metres, radians -> POSE_X, POSE_Y, POSE_CS */
void eng_beams(int b, int first, int step);
void eng_start(int op);
void eng_wait(void);
static inline void eng_run(int op) { eng_start(op); eng_wait(); }
uint32_t eng_cs(float t);                    /* {sin, cos} Q1.14 */
extern uint32_t eng_clk;                     /* clocks of the jobs run so far (BUSYACC) */
uint32_t eng_busy_total(void);

/* scan buffer of the beams of the robot: 128 beams, 1/128 turn apart, from the heading on */
static inline uint32_t scan_rd(int b) { return SL_RD(SL_SCAN + 4 * b); }
static inline void scan_wr(int b, uint32_t v) { SL_WR(SL_SCAN + 4 * b, v); }

/* VRAM as float */
float vf(int i);
void vfw(int i, float v);

/* MATCH: window around pose (x, y, t); n_theta rotations of dt, nx x ny offsets of step cells (Q.8) */
void eng_match(float x, float y, float t, int nth, float dt, int nx, int ny, int step_q8, int store, int vptr);
/* result of the last MATCH as a pose */
void eng_best(float x, float y, float t, int nth, float dt, int nx, int ny, int step_q8, float *bx, float *by, float *bt, int *score, int *npts);

