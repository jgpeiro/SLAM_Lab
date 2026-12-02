/* fmath.h - float functions with the same results on the PicoRV32 (soft-float) and the PC */
#pragma once
#include <stdint.h>
#define PI_F 3.14159265f
float fsqrt(float x);
float fsin(float x);
float fcos(float x);
float fatan2(float y, float x);
float fexp(float x);
float flog(float x);
float fwrap(float a);                 /* to (-pi, pi] */
int   iround(float x);
float fabsf_(float x);
static inline float fsq(float x) { return x * x; }
/* random numbers: xorshift32 */
uint32_t rnd_u(uint32_t *s);
float rnd_n(uint32_t *s);             /* N(0, 1): sum of 12 uniforms - 6 (exact in float arithmetic) */
float rnd_f(uint32_t *s);             /* [0, 1) */
