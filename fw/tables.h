/* tables.h - small integer sine (Bhaskara-style rational approximation) for the drawing code */
#pragma once
#include <stdint.h>
static inline int qsin(unsigned a)   /* a in 1/1024 turn, Q15 */
{
    a &= 1023;
    int u = (int)(a & 511), t = u * (512 - u), v = (t << 13) / ((327680 - t) >> 4);
    return (a & 512) ? -v : v;
}
static inline int qcos(unsigned a) { return qsin(a + 256); }
