/* la.c - 3 x 3 linear algebra in float (row major).  SPDX-License-Identifier: MIT */
#include "run.h"

void m3_mul(const float *a, const float *b, float *c)
{
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) c[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
}

void m3_mulT(const float *a, const float *b, float *c)
{
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) c[3 * i + j] = a[3 * i] * b[3 * j] + a[3 * i + 1] * b[3 * j + 1] + a[3 * i + 2] * b[3 * j + 2];
}

void m3_add(float *a, const float *b) { for (int i = 0; i < 9; i++) a[i] += b[i]; }

float m3_det(const float *a)
{
    return a[0] * (a[4] * a[8] - a[5] * a[7]) - a[1] * (a[3] * a[8] - a[5] * a[6]) + a[2] * (a[3] * a[7] - a[4] * a[6]);
}

int m3_inv(const float *a, float *b)
{
    float d = m3_det(a);
    if (d == 0.0f) return 0;
    float r = 1.0f / d;
    b[0] = (a[4] * a[8] - a[5] * a[7]) * r; b[1] = (a[2] * a[7] - a[1] * a[8]) * r; b[2] = (a[1] * a[5] - a[2] * a[4]) * r;
    b[3] = (a[5] * a[6] - a[3] * a[8]) * r; b[4] = (a[0] * a[8] - a[2] * a[6]) * r; b[5] = (a[2] * a[3] - a[0] * a[5]) * r;
    b[6] = (a[3] * a[7] - a[4] * a[6]) * r; b[7] = (a[1] * a[6] - a[0] * a[7]) * r; b[8] = (a[0] * a[4] - a[1] * a[3]) * r;
    return 1;
}

void m3_sym(float *a)
{
    float t;
    t = 0.5f * (a[1] + a[3]); a[1] = a[3] = t;
    t = 0.5f * (a[2] + a[6]); a[2] = a[6] = t;
    t = 0.5f * (a[5] + a[7]); a[5] = a[7] = t;
}

/* z ~ N(0, P): Cholesky factor L (P = L L^T) times standard normals; P must be positive definite */
void m3_chol_sample(const float *P, float *z, uint32_t *rng)
{
    float l00 = fsqrt(P[0] > 1e-12f ? P[0] : 1e-12f);
    float l10 = P[3] / l00, l20 = P[6] / l00;
    float d1 = P[4] - l10 * l10;
    float l11 = fsqrt(d1 > 1e-12f ? d1 : 1e-12f);
    float l21 = (P[7] - l20 * l10) / l11;
    float d2 = P[8] - l20 * l20 - l21 * l21;
    float l22 = fsqrt(d2 > 1e-12f ? d2 : 1e-12f);
    float n0 = rnd_n(rng), n1 = rnd_n(rng), n2 = rnd_n(rng);
    z[0] = l00 * n0;
    z[1] = l10 * n0 + l11 * n1;
    z[2] = l20 * n0 + l21 * n1 + l22 * n2;
}
