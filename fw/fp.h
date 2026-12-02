/* fp.h - single precision in integer arithmetic, RNE, flush to zero (see fp.c) */
#pragma once
#include <stdint.h>
uint32_t fp_mul(uint32_t a, uint32_t b);
uint32_t fp_add(uint32_t a, uint32_t b);
uint32_t fp_sub(uint32_t a, uint32_t b);
uint32_t fp_div(uint32_t a, uint32_t b);
uint32_t fp_sqrt(uint32_t a);
uint32_t fp_from_int(int32_t v);
int32_t fp_to_int(uint32_t a);
int fp_cmp(uint32_t a, uint32_t b);
