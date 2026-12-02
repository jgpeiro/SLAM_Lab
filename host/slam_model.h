/* slam_model.h - C model of the SLAM engine */
#pragma once
#include <stdint.h>
void slam_model_reset(void);
uint32_t slam_model_cycles_total(void);
uint32_t sl_rd(unsigned a);
void sl_wr(unsigned a, uint32_t v);
