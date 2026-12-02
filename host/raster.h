#pragma once
#include <stdint.h>
/* estimated clocks: per skipped command 1, per active command GPU_COST_ACTIVE, per text character
   GPU_COST_CHAR, per pixel 1 (the RTL reports the real numbers); a line has 2600 clocks */
#define GPU_COST_ACTIVE 4
#define GPU_COST_CHAR 2
typedef struct { int on, s, w; uint8_t idx[128]; } map_line_t;     /* the map display row of one line */
int raster_line(const uint32_t *dl, const uint32_t *gd, const map_line_t *ml, const uint16_t *pal, uint16_t bg, int y,
                uint16_t *line);
void map_display_row(const uint16_t *grid, uint32_t map1, uint32_t mapctl, int g, uint8_t *out);
int map_row_of_line(uint32_t map0, uint32_t map1, int y);
int raster_frame(const uint32_t *dl, const uint32_t *gd, const uint16_t *grid, uint32_t map0, uint32_t map1,
                 uint32_t mapctl, const uint16_t *pal, uint16_t bg, uint16_t *fb);
