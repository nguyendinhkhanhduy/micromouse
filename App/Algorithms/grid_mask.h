#pragma once
#include "grid_nav.h"

/* Half-millimeter integer coordinates. */
#define GRID_CENTER 1U
#define GRID_EAST 2U
#define GRID_NORTH 4U
#define GRID_NORTH_EAST 8U
#define GRID_NORTH_WEST 16U
uint8_t Grid_RectMask(int x,int y,int x0,int y0,int x1,int y1);

/* Same swept probes with an explicit radius, including zero for the forbidden zone. */
uint8_t Grid_RectMaskRadius(int x,int y,int x0,int y0,int x1,int y1,int radius_mm);
