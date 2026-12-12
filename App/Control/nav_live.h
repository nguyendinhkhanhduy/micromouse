#ifndef NAV_LIVE_H
#define NAV_LIVE_H
#include <stddef.h>
#include <stdint.h>
/* Display-only sampling of the active MCU curve. */
#define NAV_LIVE_MAX_POINTS 65U
#define NAV_LIVE_ROUTE_CHUNK_POINTS 16U
uint16_t NavLive_Total(void);
int NavLive_Format(char *line,size_t capacity,uint32_t now,uint32_t received);
int NavLive_FormatRoute(char *line,size_t capacity,uint32_t now,uint16_t offset,uint16_t *sent);
#endif
