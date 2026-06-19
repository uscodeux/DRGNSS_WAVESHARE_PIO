/******************************************************************************
GFX defines
******************************************************************************/
#ifndef GFX_H
#define GFX_H

#include "trk.h"

// Prototypes
void gfx_init(void);
void gfx_showtext(int line, char *txt);
void gfx_clr(void);
void gfx_ui_draw_all(float heading, float bearing, float distance, float trmeter, int trindex);
void gfx_testscreen(float imu_heading);
void gfx_trk_data(float heading, float bearing, float distance, float tracksum, int trackindex);
void gfx_trk_draw_point(KARTES *pk);
void gfx_trk_draw_point_headup(KARTES *pk, float heading);
void gfx_trk_draw_all(TRACK *ptrk);
void gfx_trk_draw_all_headup(TRACK *ptrk, float heading);
void gfx_trk_center_comp(float heading, float bearing);
void gfx_navi_drawing(float heading, float bearing);

#endif
