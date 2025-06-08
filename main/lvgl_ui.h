#ifndef ZEGAREK_UI_H
#define ZEGAREK_UI_H


#include "lvgl.h"
extern int screen_num;
extern int screen_off_tick;
extern int gauge;
extern int gauge_change;

#ifdef __cplusplus
extern "C" {
#endif


void init_screen2();

#ifdef __cplusplus
} /*extern "C"*/
#endif

#endif /*ZEGAREK_UI_H*/