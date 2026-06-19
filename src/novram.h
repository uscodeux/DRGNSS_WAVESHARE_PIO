/******************************************************************************
NOVRAM defines
******************************************************************************/
#ifndef NOVRAM_H
#define NOVRAM_H

#include <Arduino.h>

// Prototypes
void novram_init(void);
void novram_write_headoff(void);
void novram_write_ticks2m(void);
void novram_write_distmin(void);
void novram_write_m2pixel(void);
void novram_printlog(Stream *Serp);

#endif
