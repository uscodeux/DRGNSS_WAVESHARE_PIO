/******************************************************************************
GNSS Module defines
GPS/GNSS via Serial1 auf P1 Connector Pin 7 (TX=GPIO1) / Pin 9 (RX=GPIO2)
******************************************************************************/
#ifndef GNSS_H
#define GNSS_H

#include <stdbool.h>

// Pins am P1 Connector
#define GNSS_TXD    1       // P1 Pin 7
#define GNSS_RXD    2       // P1 Pin 9
#define GNSS_BAUD   9600

// Maximales Alter einer gültigen Position bevor fix=false
#define GNSS_FIX_TIMEOUT_MS   5000

typedef struct {
    double      lat;            // Breitengrad  (WGS84, Dezimalgrad)
    double      lon;            // Längengrad   (WGS84, Dezimalgrad)
    float       speed_kmh;      // Geschwindigkeit in km/h
    float       course;         // Kurs in Grad (0..360)
    float       altitude;       // Höhe über NN in Meter
    int         satellites;     // Anzahl empfangener Satelliten
    bool        fix;            // true = gültige Position vorhanden
    uint32_t    fix_timestamp;  // millis() beim letzten gültigen Fix
} GNSS_DATA;

// Prototypes
void        gnss_init(void);
void        gnss_loop(void);
bool        gnss_has_fix(void);
GNSS_DATA*  gnss_get_data(void);

#endif
