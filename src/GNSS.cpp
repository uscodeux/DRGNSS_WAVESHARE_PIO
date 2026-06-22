/******************************************************************************
GNSS Module
Empfängt NMEA-Sätze über Serial1 (GPIO1/GPIO2) und parsed:
  $GPRMC / $GNRMC  -> lat, lon, speed, course, fix
  $GPGGA / $GNGGA  -> altitude, satellites
******************************************************************************/

#include <Arduino.h>
#include <HardwareSerial.h>
#include "gnss.h"

/* Interner Zustand ************************************************************/
static GNSS_DATA    gnss_data = {0};
static char         nmea_buf[100];
static uint8_t      nmea_pos = 0;

/* Hilfsfunktionen *************************************************************/

// NMEA Koordinate DDDMM.MMMM -> Dezimalgrad
static double nmea_to_decimal(const char *val, char hemi)
{
    double raw = atof(val);
    int    deg = (int)(raw / 100);
    double min = raw - deg * 100.0;
    double result = deg + min / 60.0;
    if (hemi == 'S' || hemi == 'W')
        result = -result;
    return result;
}

// Gibt das n-te Komma-Feld aus einem NMEA-Satz zurück
static const char* nmea_field(const char *sentence, int n)
{
    static char field[20];
    int   comma = 0;
    const char *p = sentence;

    while (*p && comma < n) {
        if (*p++ == ',')
            comma++;
    }
    int i = 0;
    while (*p && *p != ',' && *p != '*' && i < (int)sizeof(field) - 1)
        field[i++] = *p++;
    field[i] = '\0';
    return field;
}

// NMEA Checksumme prüfen
static bool nmea_checksum_ok(const char *sentence)
{
    if (sentence[0] != '$')
        return false;
    const char *p   = sentence + 1;
    const char *ast = strchr(p, '*');
    if (!ast || strlen(ast) < 3)
        return false;
    uint8_t calc = 0;
    while (p != ast)
        calc ^= (uint8_t)(*p++);
    uint8_t given = (uint8_t)strtol(ast + 1, NULL, 16);
    return calc == given;
}

/* Parser **********************************************************************/

static void parse_rmc(const char *s)
{
    // $GPRMC,HHMMSS,A,LLLL.LL,N,YYYYY.YY,E,knots,course,DDMMYY,...*hh
    const char *status = nmea_field(s, 2);
    if (status[0] != 'A')
        return;     // kein Fix

    // nmea_field() nutzt einen statischen Puffer — Felder einzeln kopieren
    // bevor der nächste Aufruf den Puffer überschreibt
    char lat_str[12], lon_str[12];
    char lat_h, lon_h;
    strncpy(lat_str, nmea_field(s, 3), sizeof(lat_str) - 1); lat_str[sizeof(lat_str)-1] = '\0';
    lat_h = nmea_field(s, 4)[0];
    strncpy(lon_str, nmea_field(s, 5), sizeof(lon_str) - 1); lon_str[sizeof(lon_str)-1] = '\0';
    lon_h = nmea_field(s, 6)[0];

    double lat = nmea_to_decimal(lat_str, lat_h);
    double lon = nmea_to_decimal(lon_str, lon_h);
    float  spd = atof(nmea_field(s, 7)) * 1.852f;  // knots -> km/h
    float  crs = atof(nmea_field(s, 8));

    gnss_data.lat           = lat;
    gnss_data.lon           = lon;
    gnss_data.speed_kmh     = spd;
    gnss_data.course        = crs;
    gnss_data.fix           = true;
    gnss_data.fix_timestamp = millis();
}

static void parse_gga(const char *s)
{
    // $GPGGA,HHMMSS,LLLL.LL,N,YYYYY.YY,E,quality,sats,hdop,alt,M,...*hh
    int quality = atoi(nmea_field(s, 6));
    if (quality == 0)
        return;

    gnss_data.satellites = atoi(nmea_field(s, 7));
    gnss_data.altitude   = atof(nmea_field(s, 9));
}

static void process_sentence(const char *s)
{
    if (!nmea_checksum_ok(s))
        return;

    // Satztyp prüfen (GP* oder GN* für Multi-Constellation)
    if (strncmp(s + 3, "RMC", 3) == 0)
        parse_rmc(s);
    else if (strncmp(s + 3, "GGA", 3) == 0)
        parse_gga(s);
}

/* Öffentliche Funktionen ******************************************************/

void gnss_init(void)
{
    Serial1.begin(GNSS_BAUD, SERIAL_8N1, GNSS_RXD, GNSS_TXD);
}

void gnss_loop(void)
{
    while (1) {
        while (Serial1.available()) {
            char c = Serial1.read();

            if (c == '$') {
                nmea_pos = 0;
            }
            if (nmea_pos < sizeof(nmea_buf) - 1) {
                nmea_buf[nmea_pos++] = c;
            }
            if (c == '\n' && nmea_pos > 6) {
                nmea_buf[nmea_pos] = '\0';
                process_sentence(nmea_buf);
                nmea_pos = 0;
            }
        }

        // Fix-Timeout prüfen
        if (gnss_data.fix && (millis() - gnss_data.fix_timestamp > GNSS_FIX_TIMEOUT_MS))
            gnss_data.fix = false;

        vTaskDelay(50 / portTICK_PERIOD_MS);
    }
}

bool gnss_has_fix(void)
{
    return gnss_data.fix;
}

GNSS_DATA* gnss_get_data(void)
{
    return &gnss_data;
}
