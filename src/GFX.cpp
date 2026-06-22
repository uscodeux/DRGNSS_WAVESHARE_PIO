/******************************************************************************
Display Grafics Funktions 
******************************************************************************/

/* includes   ****************************************************************/
#include <Arduino.h>
#include <SPI.h>
#include <ST73XX_UI.h>
#include <ST7305_4p2_BW_DisplayDriver.h>
#include <ST73xxPins.h>
#include <U8g2_for_ST73XX.h>

#include "defines.h"	// Version
#include "trk.h"
#include "imu.h"
#include "gfx.h"
#include "gnss.h"

/* constants  ****************************************************************/

// Fallback pin mapping for this example (edit here to customize)
#ifndef PIN_SDIN          // mosi
#define PIN_SDIN 12
#endif
#ifndef PIN_SCLK          // scl
#define PIN_SCLK 11
#endif
#ifndef PIN_DC
#define PIN_DC   5
#endif
#ifndef PIN_CS
#define PIN_CS   40
#endif
#ifndef PIN_RST
#define PIN_RST  41
#endif

// Gesamtdisplay        				
#define	GFX_WIDTH					300		// sharp memory display 240	
#define	GFX_HEIGHT					400		// sharp memory display 400	
                       				
// Track Konstanten
#define	TRK_X0						(GFX_WIDTH / 2) 			// 120
#define	TRK_Y0						(GFX_HEIGHT - TRK_X0)		// 200
                        				
#define TRK_AREA_X0					1
#define TRK_AREA_Y0					TRK_Y0 - TRK_X0				// 80
#define TRK_AREA_WIDTH				(GFX_WIDTH - 2)				// 238
#define TRK_AREA_HEIGHT				TRK_AREA_WIDTH				// 238
#define TRK_AREA_MINX				TRK_AREA_X0
#define TRK_AREA_MINY				TRK_AREA_Y0
#define TRK_AREA_MAXX				TRK_AREA_WIDTH				// 238
#define TRK_AREA_MAXY				(GFX_HEIGHT - 2)			// 318
#define TRK_POINT_R					5							// Radius Track Punkt

// Daten Display Konstanten
#define TRK_DATA_X0					TRK_AREA_X0					// Datenbereich am oberen Rand			
#define TRK_DATA_Y0					1
#define TRK_DATA_WIDTH				(GFX_WIDTH - 2) 
#define TRK_DATA_HEIGHT				(TRK_Y0 - TRK_X0) - 3	

// Dreieckspitze Heading am oberen Rand
#define	GFX_DAT_TRIANGLE_X0			(GFX_WIDTH / 2)	
#define	GFX_DAT_TRIANGLE_X1			(GFX_WIDTH / 2) -10	
#define	GFX_DAT_TRIANGLE_X2			(GFX_WIDTH / 2) +10		
#define	GFX_DAT_TRIANGLE_Y0			2	
#define	GFX_DAT_TRIANGLE_Y			26

// kleines Rechteck unter Heading
#define	GFX_DAT_RECTANGLE_X0		115	
#define	GFX_DAT_RECTANGLE_Y0		60
#define	GFX_DAT_RECTANGLE_W			10	
#define	GFX_DAT_RECTANGLE_H			30//20

// Moving Navi Pfeil überm Kompass
#define NAVI_LINE_OBEN_Y			60 		
#define NAVI_LINE_UNTEN_Y			98 		
#define NAVI_LINE_WIDTH 			5.0	
#define NAVI_MITTE_X0				150
#define NAVI_MITTE_Y0				62		
#define NAVI_TRIWIDTH				10
#define NAVI_TRIHEIGHT				32
	
// Cursorpositionen fuer Bearing / Heading / Distance
#define GFX_DAT_CURSOR_X_HEAD		130
#define GFX_DAT_CURSOR_Y_HEAD		50	

#define GFX_DAT_CURSOR_X_BEAR		8
#define GFX_DAT_CURSOR_Y_BEAR		GFX_DAT_CURSOR_Y_HEAD	
#define GFX_DAT_CURSOR_X_DIST		8								
#define GFX_DAT_CURSOR_Y_DIST		28							

#define GFX_DAT_CURSOR_X_TRSUM		220
#define GFX_DAT_CURSOR_Y_TRSUM		28
#define GFX_DAT_CURSOR_X_IX			220
#define GFX_DAT_CURSOR_Y_IX			GFX_DAT_CURSOR_Y_HEAD

// GPS Anzeigebereich am unteren Displayrand
#define GPS_PANEL_Y     318     // Trennung Kompass / GPS-Daten
#define GPS_PANEL_H     (GFX_HEIGHT - GPS_PANEL_Y)   // 82 px
#define GPS_LINE1_Y     334     // Baseline Zeile 1 (Status)
#define GPS_LINE2_Y     356     // Baseline Zeile 2 (Koordinaten)

// Kompass Kreis Konstanten
#define MC_COCE_R					((GFX_WIDTH / 2)-5)	// -5 da Radius+1..3, Compass Kreis Radius
#define MC_COCE_MARKLEN 			12							// Markierung (east,west,sud) +/- Laenge zum Kreis
#define MC_COCE_MARKWIDTH 			5.0							// Markierung Dicke
#define MC_COCE_MARK_R				8							// Markierung Radius Punkt
#define MC_COCE_NORDPFEIL_DGRAD 	6							// Nordpfeil delta grad
#define MC_COCE_NORDPFEIL_DRAD 		30							// Nordpfeil delta radius


/* types      ****************************************************************/
// X/Y Punkt im Koordinatensystem
typedef struct punkt
{
	float x;			// x Achse
	float y;			// y Achse
} PUNKT;

/* prototypes ****************************************************************/
/* #P> */
static void draw_markline 		(PUNKT *pcenter, float grad, float radius);
static void draw_bearmark 		(PUNKT *pcenter, float grad, float radius);
static void draw_nordpfeil  	(PUNKT *pcenter, float grad, float radius);
static void draw_komasskreis	(PUNKT *pcenter, float radius);
static void calc_kreispunkt 	(PUNKT *pkreis, PUNKT *pcenter, float grad, float ll);
static void drawLineWidth 		(int x0, int y0, int x1, int y1, float wd, uint16_t color);
/* #P< */


/* variables  ****************************************************************/  
const ST73xxPins PINS{PIN_DC, PIN_CS, PIN_SCLK, PIN_SDIN, PIN_RST};
ST7305_4p2_BW_DisplayDriver display(PINS, SPI);
U8G2_FOR_ST73XX u8g2_for_st73xx;
	
// Umrechnung Tracker meter Werte ins Pixel System
float 	gfx_m2pixel = 10;		// 1 m = 10 pixel

/******************************************************************************
Init ST7789 320x240
******************************************************************************/
void gfx_init(void)   
{    
	// If your MCU needs explicit SPI pin binding (e.g., ESP32), keep this:
	SPI.begin(PIN_SCLK, -1, PIN_SDIN, PIN_CS);
	
		// start & clear the display  display.initialize();
	display.initialize();
	display.High_Power_Mode();
	display.display_on(true);
	display.display_Inversion(false);
	
	u8g2_for_st73xx.begin(display);   // hook u8g2 to the driver
	
	display.clearDisplay();
	display.display();
	
	// Text + shapes
	u8g2_for_st73xx.setFontDirection(0);
	u8g2_for_st73xx.setForegroundColor(ST7305_COLOR_BLACK);
	u8g2_for_st73xx.setBackgroundColor(ST7305_COLOR_WHITE);
	
	// Intro
	u8g2_for_st73xx.setFont(u8g2_font_helvB18_tf);
	u8g2_for_st73xx.setCursor(10, 40);
	u8g2_for_st73xx.print("DRGNSS");
	u8g2_for_st73xx.setCursor(150, 40);
	u8g2_for_st73xx.print(VERSION);
	u8g2_for_st73xx.setCursor(10, 70);
	u8g2_for_st73xx.print("INIT...");
	display.display();
	
	delay(1000); 								

}


/******************************************************************************
Text anzeigen, line = 0 ... 10
******************************************************************************/
void gfx_showtext(int line, char *txt)   
{    
	int ypos;
	
	// Zeilenposition berechnen
	if (line > 10)
		line = 10;
	ypos = 70 + (line * 30);
	
	u8g2_for_st73xx.setCursor(10, ypos);
	u8g2_for_st73xx.print(txt);
	display.display();
}


/******************************************************************************
Clearscreen  
******************************************************************************/
void gfx_clr(void)   
{    
	// Bilschirm buffer loeschen
	display.clearDisplay();			
	display.display();
}


/******************************************************************************
GPS Koordinaten und Status im unteren Displaybereich anzeigen
******************************************************************************/
static void gfx_gnss_data(void)
{
    GNSS_DATA *gps = gnss_get_data();
    char buf[44];

    // Weisser Hintergrund - überdeckt Kompassbogen + Trackpunkte im GPS-Bereich
    display.drawFilledRectangle(0, GPS_PANEL_Y, GFX_WIDTH, GPS_PANEL_H, ST7305_COLOR_WHITE);
    // Trennlinie
    drawLineWidth(0, GPS_PANEL_Y, GFX_WIDTH, GPS_PANEL_Y, 2.0f, ST7305_COLOR_BLACK);

    u8g2_for_st73xx.setFont(u8g2_font_helvB12_tf);

    if (gnss_has_fix()) {
        // Zeile 1: Satellitenanzahl + Geschwindigkeit + Höhe
        snprintf(buf, sizeof(buf), "%dSat  %.0fkm/h  %.0fm",
                 gps->satellites, gps->speed_kmh, gps->altitude);
        u8g2_for_st73xx.setCursor(8, GPS_LINE1_Y);
        u8g2_for_st73xx.print(buf);

        // Zeile 2: Koordinaten in Dezimalgrad mit Hemisphäre
        snprintf(buf, sizeof(buf), "%c%.4f  %c%.4f",
                 gps->lat >= 0 ? 'N' : 'S', fabs(gps->lat),
                 gps->lon >= 0 ? 'E' : 'W', fabs(gps->lon));
        u8g2_for_st73xx.setCursor(8, GPS_LINE2_Y);
        u8g2_for_st73xx.print(buf);
    } else {
        // Kein Fix: Satellitenanzahl + Suchmeldung
        snprintf(buf, sizeof(buf), "%dSat  GPS SUCHE...", gps->satellites);
        u8g2_for_st73xx.setCursor(8, GPS_LINE1_Y);
        u8g2_for_st73xx.print(buf);
    }

    // Originalfont wiederherstellen
    u8g2_for_st73xx.setFont(u8g2_font_helvB18_tf);
}


/******************************************************************************
Draw complete user screen
******************************************************************************/
void gfx_ui_draw_all(float heading, float	bearing, float distance, float trmeter, int trindex)
{	
	// Bilschirm buffer loeschen
	display.clearDisplay();			

	// draw complete track data
 	gfx_trk_draw_all_headup( trk_dat(), heading);

	// Draw Compass circle, bearing nur wenn distance > 1m
	gfx_trk_center_comp(heading, bearing);  
	
	// moving Navi Balken zeichnen
	gfx_navi_drawing(heading, bearing);

	// GPS Koordinaten und Status im unteren Displaybereich
	gfx_gnss_data();

	// Numerisches Datenfeld ausgeben: head, bear, trackmeter, aktuellen track index
	// (RG-Indikator wird hier über den GPS-Bereich gezeichnet)
	gfx_trk_data(heading, bearing, distance, trmeter, trindex);

	// Bildschirmupdate
	display.display();
	
}


/******************************************************************************
 Sreen Test
******************************************************************************/
void gfx_testscreen(float imu_heading)
{	
	float	heading 	= 0.0;
	float	bearing  	= 45;
	float	distance 	= 185;
	float 	trmeter 	= 1233;
	int		trindex		= 999;


	gfx_clr();
	gfx_showtext(0, "Testscreen Loop");  
	delay(1000); 								


	// Bilschirm buffer loeschen
	//display.clearDisplay();			
	//gfx_trk_center_comp(heading, bearing);  
	//display.display();
	//delay(1000); 								

	// Bilschirm buffer loeschen
	display.clearDisplay();			

	// draw complete track data
	// Hier ist der Bug drin !!!!
 	gfx_trk_draw_all_headup( trk_dat(), heading);

	// Draw Compass circle, bearing nur wenn distance > 1m
	gfx_trk_center_comp(heading, bearing);  
	
	// moving Navi Balken zeichnen		
	//gfx_navi_drawing(heading, bearing);		

	// Numerisches Datenfeld ausgeben: head, bear, trackmeter, aktuellen track index
	//gfx_trk_data(heading, bearing, distance, trmeter, trindex); 
	
	// Bildschirmupdate
	display.display();
	delay(1000); 								


	// wenn heading < 1, dann Simulation
	if (imu_heading < 0)
		heading 	= 135.0;
	else
		heading = imu_get_heading();

	while (1)
	{
		if (imu_heading < 0)
			gfx_ui_draw_all(heading, bearing, distance, trmeter, trindex); 
		else
			gfx_ui_draw_all(imu_get_heading(), bearing, distance, trmeter, trindex); 

		// Loop Durchlaufzeit
  		delay(500);

		if (imu_heading < 0)
		{
			// Daten update Simulation
			heading += 1.0;
			if (heading >= 360.0)
				heading = 0;
		}
	}
}


/******************************************************************************
Track Darstellung daten anzeigen
******************************************************************************/
void gfx_trk_data(float heading, float bearing, float distance, float tracksum, int trackindex)
{
	extern bool 	rgcount_is_runnning;
	
	// Draw Heading Marke							
	display.drawFilledTriangle( 	GFX_DAT_TRIANGLE_X0, GFX_DAT_TRIANGLE_Y0, 
																GFX_DAT_TRIANGLE_X1, GFX_DAT_TRIANGLE_Y, 
																GFX_DAT_TRIANGLE_X2, GFX_DAT_TRIANGLE_Y, 
																ST7305_COLOR_BLACK);

    // kleines Rechteck unterhalb Heading
	// display.drawFilledRectangle(	GFX_DAT_RECTANGLE_X0, GFX_DAT_RECTANGLE_Y0, 
	//															GFX_DAT_RECTANGLE_W, 	GFX_DAT_RECTANGLE_H, 
	//															ST7305_COLOR_BLACK);

	// Heading ausgeben
	u8g2_for_st73xx.setCursor(GFX_DAT_CURSOR_X_HEAD, GFX_DAT_CURSOR_Y_HEAD);
	u8g2_for_st73xx.print(heading,0);

	// Bearing ausgeben
	u8g2_for_st73xx.setCursor(GFX_DAT_CURSOR_X_BEAR, GFX_DAT_CURSOR_Y_BEAR);
	if (bearing > 0)
		u8g2_for_st73xx.print(bearing,0);
	
	// Distance ausgeben
	u8g2_for_st73xx.setCursor(GFX_DAT_CURSOR_X_DIST, GFX_DAT_CURSOR_Y_DIST);
	u8g2_for_st73xx.print(distance,0);	
	
	// Index ausgeben
	u8g2_for_st73xx.setCursor(GFX_DAT_CURSOR_X_IX, GFX_DAT_CURSOR_Y_IX);
	u8g2_for_st73xx.print(trackindex);
	                            
	// Gesamtstrecke ausgeben
	u8g2_for_st73xx.setCursor(GFX_DAT_CURSOR_X_TRSUM, GFX_DAT_CURSOR_Y_TRSUM);
	u8g2_for_st73xx.print(tracksum,0);	
	
	// RG Count Status anzeigen
	if ( rgcount_is_runnning == true )
		display.drawFilledCircle(	
										18,   	// X: 
										382,   	// Y: 
										10,  	// Circle Durchmesser in pixel
										ST7305_COLOR_BLACK);		
	else
		display.drawFilledRectangle(	8, 
										372, 
										20, 
										20, 
										ST7305_COLOR_BLACK);
													
}


/******************************************************************************
Testen ob Punkt innerhalb Darstellungsbereich
******************************************************************************/
bool point_is_visible(float xp, float yp)
{
	if (xp < TRK_AREA_MINX)	return false;
	if (yp < TRK_AREA_MINY)	return false;
	if (xp > TRK_AREA_MAXX)	return false;
	if (yp > TRK_AREA_MAXY)	return false;
	return true;
}
        

/******************************************************************************
letzten Track Punkt zeichen, North up
******************************************************************************/
void gfx_trk_draw_point (KARTES *pk)
{	               
	display.drawFilledCircle(	
		(int)((pk->x * gfx_m2pixel) + TRK_X0),   	// X: Normal von links nach rechts
		(int)(TRK_Y0 - (pk->y * gfx_m2pixel)),   	// Y: Umdrehen: von oben nach unten
		TRK_POINT_R,                				// Circle Durchmesser in pixel
		ST7305_COLOR_BLACK);		
	
}


/******************************************************************************
letzten Track Punkt zeichen, Head Up
******************************************************************************/
void gfx_trk_draw_point_headup (KARTES *pk, float heading)
{	          
	float xp, yp;
	float phi;
	                                  
	// Aus Heading drehwinkel machen
	// Hier experimentelle Informatik
	phi = (90 - heading) - 90;
  	if (phi < 0)
    	phi += 360;

	// phi in rad
	phi = ((phi * PI) / 180);
	                             
	// Koordinaten um phi drehen
	xp = pk->x * gfx_m2pixel * cos(phi) + pk->y * gfx_m2pixel * sin(phi);
	yp = pk->x * gfx_m2pixel * sin(phi) * (-1) + pk->y * gfx_m2pixel * cos(phi); 
	
	// Umrechnen in Pixelkoordinaten
	xp = TRK_X0 + xp;		// X: Normal von links nach rechts
	yp = TRK_Y0 - yp;		// Y: Umdrehen: von oben nach unten
		
	// Punkt ausserhalb Darstellungsbereich ?
	if ( point_is_visible(xp, yp) == false )
		return;
	
	// Punkt zeichnen     
	display.drawFilledCircle(xp, yp, TRK_POINT_R, ST7305_COLOR_BLACK);		
	
}

#if 0
/******************************************************************************
alle Track Punkte zeichnen
******************************************************************************/
void gfx_trk_draw_all (TRACK *ptrk)
{    
	int i;
	
	if (ptrk->ix == 0)
		return;
		              
	for (i = 0; i < ptrk->ix; i++)
		gfx_trk_draw_point(&ptrk->buf[i]);
	
}
#endif


/******************************************************************************
alle Track Punkte zeichnen
******************************************************************************/
void gfx_trk_draw_all_headup (TRACK *ptrk, float heading)
{    
	int i;
	KARTES mp;
	
	mp.x = 0;
	mp.y = 0;
	gfx_trk_draw_point(&mp);

	if (ptrk->ix == 0)
		return;
	
	for (i = 0; i < ptrk->ix; i++)
	{
		mp.x = ptrk->buf[i].x - ptrk->buf[ptrk->ix-1].x;
		mp.y = ptrk->buf[i].y - ptrk->buf[ptrk->ix-1].y;
		gfx_trk_draw_point_headup(&mp, heading);
	}
	
}


/******************************************************************************
Center Compass updaten
******************************************************************************/
void gfx_trk_center_comp (float heading, float bearing)
{
	PUNKT 	pcenter = {TRK_X0, TRK_Y0};		// Compass Mitte

	// Kompass Kreis zeichnen     
	draw_komasskreis(&pcenter, MC_COCE_R);

	// Pfeilspitze zeichen
	draw_nordpfeil 	(&pcenter, heading, 			MC_COCE_R);		//Nord
  
	// Restliche Himmelsrichtungen markieren 
	draw_markline 	(&pcenter, heading + 180,	MC_COCE_R);		// Sud
	draw_markline 	(&pcenter, heading + 270, MC_COCE_R);		// West
	draw_markline 	(&pcenter, heading + 90, 	MC_COCE_R);		// East
	
 	// Bearing Darstellung disabled ?
  	if (bearing < 0)
 		return;
	
	// Bearing Markierung zeichen
	draw_bearmark 	(&pcenter, bearing, 			MC_COCE_R); 	// Bearing

}


/******************************************************************************
Markierung (Linie) auf Kreisbahn zeichen
******************************************************************************/
static void draw_markline (PUNKT *pcenter, float grad, float radius)
{    	
	PUNKT 	p1, p2;
	
	calc_kreispunkt (&p1,  pcenter, grad, radius - MC_COCE_MARKLEN);
	calc_kreispunkt (&p2,  pcenter, grad, radius);	
	drawLineWidth		(p1.x, p1.y, p2.x, p2.y, MC_COCE_MARKWIDTH, ST7305_COLOR_BLACK);
}


/******************************************************************************
(Bearing) Markierung  auf Kreisbahn zeichen
******************************************************************************/
static void draw_bearmark (PUNKT *pcenter, float grad, float radius)
{    
	PUNKT 	pos;
	
	calc_kreispunkt (&pos,  pcenter, grad, radius - MC_COCE_MARK_R);
	
	display.drawFilledCircle(	pos.x,      			// x
									pos.y,        							// y
									MC_COCE_MARK_R, 						// Markierungspunkt Radius
									ST7305_COLOR_BLACK);   			// color  
									
	display.drawFilledCircle(	pos.x,      			// x
									pos.y,        							// y
									MC_COCE_MARK_R / 2, 				// Markierungspunkt Radius
									ST7305_COLOR_WHITE);   			// color  
}


/******************************************************************************
Nordpfeil auf Kreisbahn zeichen
******************************************************************************/
static void draw_nordpfeil (PUNKT *pcenter, float grad, float radius)
{    
	PUNKT 	phead;
	PUNKT 	pfeil1, pfeil2;
	
	// Heading Kreisposition
	calc_kreispunkt (&phead, pcenter, grad, radius);
	
	// Pfeil Schenkelpositionen
	calc_kreispunkt (&pfeil1, pcenter, grad + MC_COCE_NORDPFEIL_DGRAD, radius -MC_COCE_NORDPFEIL_DRAD);
	calc_kreispunkt (&pfeil2, pcenter, grad - MC_COCE_NORDPFEIL_DGRAD, radius -MC_COCE_NORDPFEIL_DRAD);
	
	// Pfeilspitze zeichen
	display.drawFilledTriangle(phead.x, phead.y, pfeil1.x, pfeil1.y, pfeil2.x, pfeil2.y, ST7305_COLOR_BLACK);
  		
}


/******************************************************************************
Kompass Kreis zeichen
******************************************************************************/
static void draw_komasskreis (PUNKT *pcenter, float radius)
{    
	// Kompass Kreis zeichnen     
	display.drawCircle(	pcenter->x,    					// x
									pcenter->y,     						// y
									radius,    									// radius
									ST7305_COLOR_BLACK);	  		// color  
	display.drawCircle(	pcenter->x,    					// x
									pcenter->y,     						// y
									radius+1,    								// radius
									ST7305_COLOR_BLACK);	  		// color  
	display.drawCircle(	pcenter->x,    					// x
									pcenter->y,     						// y
									radius+2,    								// radius
									ST7305_COLOR_BLACK);	  		// color  
	display.drawCircle(	pcenter->x,    					// x
									pcenter->y,     						// y
									radius+3,    								// radius
									ST7305_COLOR_BLACK);	  		// color  
}


/******************************************************************************
Punkt x/y auf Kreisbahn berechnen, 
Eingangsgrösse: Kreismitte x/y und Winkel und Schenkellaenge
******************************************************************************/
static void calc_kreispunkt (PUNKT *pkreis, PUNKT *pcenter, float grad, float ll)
{    
	float   rad;
	rad = ((360 - grad) * PI) / 180;
	pkreis->x 	= pcenter->x + sin(rad) * ll;
	pkreis->y 	= pcenter->y - cos(rad) * ll;	
}


/******************************************************************************
This algorithm draws an anti-aliased line of wd pixel width.
******************************************************************************/
static void drawLineWidth (int x0, int y0, int x1, int y1, float wd, uint16_t color)
{ 
	int dx = abs(x1-x0), sx = x0 < x1 ? 1 : -1; 
  int dy = abs(y1-y0), sy = y0 < y1 ? 1 : -1; 
  int err = dx-dy, e2, x2, y2;                          /* error value e_xy */
  float ed = dx+dy == 0 ? 1 : sqrt((float)dx*dx+(float)dy*dy);
   
  for (wd = (wd+1)/2; ; ) 
	{  
			/* pixel loop */
     	display.writePoint(x0, y0, color/*max(0,255*(abs(err-dx+dy)/ed-wd+1))*/ );
     	e2 = err; 
			x2 = x0;
     	if (2*e2 >= -dx) 
		 	{                                           /* x step */
     	   for (e2 += dy, y2 = y0; e2 < ed*wd && (y1 != y2 || dx > dy); e2 += dx)
     	      display.writePoint(x0, y2 += sy, color/*max(0,255*(abs(e2)/ed-wd+1))*/);
     	   if (x0 == x1) 
					 break;
     	   e2 = err; err -= dy; x0 += sx; 
     	} 
     	if (2*e2 <= dy) 
		 	{                                            /* y step */
     	   for (e2 = dx-e2; e2 < ed*wd && (x1 != x2 || dx < dy); e2 += dy)
     	      display.writePoint(x2 += sx, y0, color/*max(0,255*(abs(e2)/ed-wd+1))*/ );
     	   if (y0 == y1) 
					 break;
     	   err += dx; y0 += sy; 
     	}
  }
	
}


/******************************************************************************
 Display Navi 
******************************************************************************/
void gfx_navi_drawing (float heading, float bearing)
{
	int 	trix0; 		// 0 = left bar; 90 = right bar
	int 	hbdiff;
	
	drawLineWidth		(NAVI_MITTE_X0, NAVI_LINE_OBEN_Y,  NAVI_MITTE_X0, NAVI_LINE_UNTEN_Y,  NAVI_LINE_WIDTH, ST7305_COLOR_BLACK);
	drawLineWidth		(0, NAVI_LINE_OBEN_Y,  GFX_WIDTH, NAVI_LINE_OBEN_Y,  NAVI_LINE_WIDTH, ST7305_COLOR_BLACK);
	drawLineWidth		(0, NAVI_LINE_UNTEN_Y, GFX_WIDTH, NAVI_LINE_UNTEN_Y, NAVI_LINE_WIDTH, ST7305_COLOR_BLACK);

	if (bearing < 0)
		return;
	
	// Richtung der Abweichung
	// Winkeldifferenz immer eine positive Richtungsänderung < 360
	hbdiff = ((int)(heading - bearing) + 360) % 360;
	
	// subtrahiere bei hbdiff > 180 einfach 360, dann hast Du Winkel mit -180 <hbdiff ≤180
	if (hbdiff > 180)
		hbdiff -= 360;

	// neuer code mit Darstellung +/- 135 Grad
	// innerhalbb +/- 135 Grad
	if ( abs(hbdiff) <= 135 )
		trix0 = 135 - hbdiff;
	else
		trix0 = (hbdiff < 0) ? 270 : 0;

	// 0 ... 135 = Mitte ... Mitte + 135
	// Bildschirmmitte auf trix0: 0 .. 135 ==> Schirm: NAVI_MITTE_X0 - 135 .. NAVI_MITTE_X0 + 135
	trix0 += NAVI_MITTE_X0 - 135;

	// alter original code mit Darstellung +/- 45 Gtad
#if 0
	// innerhalbb +/- 45 Grad
	if ( abs(hbdiff) <=45 )
		trix0 = 45 - hbdiff;
	else
		trix0 = (hbdiff < 0) ? 90 : 0;
			
	// Bildschirmmitte auf trix0: 0 .. 90 ==> Schirm: NAVI_MITTE_X0 - 90 .. NAVI_MITTE_X0 + 90
	trix0 *= 2;
	trix0 += NAVI_MITTE_X0 - 90;
#endif

	//	Display Compass Triangle		
	display.drawFilledTriangle(
		(uint16_t)(trix0), NAVI_MITTE_Y0,
		(uint16_t)(trix0 -NAVI_TRIWIDTH), NAVI_MITTE_Y0 + NAVI_TRIHEIGHT,	
		(uint16_t)(trix0 +NAVI_TRIWIDTH), NAVI_MITTE_Y0 + NAVI_TRIHEIGHT,	
		ST7305_COLOR_BLACK	);	
							
}


