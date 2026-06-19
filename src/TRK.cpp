/******************************************************************************
Mode TRK
Tracking functions
******************************************************************************/

#include <Arduino.h>
#include "trk.h"
#include "imu.h"

// Tickerstand Umrechnung nach meter, Tracker Werte haben meter
float 	trk_ticks2m = 0.1;

// Mindesabstand zwischen 2 Trackpunkten in meter
float	trk_distmin = 0.1;

// Track Daten ix und buf
TRACK	trackdata;

// aus IMU Task
extern bool	 imu_task_disable;

/******************************************************************************
Track init
******************************************************************************/
void trk_init ()
{
	int i;
	
	// clear track buffer
	for (i = 0; i < TRK_BUFSIZE; i++)
	{
		trackdata.buf[i].x = 0;
		trackdata.buf[i].y = 0;		
	}
	trackdata.ix 	= 0;
	trackdata.meter = 0;
}   


/*******************************************************************************
FD Tracker Task (endless) Loop
*******************************************************************************/
void 	trk_loop (void)
{
	extern 	xSemaphoreHandle rgcount_sema;
	extern	int	rgcount_ticks;
	double 	meter;				// Gesamtstrecke vom Tracker
	double 	delta_meter;	// Streckenabschnitt
	double	heading;
	int		hix;
	bool	log_header = true;
	
	trk_init();
	rgcount_ticks = 0;
	
	heading = 0;
	hix 	= 0;

	// TRK Task Loop forever
	while (1)
	{ 
		// IMU Task disabled ? dann nix machen
		if (imu_task_disable == true)
		{
		  	vTaskDelay(1000 / portTICK_PERIOD_MS);
			continue;
		}
		
		// Wait for rgcount ticker
    	xSemaphoreTake( rgcount_sema, portMAX_DELAY );
		
		// aktuellen Streckenstand holen
    	meter = rgcount_ticks * trk_ticks2m;
		
		// differenz zum letzen mal
		delta_meter = meter - trackdata.meter;

		// Heading 
		heading += imu_heading;
		hix++;
			
		// mindest Abstand zwischen 2 Punkten
		if (delta_meter <= trk_distmin)
		{
			continue;          // keinen neuen Punkt einbauen
		}	  

		// Mittelwert Heading
		heading = heading / (double)hix;

		// Neuen Punkt einbauen 
		trk_insert_point(delta_meter, heading);

		// Gesamtstrecke aktualisieren
		trackdata.meter = meter;

#if 0 //*US!
		// Serial Logging
		if ( serlog() != NULL)
		{
			if ( log_header == true )
			{
				serlog()->print("systicks, \t");
				serlog()->print("heading, \t");
				serlog()->print("meter, \t");
				serlog()->print("delta_meter, \t");
				serlog()->print("x, \t");
				serlog()->println("y");
				log_header = false;
			}
			
			serlog()->print( xTaskGetTickCount() );								serlog()->print(", \t");
			serlog()->print(heading);															serlog()->print(", \t");
			serlog()->print(meter);																serlog()->print(", \t");	
			serlog()->print(delta_meter);													serlog()->print(", \t");
			if (trackdata.ix > 1)
			{
				serlog()->print(trackdata.buf[trackdata.ix-1].x);		serlog()->print(", \t");	
				serlog()->print(trackdata.buf[trackdata.ix-1].y);		serlog()->print(", \t");			
				
			}
			serlog()->println();
		}
		else
			log_header = true;
#endif

		// Mittelwerbildung ruecksetzen
		heading = 0;
		hix = 0;
		
	} // end while 1
}


/******************************************************************************
Zugriff auf Tracker Variablen
******************************************************************************/
TRACK *trk_dat (void)
{                            
	return &trackdata;
}


/******************************************************************************
Zugriff auf aktuellen Punkt 
******************************************************************************/
KARTES *trk_actual_point ()
{   
	if (trackdata.ix == 0)
		return &trackdata.buf[0];
	else
		return &trackdata.buf[trackdata.ix-1];
}


/******************************************************************************
neuen Track Punkt hinzufuegen
******************************************************************************/
void trk_insert_point (double delta_meter, double heading)
{
	POLAR 	pnext;
	KARTES 	knext;
	
	// neuen Punkt berechnen
	pnext.rho = delta_meter;
	pnext.phi = comp2phi(heading);
	polar2kartes(&knext, &pnext);
	
	// Koppelnavigation: zum letzten Punkt aufaddieren
	if (trackdata.ix == 0)
	{
		trackdata.buf[trackdata.ix].x = knext.x;	
		trackdata.buf[trackdata.ix].y = knext.y;	
	}
	else
	{
		trackdata.buf[trackdata.ix].x = trackdata.buf[trackdata.ix-1].x + knext.x;	
		trackdata.buf[trackdata.ix].y = trackdata.buf[trackdata.ix-1].y + knext.y;
	}
		
	// naechste Pufferposition
	if (trackdata.ix < TRK_BUFSIZE-1)
		trackdata.ix++;
	
}


/******************************************************************************
alle Track Punkte ausgeben
******************************************************************************/
void trk_print_all (Stream *Serp)
{    
	int i;
	
	if (trackdata.ix == 0)
		return;
		    
	Serp->print("\r\n"); 
	for (i = 0; i < trackdata.ix; i++)
	{
		Serp->print(i);
		Serp->print("\t"); 
		Serp->print(trackdata.buf[i].x);			 
		Serp->print("\t"); 
		Serp->print(trackdata.buf[i].y); 			 
		Serp->print("\r\n"); 
	}	
	Serp->print("\r\n"); 
	
}


/******************************************************************************
Track Abstand und Richtung Ursprung
******************************************************************************/
void trk_home (float *dist, float *bear)
{     
	POLAR 	phome;
	 
	// Trackbuffer leer
	if (trackdata.ix == 0)
	{
		*dist = 0;
		*bear = 0;   
		return;
	}
	
	// Heimatvektor 
	kartes2polar(&phome, &trackdata.buf[trackdata.ix-1]);
	*dist = (float)(phome.rho);
	
	// Kompasskurs zum Endpunkt
	*bear = (float)phi2comp(phome.phi);
	
	// Kompasskurs zum Ursprung (180° Gegenkurs) 
	*bear = *bear + 180;
	if (*bear >= 360)
		*bear -= 360;
}


/******************************************************************************
Umrechnung Kompasskurs Heading nach Winkel phi von der X Achse aus gemessen:
Compass:	0  ... 90  ... 180 ... 270 ... 359
PHI:			90 ...  0  ... 270 ... 180 ... 
******************************************************************************/
double comp2phi (double compass)
{
	double phi;
	
	phi = 90 - compass;
	
  	if (phi < 0)
      phi += 360;
	
	return phi;
}


/******************************************************************************
Umrechnung Winkel phi nach Kompasskurs
PHI:			90 ...  0  ... 270 ... 180 ... 
Compass:	0  ... 90  ... 180 ... 270 ... 359
******************************************************************************/
double phi2comp (double phi)
{
	double compass;
	
	compass = 90 - phi;
	
  	if (compass < 0)
      compass += 360;
	
	return compass;
}


/******************************************************************************
Umrechnung Kartesisches Koordinaten in Polarkoordinaten
 r = (x² + y²)1/2
 phi = arctan2 (y,x)
******************************************************************************/
void kartes2polar (POLAR *pp, KARTES *kp)
{
	pp->rho = sqrt((kp->x)*(kp->x) + (kp->y)*(kp->y));
	pp->phi = atan2(kp->y, kp->x) * 180 / PI;
}


/******************************************************************************
Umrechnung Polarkoordinaten in Kartesisches Koordinaten
******************************************************************************/
void polar2kartes (KARTES *kp, POLAR *pp)
{
	double phi_rad;
	
	phi_rad = ((pp->phi * PI) / 180);
	kp->x = cos(phi_rad) * pp->rho;
	kp->y = sin(phi_rad) * pp->rho;	
}






