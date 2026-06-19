/******************************************************************************
PREF Module, replaces the old eeprom module, on ESP32 use Preferences
used to store and retrieve the lat/lon values from the destination fix
******************************************************************************/
#include <Arduino.h>
#include "EEPROM.h"
#include "imu.h"

// define the number of bytes you want to access
#define EEPROM_SIZE 				110

#define NOVRAM_ADDRESS_HEADOFF		8	
#define NOVRAM_ADDRESS_TICKS2M		88
#define NOVRAM_ADDRESS_DISTMIN		92
#define NOVRAM_ADDRESS_M2PIXEL		96
#define NOVRAM_ADDRESS_FINGERPRINT	100

#define FINGERPRINT_EEPROMVALID		4711

// Tracker constants from TRK and GFX Modul
extern float 	trk_ticks2m; 
extern float	trk_distmin; 
extern float 	gfx_m2pixel; 

unsigned int	fingerprint = 0;

/******************************************************************************
Init NOVRAM
******************************************************************************/
void novram_init (void)
{
	//Serial.println("Init novaram");
  	if ( !EEPROM.begin(EEPROM_SIZE) ) 
	{
    	Serial.println("Failed to initialise EEPROM");
    	Serial.println("Restarting...");
    	vTaskDelay(1000 / portTICK_PERIOD_MS);
    	ESP.restart();
  	}
	//Serial.println("done");
	
	// Fingerabdruck lesen um Inhalt des EEPROMs zu validieren
	fingerprint	= EEPROM.readInt(NOVRAM_ADDRESS_FINGERPRINT);
	if (fingerprint != FINGERPRINT_EEPROMVALID)
	{
		// EEPROM defaults schreiben
	    EEPROM.writeInt(NOVRAM_ADDRESS_FINGERPRINT, FINGERPRINT_EEPROMVALID);
	    EEPROM.writeFloat(NOVRAM_ADDRESS_HEADOFF, imu_headoff);
	    EEPROM.writeFloat(NOVRAM_ADDRESS_TICKS2M, trk_ticks2m);
	    EEPROM.writeFloat(NOVRAM_ADDRESS_DISTMIN, trk_distmin);
	    EEPROM.writeFloat(NOVRAM_ADDRESS_M2PIXEL, gfx_m2pixel);		
	    EEPROM.commit();	
	}

	// Read Heading Offset
	imu_headoff = EEPROM.readFloat(NOVRAM_ADDRESS_HEADOFF);
	
	// Read tracker constants
	trk_ticks2m = EEPROM.readFloat(NOVRAM_ADDRESS_TICKS2M);
	trk_distmin = EEPROM.readFloat(NOVRAM_ADDRESS_DISTMIN);
	gfx_m2pixel = EEPROM.readFloat(NOVRAM_ADDRESS_M2PIXEL);

}


/******************************************************************************
write heading offset
******************************************************************************/
void novram_write_headoff(void)
{
 	// Store the wp values to the NOVRAM
  EEPROM.writeFloat(NOVRAM_ADDRESS_HEADOFF, imu_headoff);
  EEPROM.commit();	
}


/******************************************************************************
write TICKS2M
******************************************************************************/
void novram_write_ticks2m(void)
{
 	// Store the wp values to the NOVRAM
  EEPROM.writeFloat(NOVRAM_ADDRESS_TICKS2M, trk_ticks2m);
  EEPROM.commit();	
}


/******************************************************************************
write DISTMIN
******************************************************************************/
void novram_write_distmin(void)
{
 	// Store the wp values to the NOVRAM
  EEPROM.writeFloat(NOVRAM_ADDRESS_DISTMIN, trk_distmin);
  EEPROM.commit();	
}


/******************************************************************************
write M2PIXEL
******************************************************************************/
void novram_write_m2pixel(void)
{
 	// Store the wp values to the NOVRAM
  EEPROM.writeFloat(NOVRAM_ADDRESS_M2PIXEL, gfx_m2pixel);
  EEPROM.commit();	
}


/******************************************************************************
Ausgabe alle LOG Daten
******************************************************************************/
void	novram_printlog (Stream *Serp)   
{
#if 0
	int i;
	
	// check for serial usb connection established
	if (!Serial)
		return;

	// gesamten LOG Buffer lesen
	EEPROM.readBytes(NOVRAM_ADDRESS_LOG, log_buffer, sizeof(log_buffer));

	
	Serp->print("\r\n"); 
		
	Serp->print("WP LAT\t"); 
	Serp->print(wp_lat,8); 			 
	Serp->print("\r\n"); 	
	
	Serp->print("WP LON\t"); 
	Serp->print(wp_lon,8); 			 
	Serp->print("\r\n"); 
	Serp->print("\r\n"); 
		
	Serp->print("LOG INDEX "); 
	Serp->print(novram_logindex);				 
	Serp->print("\r\n"); 

	for (i = 0; i < NOVRAM_LOG_NUMLOG; i++)
	{
			Serp->print(i);
			Serp->print("\t"); 
			Serp->print(log_buffer[i].tim);			 
			Serp->print("\t"); 
			Serp->print(log_buffer[i].dat);			 
			Serp->print("\t"); 
			Serp->print(log_buffer[i].lat,8); 			 
			Serp->print("\t"); 
			Serp->print(log_buffer[i].lon,8);				 
			Serp->print("\r\n"); 
	}
	Serp->print("\r\n");
	
#endif	 
}



