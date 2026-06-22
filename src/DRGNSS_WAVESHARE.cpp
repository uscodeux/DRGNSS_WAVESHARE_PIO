/******************************************************************************
"Main" Modul DRGNSS Project
Diver rescue & Navigation
runs on Waveshare ESP32-S3-RLCD-4.2
CPU ESP32-S3 Xtensa® 32-bit LX7 dual-core processor 
Built-in 512KB SRAM, 384KB ROM, stacked with 16MB Flash and 8MB PSRAM integrated
RLCD 4.2inch fully reflective screen with a resolution of 300 × 400,

Arduino Tools Settings:
Board: "ESP32S3 Dev Module"
USB CDC On Boot: "Enabled"
Flash Mode: "QIO 80Mhz"
Flash Size: "16MB (128Mb)"
Partition Scheme: "16M Flash (3MB APP/9.9MB FATFS)"
PSRAM: "OPI PSRAM"
******************************************************************************/

#include <Arduino.h>
#include <HardwareSerial.h>

#include "gfx.h"
#include "trk.h"
#include "imu.h"
#include "novram.h"
#include "sercom.h"
#include "gnss.h"
#include "button_bsp.h"


// define tasks
void Task_IMU 	( void *pvParameters );
void Task_UI  	( void *pvParameters );
void Task_COM  	( void *pvParameters );
void Task_TRK 	( void *pvParameters );
void Task_KEY	( void *pvParameters );
void Task_RG	( void *pvParameters );
void Task_GNSS	( void *pvParameters ); 

void compass_calibration_dialog(void);

// Range Counter Ticker Vars
int		rgcount_ticks 		= 0;
bool 	rgcount_is_runnning = false;	
xSemaphoreHandle	rgcount_sema;


// flag for USB Serial Connection 
bool	key_double_click = false;


/******************************************************************************
Arduino Startup, entry point after power-on
******************************************************************************/
void setup ()
{  
	int i;
	
  	// Initialize OLED 
 	gfx_init();

  	// Initialize the USB serial port
  	Serial.begin(115200);  
  	delay(1000); 								
	
	// Range Counter Init
    rgcount_sema = xSemaphoreCreateBinary();
  	if( rgcount_sema == NULL )
		if (Serial)
  			Serial.println("ERROR: rgcount_sema semaphore not created");

	// User Interface Buttons init
    Custom_ButtonInit();
	

 	xTaskCreatePinnedToCore(
   		Task_IMU
   		,  "Task_IMU"
   		,  4096
   		,  NULL
   		,  1
   		,  NULL
   		,  0);		// Running in Core 0



	xTaskCreatePinnedToCore(
    	Task_KEY
    	,  "Task_KEY"
    	,  2048
    	,  NULL
    	,  1
    	,  NULL
    	,  1);		// Running in Core 1


	xTaskCreatePinnedToCore(
    	Task_UI
    	,  "Task_UI"
    	,  8192
    	,  NULL
    	,  1
    	,  NULL
    	,  1);		// Running in Core 1


  	xTaskCreatePinnedToCore(
    	Task_COM
    	,  "Task_COM"
    	,  4096
    	,  NULL
    	,  1
    	,  NULL
    	,  1);		// Running in Core 1


 	xTaskCreatePinnedToCore(
    	Task_TRK
    	,  "Task_TRK"
    	,  4096
    	,  NULL
    	,  1
    	,  NULL
    	,  1);		// Running in Core 1


  	xTaskCreatePinnedToCore(
    	Task_RG
    	,  "Task_RG"
    	,  2048
    	,  NULL
    	,  1
    	,  NULL
    	,  1);		// Running in Core 1

	xTaskCreatePinnedToCore(
		Task_GNSS
		,  "Task_GNSS"
		,  4096
		,  NULL
		,  1
		,  NULL
		,  0);		// Running in Core 0

  	// Now the task scheduler, which takes over control of scheduling individual tasks, is automatically started.
}


/******************************************************************************
Loop Task, nur fuer temporaere Testzwecke
******************************************************************************/
void loop()
{	
	// gfx_testscreen(0);
  	// Empty. Things are done in Tasks.
}


/******************************************************************************
IMU Task
******************************************************************************/
void Task_IMU(void *pvParameters)
{
  	(void) pvParameters;

	// For Stability: wait before Serial2 init
  	vTaskDelay(1000 / portTICK_PERIOD_MS);
	
	// Imu Init
	imu_init();
  
	// imu endless loop
	imu_loop();

}


/******************************************************************************
COM Command Task
******************************************************************************/
void Task_COM(void *pvParameters) 
{
	(void) pvParameters;

	vTaskDelay(1000 / portTICK_PERIOD_MS);
	
	// endless loop
	sercom_loop();
	
}


/******************************************************************************
Tracker Task
******************************************************************************/
void Task_TRK(void *pvParameters) 
{
	(void) pvParameters;
  
	vTaskDelay(1000 / portTICK_PERIOD_MS);
	
	// endless loop
	trk_loop();
	
}


/******************************************************************************
Range Task
******************************************************************************/
void Task_RG(void *pvParameters) 
{
	(void) pvParameters;
  
	vTaskDelay(1000 / portTICK_PERIOD_MS);
	
	// endless loop
	portTickType prevWakeTime;
	
	// Loop 
	prevWakeTime = xTaskGetTickCount();
	while (1)
	{ 
		// Wait for the next cycle.
    	vTaskDelayUntil( &prevWakeTime, 100 / portTICK_PERIOD_MS );
		
		// BootButton Gedrückt ?
	    EventBits_t event = xEventGroupWaitBits(BootButtonGroups, (0x01 | 0x02 | 0x04), pdTRUE, pdFALSE, 0);
	    if (event & 0x01) 
		{
			// Key single pressed = Start / Stop rg counting
			if (rgcount_is_runnning == false)
				rgcount_is_runnning = true;	
			else
				rgcount_is_runnning = false;	
	     	// Serial.println("BootButtonGroups event & 0x01");
	    } 
		else if (event & 0x02) 
		{
			// Key double click: unused
			;
 	      	// Serial.println("BootButtonGroups event & 0x02");
	    }
		else if (event & 0x04) 
		{
			// Key long pressed = reset Track & range counter
			trk_init();
			rgcount_ticks = 0;
			rgcount_is_runnning = false;
  	      	// Serial.println("BootButtonGroups event & 0x04");
	    }
						
		// Zaehlen
		if (rgcount_is_runnning == true)	
		{
			// Zaehlerstand erhoehen
			rgcount_ticks++;
			xSemaphoreGive(rgcount_sema);
		}			
	}
		
}


/******************************************************************************
User Interface Task: Read Compass, Display Data
******************************************************************************/
void Task_UI(void *pvParameters)
{	
  	(void) pvParameters;
	portTickType prevWakeTime;

  // Navi Datensatz fuer Anzeige
	float	heading 	= 0;
	float	bearing  	= 0;
	float	distance 	= 0;
	float 	trmeter 	= 0;
  	int   	trindex   	= 0;

	// eeprom aka preferences init (incl. wp read)
	novram_init();

	// Track buffer clear
	trk_init();

	// Range counter clear
	rgcount_ticks = 0;

	// Compass Calibration Dialog
	compass_calibration_dialog();
	
	// Loop 
	prevWakeTime = xTaskGetTickCount();
	while (1)
	{ 
		// Wait for the next cycle.
    	vTaskDelayUntil( &prevWakeTime, 100 );

	  	// get compass heading
	  	heading = imu_get_heading();

	  	// get direction and distance to home (starting point)
	  	trk_home(&distance, &bearing); 
	
    	// get track (length) meters / actual index
	  	trmeter = trk_dat()->meter;
    	trindex = trk_dat()->ix;

	  	// zu kurzer Abstand ? 
    	if (distance < 1)	
      		// Draw only essential screen, bearing = -1 = nicht anzeigen	
		  	gfx_ui_draw_all(heading, -1, distance, trmeter, trindex);     
		else
    		// Draw complete user screen 
     	   gfx_ui_draw_all(heading, bearing, distance, trmeter, trindex); 
		
	}
	
}


/******************************************************************************
User Key for calibration
******************************************************************************/
void compass_calibration_dialog(void)
{
	int i;

 	// Abfrage auf Compass Calibration
	gfx_clr();
	gfx_showtext(0, "Compass Calibration ?");  
	gfx_showtext(1, "Double Click -> Yes");  
	
	key_double_click = false;	
	for (i = 0; i < 5; i++)
	{
		if (key_double_click == true)
			break;
		vTaskDelay(1000 / portTICK_PERIOD_MS);			
	}	
	
	if (key_double_click == true)
	{
		//*********** Magnetic Calibration
		imu_set_command(IMU_START_MAG_CALI);
		key_double_click = false;
		gfx_showtext(2, "Mag Cal ... "); 
		gfx_showtext(3, "Rotate slow in XYZ"); 
		gfx_showtext(4, "Double Click -> Stop"); 
		while (1)
		{
			if (key_double_click == true)
				break;
			vTaskDelay(1000 / portTICK_PERIOD_MS);			
		}	
		gfx_showtext(5, "Mag Cal stopped"); 
		imu_set_command(IMU_STOP_MAG_CALI);
		key_double_click = false;
		
		//********** ACC Calibration
		gfx_showtext(6, "ACC Cal ... "); 
		gfx_showtext(7, "Place and dont touch !"); 
		vTaskDelay(3000 / portTICK_PERIOD_MS);
		gfx_showtext(8, "Start Wait 5 sec ..."); 
		imu_set_command(IMU_START_ACC_CALI);
		vTaskDelay(5000 / portTICK_PERIOD_MS);				
		imu_set_command(IMU_STOP_ACC_CALI);
		gfx_showtext(9, "ACC Cal stopped"); 
		vTaskDelay(1000 / portTICK_PERIOD_MS);
	}
	
	gfx_showtext(10, "End cal dialog"); 
	vTaskDelay(1000 / portTICK_PERIOD_MS);			
}


/******************************************************************************
Keyboard Task
******************************************************************************/
void Task_KEY(void *pvParameters) 
{
  	(void) pvParameters;

	// Key polling Loop
 	while(1)
  	{
	    EventBits_t event = xEventGroupWaitBits(GP18ButtonGroups, (0x01 | 0x02 | 0x04), pdTRUE, pdFALSE, pdMS_TO_TICKS(2000));
	    if (event & 0x01) 
		{
			// Single press: unused
			;
	    	// Serial.println("GP18Button event & 0x01");
	    } 
		else if (event & 0x02) 
		{
			// Double click = Calibration mode
			key_double_click = true;
  	      	//Serial.println("GP18Button event & 0x02");
	    }
		else if (event & 0x04) 
		{
			// Long press : unused
			;
  	      	//Serial.println("GP18Button event & 0x04");
	    }
	}
}


/******************************************************************************
GNSS Task: empfängt und parsed GPS/GNSS NMEA Daten
Serial1 auf P1 Connector: TX=GPIO1 (Pin7), RX=GPIO2 (Pin9)
******************************************************************************/
void Task_GNSS(void *pvParameters)
{
	(void) pvParameters;

	vTaskDelay(1000 / portTICK_PERIOD_MS);

	gnss_init();
	gnss_loop();
}


