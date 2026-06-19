/******************************************************************************
Magnetic Compass Funktions 
WitMotion AHRS IMU Sensor | WT901B
Google Drive:
https://drive.google.com/drive/folders/1F2oTeQccvxNKxq6nW6isxhYecPMagr8M
******************************************************************************/

/* includes   ****************************************************************/
#include <Arduino.h>
#include <HardwareSerial.h>

#include "REG.h"
#include "wit_ser_sdk.h"
#include "imu.h"

/* constants  ****************************************************************/

// --------------------------------------------------------
// Hardware Serial2 GPS Serial port
// --------------------------------------------------------
#define TXD2 			43 			//TX2 pin
#define RXD2 			44 			//RXX2 pin

// WIT SDK 
#define ACC_UPDATE		0x01
#define GYRO_UPDATE		0x02
#define ANGLE_UPDATE	0x04
#define MAG_UPDATE		0x08
#define READ_UPDATE		0x80

/* macros     ****************************************************************/
/* types      ****************************************************************/

/* prototypes ****************************************************************/
/* #P> */
static void SensorUartSend(uint8_t *p_data, uint32_t uiSize);
static void SensorDataUpdata(uint32_t uiReg, uint32_t uiRegNum);
static void Delayms(uint16_t ucMs);
/* #P< */

/* globals *******************************************************************/

// --------------------------------------------------------
// Compass Heading: 0 .. 359
// --------------------------------------------------------
double	imu_heading = 120;

// Heading Correction
float 	imu_headoff = 0;

// flag for IMU Task Disable
bool	imu_task_disable = false;

// flag for IMU User Command
int		imu_user_command = IMU_CMD_NO;


// WIT SDK 
static volatile char s_cDataUpdate = 0; 


/******************************************************************************
Compass Init
******************************************************************************/
void	imu_init (void)   
{   
	//Serial2 port auf Rx 16 und Tx 17
  	Serial2.begin(9600,SERIAL_8N1,RXD2,TXD2);
   
	WitInit();
	WitSerialWriteRegister(SensorUartSend);
	WitRegisterCallBack(SensorDataUpdata);
  	WitDelayMsRegister(Delayms);
	
	//AutoScanSensor(); 
	  
}

/******************************************************************************
Compass Heading 
******************************************************************************/
double	imu_get_heading (void)   
{   
	return imu_heading;	  
}

/******************************************************************************
IMU 
******************************************************************************/
void	imu_set_command (int command)   
{   
	imu_user_command = command;
}

/*******************************************************************************
FD IMU Task (endless) Loop
*******************************************************************************/
void 	imu_loop (void)
{
	double heading;
	int i;
	float fAcc[3], fGyro[3], fAngle[3];


	// IMU Task Loop forever
	while (1)
	{ 
		// Task disabled ?
		if (imu_task_disable == true)
		{
		  vTaskDelay(1000 / portTICK_PERIOD_MS);
		  continue;
		}
		
		// Daten vom IMU Sensor
	    while (Serial2.available())
	    {
	      WitSerialDataIn(Serial2.read()); // setzt s_cDataUpdate Variable
	    }
		
		// User Kommando einschleusen ?
		if (imu_user_command != IMU_CMD_NO)
		{
			switch (imu_user_command)
			{
			case IMU_START_ACC_CALI:
				if(WitStartAccCali() != WIT_HAL_OK) Serial.print("\r\nStart AccCali Error\r\n"); 						 	
				break;
				
			case IMU_STOP_ACC_CALI : 	
				if(WitStopAccCali() != WIT_HAL_OK) Serial.print("\r\nStop AccCali Error\r\n"); 						 				
				break;
				
			case IMU_START_MAG_CALI: 
				if(WitStartMagCali() != WIT_HAL_OK) Serial.print("\r\nStart MagCali Error\r\n");
				break;
				
			case IMU_STOP_MAG_CALI :
				if(WitStopMagCali() != WIT_HAL_OK) Serial.print("\r\nStop MagCali Error\r\n"); 						 				 	
				break;		
			default: 
				Serial.print("\r\nUnknown User Command Error\r\n"); 				
				break;
			}	
				
			// Kommando wurde ausgeführt
			imu_user_command = IMU_CMD_NO;
		}

		// check for update
		if(s_cDataUpdate)
		{
			for(i = 0; i < 3; i++)
			{
				fAcc[i] 	= sReg[AX+i] 	/ 32768.0f * 16.0f;
				fGyro[i] 	= sReg[GX+i] 	/ 32768.0f * 2000.0f;
				fAngle[i] 	= sReg[Roll+i] 	/ 32768.0f * 180.0f;
			}
			if(s_cDataUpdate & ACC_UPDATE)
			{
				// Serial.print((1);"acc:");
				// Serial.print((1);fAcc[0], 3);
				// Serial.print((1);" ");
				// Serial.print((1);fAcc[1], 3);
				// Serial.print((1);" ");
				// Serial.print((1);fAcc[2], 3);
				// Serial.print((1);"\r\n");
				s_cDataUpdate &= ~ACC_UPDATE;
			}
			if(s_cDataUpdate & GYRO_UPDATE)
			{
				// Serial.print((1);"gyro:");
				// Serial.print((1);fGyro[0], 1);
				// Serial.print((1);" ");
				// Serial.print((1);fGyro[1], 1);
				// Serial.print((1);" ");
				// Serial.print((1);fGyro[2], 1);
				// Serial.print((1);"\r\n");
				s_cDataUpdate &= ~GYRO_UPDATE;
			}
			if(s_cDataUpdate & ANGLE_UPDATE)
			{
				// Serial.print((1);"angle:");
				// Serial.print((1);fAngle[0], 3);
				// Serial.print((1);" ");
				// Serial.print((1);fAngle[1], 3);
				// Serial.print((1);" ");
				// Serial.print((1);fAngle[2], 3);
				// Serial.print((1);"\r\n");
				s_cDataUpdate &= ~ANGLE_UPDATE;
			}
			if(s_cDataUpdate & MAG_UPDATE)
			{
				// Serial.print((1);"mag:");
				// Serial.print((1);sReg[HX]);
				// Serial.print((1);" ");
				// Serial.print((1);sReg[HY]);
				// Serial.print((1);" ");
				// Serial.print((1);sReg[HZ]);
				// Serial.print((1);"\r\n");
				s_cDataUpdate &= ~MAG_UPDATE;
			}
      	  	s_cDataUpdate = 0;
		} // endif if (s_cDataUpdate)
			
		// vom Sensor Kommen  0..-179 +179..0 
		heading = (double)fAngle[2];
		// heading = (double)JY901.stcAngle.Angle[2]/32768*180;
		
		// Umwandlung 0..359
		if (heading < 0)
			heading = -heading;
		else
			heading = 360 - heading;
				
	  	// offset
	  	heading += imu_headoff;
	  	if (heading < 0)
	      	heading += 360;
	  	if (heading >= 360)
	     	heading -= 360;

		// update global heading var
		imu_heading = heading;


	    vTaskDelay(10);    // ??? noch noetig ????
	} // end while 1


}


/*******************************************************************************
FD IMU Sercom bridge
*******************************************************************************/
void 	imu_sercom_bridge (void)
{
	// IMU Loop anhalten
	imu_task_disable = true;
	vTaskDelay(100 / portTICK_PERIOD_MS);
	
	// Loop until reset
	while(1)
	{
		// Serial Interface not initialized ?
		if ( !Serial )
		{
		    vTaskDelay(100);  
			continue;		
		}
		// Serial2 Interface not initialized ?
		if ( !Serial2 )
		{
		    vTaskDelay(100);  
			continue;		
		}

		// If anything comes in Serial 
	  	if ( Serial.available() )       	
		{
			// read it and send it out Serial2 (IMU) 
	    	Serial2.write(Serial.read());   
	  	}
		
		// If anything comes in Serial2 (IMU) 
	  	if ( Serial2.available() )      			
		{
			// read it and send it out Serial 
	   	 	Serial.write(Serial2.read());   
	  	}		
	}	 // end while 1
	
}



/*******************************************************************************
FD WIT SDK Uart send
*******************************************************************************/
static void SensorUartSend(uint8_t *p_data, uint32_t uiSize)
{
  Serial2.write(p_data, uiSize);
  Serial2.flush();
}

/*******************************************************************************
FD WIT SDK Data receive 
*******************************************************************************/
static void SensorDataUpdata(uint32_t uiReg, uint32_t uiRegNum)
{
	int i;
    for(i = 0; i < uiRegNum; i++)
    {
        switch(uiReg)
        {
            case AZ:
				s_cDataUpdate |= ACC_UPDATE;
            break;
            case GZ:
				s_cDataUpdate |= GYRO_UPDATE;
            break;
            case HZ:
				s_cDataUpdate |= MAG_UPDATE;
            break;
            case Yaw:
				s_cDataUpdate |= ANGLE_UPDATE;
            break;
            default:
				s_cDataUpdate |= READ_UPDATE;
			break;
        }
		uiReg++;
    }
}

/*******************************************************************************
FD Delay Function for WIT SDK 
*******************************************************************************/
static void Delayms(uint16_t ucMs)
{
	vTaskDelay(ucMs / portTICK_PERIOD_MS);
}

