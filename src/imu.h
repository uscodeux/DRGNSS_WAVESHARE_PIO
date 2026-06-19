/******************************************************************************
IMU defines
******************************************************************************/
#ifndef IMU_H
#define IMU_H


// Constants

#define IMU_CMD_NO			0	// no command
#define IMU_START_ACC_CALI  1	// int32_t WitStartAccCali(void);
#define IMU_STOP_ACC_CALI 	2	// int32_t WitStopAccCali(void);
#define IMU_START_MAG_CALI	3   // int32_t WitStartMagCali(void);
#define IMU_STOP_MAG_CALI   4   // int32_t WitStopMagCali(void);

// Extern variables
extern double	imu_heading;
extern float	imu_headoff;

// Prototypes
void	imu_init (void);
double	imu_get_heading (void);
void	imu_set_command (int command);
void	imu_loop (void);
void 	imu_sercom_bridge (void);

#endif
