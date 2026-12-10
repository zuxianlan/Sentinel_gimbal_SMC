#ifndef __DM_IMU_H
#define __DM_IMU_H

#include "fdcan.h"
#include "CAN_receive.h"
#include "math.h"
#include "arm_math.h"

#define ACCEL_CAN_MAX (58.8f)
#define ACCEL_CAN_MIN	(-58.8f)
#define GYRO_CAN_MAX	(34.88f)
#define GYRO_CAN_MIN	(-34.88f)
#define PITCH_CAN_MAX	(90.0f)
#define PITCH_CAN_MIN	(-90.0f)
#define ROLL_CAN_MAX	(180.0f)
#define ROLL_CAN_MIN	(-180.0f)
#define YAW_CAN_MAX		(180.0f)
#define YAW_CAN_MIN 	(-180.0f)
#define TEMP_MIN			(0.0f)
#define TEMP_MAX			(60.0f)
#define Quaternion_MIN	(-1.0f)
#define Quaternion_MAX	(1.0f)

typedef struct
{
    //CAN相关变量
    Struct_CAN_Manage_Object *Can_Manage_Object;
    uint16_t Can_Tx_ID;
    uint16_t Can_Rx_ID;
    uint8_t *Tx_Data;

    float pitch;
    float roll;
    float yaw;

    float gyro[3];
    float accel[3];

    float q[4];

    float cur_temp;

}DM_imu_t;


void DM_imu_reve(DM_imu_t *DM_imu, uint8_t *Rx_Data);
void DM_imu_Init(DM_imu_t *DM_imu, FDCAN_HandleTypeDef *hfdcan, uint16_t __CAN_Tx_ID, uint16_t __CAN_Rx_ID);
void IMU_RequestData(uint16_t can_id,uint8_t reg);

extern const DM_imu_t *get_DM_imu_point(void);

extern DM_imu_t DM_imu;

#endif
