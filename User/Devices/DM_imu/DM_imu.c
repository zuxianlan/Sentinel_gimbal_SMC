#include "DM_imu.h"

DM_imu_t DM_imu;

const DM_imu_t *get_DM_imu_point(void)
{
    return &DM_imu;
}

void DM_imu_Init(DM_imu_t *DM_imu, FDCAN_HandleTypeDef *hfdcan, uint16_t __CAN_Tx_ID, uint16_t __CAN_Rx_ID)
{
    if(hfdcan->Instance == FDCAN1)
    {
        DM_imu->Can_Manage_Object = &CAN1_Manage_Object;
    }
    else if(hfdcan->Instance == FDCAN2)
    {
        DM_imu->Can_Manage_Object = &CAN2_Manage_Object;
    }
    else if(hfdcan->Instance == FDCAN3)
    {
        DM_imu->Can_Manage_Object = &CAN3_Manage_Object;
    }

    DM_imu->Can_Tx_ID = __CAN_Tx_ID;
    DM_imu->Can_Rx_ID = __CAN_Rx_ID;
    DM_imu->Tx_Data = CAN_DM_imu_Tx_Data;

}

/**
************************************************************************
* @brief:      	float_to_uint: 浮点数转换为无符号整数函数
* @param[in]:   x_float:	待转换的浮点数
* @param[in]:   x_min:		范围最小值
* @param[in]:   x_max:		范围最大值
* @param[in]:   bits: 		目标无符号整数的位数
* @retval:     	无符号整数结果
* @details:    	将给定的浮点数 x 在指定范围 [x_min, x_max] 内进行线性映射，映射结果为一个指定位数的无符号整数
************************************************************************
**/
int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
    /* Converts a float to an unsigned int, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x_float-offset)*((float)((1<<bits)-1))/span);
}
/**
************************************************************************
* @brief:      	uint_to_float: 无符号整数转换为浮点数函数
* @param[in]:   x_int: 待转换的无符号整数
* @param[in]:   x_min: 范围最小值
* @param[in]:   x_max: 范围最大值
* @param[in]:   bits:  无符号整数的位数
* @retval:     	浮点数结果
* @details:    	将给定的无符号整数 x_int 在指定范围 [x_min, x_max] 内进行线性映射，映射结果为一个浮点数
************************************************************************
**/
float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    /* converts unsigned int to float, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

void IMU_UpdateAccel(DM_imu_t *DM_imu, uint8_t* Rx_Data)
{
    uint16_t accel[3];

    accel[0] = Rx_Data[3]<<8|Rx_Data[2];
    accel[1] = Rx_Data[5]<<8|Rx_Data[4];
    accel[2] = Rx_Data[7]<<8|Rx_Data[6];

    DM_imu->accel[0] = uint_to_float(accel[0],ACCEL_CAN_MIN,ACCEL_CAN_MAX,16);
    DM_imu->accel[1] = uint_to_float(accel[1],ACCEL_CAN_MIN,ACCEL_CAN_MAX,16);
    DM_imu->accel[2] = uint_to_float(accel[2],ACCEL_CAN_MIN,ACCEL_CAN_MAX,16);

}

void IMU_UpdateGyro(DM_imu_t *DM_imu, uint8_t* Rx_Data)
{
    uint16_t gyro[3];

    gyro[0] = Rx_Data[3]<<8|Rx_Data[2];
    gyro[1] = Rx_Data[5]<<8|Rx_Data[4];
    gyro[2] = Rx_Data[7]<<8|Rx_Data[6];

    DM_imu->gyro[0] = uint_to_float(gyro[0],GYRO_CAN_MIN,GYRO_CAN_MAX,16);
    DM_imu->gyro[1] = uint_to_float(gyro[1],GYRO_CAN_MIN,GYRO_CAN_MAX,16);
    DM_imu->gyro[2] = uint_to_float(gyro[2],GYRO_CAN_MIN,GYRO_CAN_MAX,16);
}


void IMU_UpdateEuler(DM_imu_t *DM_imu, uint8_t* Rx_Data)
{
    int euler[3];

    euler[0] = Rx_Data[3]<<8|Rx_Data[2];
    euler[1] = Rx_Data[5]<<8|Rx_Data[4];
    euler[2] = Rx_Data[7]<<8|Rx_Data[6];

    DM_imu->pitch = uint_to_float(euler[0],PITCH_CAN_MIN,PITCH_CAN_MAX,16) / 180.0f * PI;
    DM_imu->yaw = uint_to_float(euler[1],YAW_CAN_MIN,YAW_CAN_MAX,16) / 180 * PI;
    DM_imu->roll = uint_to_float(euler[2],ROLL_CAN_MIN,ROLL_CAN_MAX,16) / 180 * PI;
}


void IMU_UpdateQuaternion(DM_imu_t *DM_imu, uint8_t* Rx_Data)
{
    int w = Rx_Data[1]<<6| ((Rx_Data[2]&0xF8)>>2);
    int x = (Rx_Data[2]&0x03)<<12|(Rx_Data[3]<<4)|((Rx_Data[4]&0xF0)>>4);
    int y = (Rx_Data[4]&0x0F)<<10|(Rx_Data[5]<<2)|(Rx_Data[6]&0xC0)>>6;
    int z = (Rx_Data[6]&0x3F)<<8|Rx_Data[7];

    DM_imu->q[0] = uint_to_float(w,Quaternion_MIN,Quaternion_MAX,14);
    DM_imu->q[1] = uint_to_float(x,Quaternion_MIN,Quaternion_MAX,14);
    DM_imu->q[2] = uint_to_float(y,Quaternion_MIN,Quaternion_MAX,14);
    DM_imu->q[3] = uint_to_float(z,Quaternion_MIN,Quaternion_MAX,14);
}

void DM_imu_reve(DM_imu_t *DM_imu, uint8_t *Rx_Data)
{
    switch(Rx_Data[0])
    {
    case 1:
        IMU_UpdateAccel(DM_imu, Rx_Data);
        break;
    case 2:
        IMU_UpdateGyro(DM_imu, Rx_Data);
        break;
    case 3:
        IMU_UpdateEuler(DM_imu, Rx_Data);
        break;
    case 4:
        IMU_UpdateQuaternion(DM_imu, Rx_Data);
        break;
    }
}

void IMU_RequestData(uint16_t can_id,uint8_t reg)
{
    FDCAN_TxHeaderTypeDef tx_header;
    uint8_t cmd[4]={(uint8_t)can_id,(uint8_t)(can_id>>8),reg,0xCC};
    uint32_t returnBox;
    // tx_header.DLC=4;
    // tx_header.IDE=CAN_ID_STD;
    // tx_header.RTR=CAN_RTR_DATA;
    // tx_header.StdId=0x6FF;

    tx_header.Identifier = 0x6FF;                                //TX_ID
    tx_header.IdType = FDCAN_STANDARD_ID;                    //标准ID
    tx_header.TxFrameType = FDCAN_DATA_FRAME;               //数据帧
    tx_header.DataLength = 4;                          //字节长度
    tx_header.BitRateSwitch = FDCAN_BRS_OFF;                //关闭波特率切换
    tx_header.FDFormat = FDCAN_CLASSIC_CAN;                 //经典CAN
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;      //CAN发送错误指示
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;     //不储存发送事件
    tx_header.MessageMarker = 0;                            //消息标记0

    // if(HAL_CAN_GetTxMailboxesFreeLevel(&hcan2)>1)
    // {
    //     HAL_CAN_AddTxMessage(&hcan2,&tx_header,cmd,&returnBox);
    // }

    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &tx_header, cmd);
}