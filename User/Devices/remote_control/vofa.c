#include "vofa.h"
#include "usbd_cdc_if.h"
#include "usbd_core.h"
#include "usbd_cdc.h"
#include "math.h"
#include "usart.h"

#define MAX_BUFFER_SIZE 1024
uint8_t send_buf[MAX_BUFFER_SIZE];
uint16_t cnt = 0;

/**
***********************************************************************
* @brief:      vofa_start(void)
* @param:		   void
* @retval:     void
* @details:    �������ݸ���λ��
***********************************************************************
**/
void vofa_start(SEND_Message *send_message)
{
    // Call the function to store the data in the buffer
    vofa_send_data(0, send_message->v0);
    vofa_send_data(1, send_message->v1);
    vofa_send_data(2, send_message->v2);
    vofa_send_data(3, send_message->v3);
    vofa_send_data(4, send_message->v4);
    vofa_send_data(5, send_message->v5);
    vofa_send_data(6, send_message->v6);
    vofa_send_data(7, send_message->v7);
    vofa_send_data(8, send_message->v8);
    vofa_send_data(9, send_message->v9);
    vofa_send_data(10, send_message->v10);
    vofa_send_data(11, send_message->v11);
    vofa_send_data(12, send_message->v12);
    vofa_send_data(13, send_message->v13);
    vofa_send_data(14, send_message->v14);
    vofa_send_data(15, send_message->v15);

    // Call the function to send the frame tail
    vofa_sendframetail();
}

/**
***********************************************************************
* @brief:      vofa_transmit(uint8_t* buf, uint16_t len)
* @param:		void
* @retval:     void
* @details:    USB
***********************************************************************
**/
extern USBD_HandleTypeDef hUsbDeviceHS;

void vofa_transmit_USB(uint8_t* buf, uint16_t len)
{
    if (hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED && hUsbDeviceHS.pClassData != NULL)
    {
        CDC_Transmit_HS((uint8_t *)buf, len);
    }
}
/**
***********************************************************************
* @brief:      vofa_transmit(uint8_t* buf, uint16_t len)
* @param:		void
* @retval:     void
* @details:    USART
***********************************************************************
**/
void vofa_transmit_USART(uint8_t* buf, uint16_t len)
{
    HAL_UART_Transmit(&huart10, (uint8_t *)buf, len, 0xFFFF);
}
/**
***********************************************************************
* @brief:      vofa_send_data(float data)
* @param[in]:  num: ���ݱ�� data: ����
* @retval:     void
* @details:    ���������ݲ�ֳɵ��ֽ�
***********************************************************************
**/
void vofa_send_data(uint8_t num, float data)
{
    send_buf[cnt++] = byte0(data);
    send_buf[cnt++] = byte1(data);
    send_buf[cnt++] = byte2(data);
    send_buf[cnt++] = byte3(data);
}
/**
***********************************************************************
* @brief      vofa_sendframetail(void)
* @param      NULL
* @retval     void
* @details:   �����ݰ�����֡β
***********************************************************************
**/
void vofa_sendframetail(void)
{
    send_buf[cnt++] = 0x00;
    send_buf[cnt++] = 0x00;
    send_buf[cnt++] = 0x80;
    send_buf[cnt++] = 0x7f;

    /* �����ݺ�֡β������� */
     vofa_transmit_USB((uint8_t *)send_buf, cnt);
    //vofa_transmit_USART((uint8_t *)send_buf, cnt);
    cnt = 0;// ÿ�η�����֡β����Ҫ����
}













