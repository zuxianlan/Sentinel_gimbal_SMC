

#include "ws2812.h"
#include "tim_callback.h"
#include "bsp_tim.h"
#include "CAN_receive.h"
#include "Key.h"
#include "menu.h"
#include "vision_task.h"
#include "CAN_comm.h"
#include "uart_send_task.h"
#include "vofa.h"

// uint8_t R = 1;
// uint8_t G = 1;
// uint8_t B = 1;
// uint8_t LED_Flow_mode = 1;

void Task1ms_TIM12_Callback()
{
    static int mod = 0;
    mod++;
    //CAN∑¢ÀÕ
    TIM_CAN_PeriodElapsedCallback();
    //UART_Send_feedback_update(&send_message);
    //Can_Control_Yaw_Data_Out_Put(&Can_Control_Yaw);
    //vofa_start(&send_message);
    // static int mod1 = 0;
    // mod1++;
    //
    // if(mod1 > 1000)
    // {
    //     Can_Control_Yaw_Data_Out_Put(&Can_Control_Yaw);
    //     mod1 = 0;
    // }

    // if(mod %2 == 0)
    // {
    //     IMU_RequestData(0x01, 0x03);
    // }
    // else
    // {
    //     IMU_RequestData(0x01, 0x02);
    // }

    //Key_feedback_update();

    // //LED…¡À∏
    // static int Led_mod = 0;
    // Led_mod++;
    // if(Led_mod == 10)
    // {
    //     Led_mod = 0;
    //     WS2812_Ctrl(R, G, B);
    //     if (R == 255)
    //     {
    //         LED_Flow_mode = 1;
    //     }
    //     else if (G == 255)
    //     {
    //         LED_Flow_mode = 2;
    //     }
    //     else if (B == 255)
    //     {
    //         LED_Flow_mode = 3;
    //     }
    //     switch (LED_Flow_mode)
    //     {
    //     case 1:
    //     {
    //         R--;
    //         G++;
    //         break;
    //     }
    //     case 2:
    //     {
    //         G--;
    //         B++;
    //         break;
    //     }
    //     case 3:
    //     {
    //         B--;
    //         R++;
    //         break;
    //     }
    //     }
    // }

}





