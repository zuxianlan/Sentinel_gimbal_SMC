/**


  */

#include "cmsis_os.h"
#include "lcd.h"
#include "menu.h"


/**
  * @brief          led RGBÈÎÎñ
  * @param[in]      pvParameters: NULL
  * @retval         none
  */

void LCD_Task(void const * argument)
{
    while (1)
    {
        Menu_RunMainMenu();
        osDelay(1);
    }
}


