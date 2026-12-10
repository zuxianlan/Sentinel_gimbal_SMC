#include "Key.h"
#include "adc.h"
#include "dma.h"
struct 
{
	uint8_t Enter;	//确认键
	uint8_t Back;	//返回键
	uint8_t Up;		//上
	uint8_t Down;	//下
} Key;

// extern uint16_t adc_val[1];
uint8_t mod = 0;

/********************************************/

int8_t Key_Enter_Get(void)	//确认键
{
	if(Key.Enter)
	{
		Key.Enter = 0;
		return 1;
	}
	return 0;
}

int8_t Key_Back_Get(void)	//返回键
{
	if(Key.Back)
	{
		Key.Back = 0;
		return 1;
	}
	return 0;
}

int8_t Key_Up_Get(void)
{
	if(Key.Up)
	{
		Key.Up = 0;
		return 1;
	}
	return 0;
}

int8_t Key_Down_Get(void)
{
	if(Key.Down)
	{
		Key.Down = 0;
		return 1;
	}
	return 0;
}

void Key_Reset_All(void)	//清除所有按键标志位
{
	Key.Enter = 0;
	Key.Back = 0;
	Key.Up = 0;
	Key.Down = 0;
}

void Key_feedback_update(void)
{
	if (adc_val[0]>39000 && adc_val[0]<40000) //向上键
	{
		if(mod == 0)
		{
			Key.Up = 1;
			mod = 1;
		}
	}
	
	else if (adc_val[0]>52000 && adc_val[0]<53000) //向下键
	{
		if(mod == 0)
		{
			Key.Down = 1;
			mod = 1;
		}

		
	}
	
	else if (adc_val[0]>0 && adc_val[0]<100) //确定键
	{
		if(mod == 0)
		{
			Key.Enter = 1;
			mod = 1;
		}

		
	}
	else if (adc_val[0]>60000)		//松开
	{
		mod = 0;
	}
//	
//	if (EXTI_GetITStatus(EXTI_Line12) == SET) //返回键
//	{
//		int Delay = 200000; while(Delay--);
//	
//		Key.Back = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_12);
//		
//		EXTI_ClearITPendingBit(EXTI_Line12);
//	}
//	
//	if (EXTI_GetITStatus(EXTI_Line13) == SET) //返回键
//	{
//		int Delay = 200000; while(Delay--);

//		Key.Down = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_13);
//		
//		EXTI_ClearITPendingBit(EXTI_Line13);
//	}
//	
//	if (EXTI_GetITStatus(EXTI_Line15) == SET) //返回键
//	{
//		int Delay = 200000; while(Delay--);

//		Key.Up = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_15);
//		
//		EXTI_ClearITPendingBit(EXTI_Line15);
//	}
}



