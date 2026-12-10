#include "menu.h"

void Menu_RunMainMenu(void)
{
	static struct Option_Class Menu_StartOptionList[] = {
		
		{"Chassis_Motor", Menu_RunChassisMenu},	    // 底盘电机
		{"Gimbal_Motor", Menu_RunGimbalMenu},	   	// 云台电机
		{"Shoot_Motor", Menu_RunShootMenu},  		// 发射电机
		{"Setting", Menu_RunSettingMenu}, 		    // 设置
        {" "},                                           // 标签
        {"0 ->> Offline"},
        {"1 ->> Online"},
		{".."}
		};
	Menu_RunMenu(Menu_StartOptionList);
}

void Menu_RunChassisMenu(void)
{
	static struct Option_Class Menu_ToolsOptionList[] = {
		{"<<<"},
		{"STEER_M_0 %d",NULL,&Motor_Status[3]},
        {"STEER_M_1 %d",NULL,&Motor_Status[4]},
        {"STEER_M_2 %d",NULL,&Motor_Status[5]},
        {"STEER_M_3 %d",NULL,&Motor_Status[6]},
		{"WHEEL_M_0 %d",NULL,&Motor_Status[7]},
        {"WHEEL_M_1 %d",NULL,&Motor_Status[8]},
        {"WHEEL_M_2 %d",NULL,&Motor_Status[9]},
        {"WHEEL_M_3 %d",NULL,&Motor_Status[10]},
		{".."}
	};
	LCD_Fill(0, 0, LCD_W, LCD_H, WHITE);
	Menu_RunMenu(Menu_ToolsOptionList);
}

void Menu_RunGimbalMenu(void)
{
	static struct Option_Class Menu_GamesOptionList[] ={
		{"<<<"},
        {"PITCH_M %d",NULL,&Motor_Status[0]},
        {"YAW_1ST %d",NULL,&Motor_Status[1]},
        {"YAW_2ND %d",NULL,&Motor_Status[2]},
        {".."}
    };
    LCD_Fill(0, 0, LCD_W, LCD_H, WHITE);
	Menu_RunMenu(Menu_GamesOptionList);
}

void Menu_RunShootMenu(void)
{
    static struct Option_Class Menu_GamesOptionList[] ={
            {"<<<"},
            {"FRICT_LEFT %d",NULL,&Motor_Status[11]},
            {"FRIC_RIGHT %d",NULL,&Motor_Status[12]},
            {"TRIGGER_MT %d",NULL,&Motor_Status[13]},
            {".."}
    };
    LCD_Fill(0, 0, LCD_W, LCD_H, WHITE);
    Menu_RunMenu(Menu_GamesOptionList);
}

/**********************************************************/
