/**
  ******************************************************************************
  * @file           : Transmission_link.c
  * @author         : Chen Haoran
  * @brief          : None
  * @attention      : None
  * @date           : 2026/3/10
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "Transmission_link.h"

#include <string.h>
/* Define --------------------------------------------------------------------*/

/* Enum ----------------------------------------------------------------------*/

/* Variable && Struct --------------------------------------------------------*/
uint8_t SOF = 0;
uint8_t control_rx_buf[2][RX_Control_User_add]; //ͼ����·˫������
uint8_t user_rx_buf[2][Edit_User_add]; //�Զ���˫������
uint8_t Transmission_rx_buf[REFREE_RX_LEN]; //ͼ����·��������
uint8_t Referee[REFREE_RX_LEN]; //����ϵͳ��������
uint8_t referee_tx_buffer[128];
VT13_RC_ctrl_t VT13_rc_ctrl;
VT13_RC_True_t VT13_ctrl;

/* Function Declaration ------------------------------------------------------*/
void Referee_Data_Process(uint16_t Length);

void Tranmission_Data_Process(uint16_t Length);

/* Function ------------------------------------------------------------------*/

void StateChange(bool input, bool* lastInput, bool* state)
{
    if (lastInput == NULL || state == NULL)
    {
        return;
    }

    if (input && !*lastInput)
    {
        // ��ⰴ������˲��
        *state = !*state; // �л�״̬
    }
    *lastInput = input; // �����ϴ�����
}

void process_key(Key_Pressed *key)
{
    int cur = key->key_state;
    int prev = key->prev_state;

    if (cur == 1)
    {
        if (prev == 0)
        {
            key->press_counter = 1;
            key->long_triggered = false;
        }
        else
        {
            key->press_counter++;
            if (key->press_counter >= LONG_PRESS_THRESHOLD && !key->long_triggered)
            {
                key->long_toggle_state = !key->long_toggle_state;
                key->long_triggered = true;
            }
        }
    }
    else
    {
        if (prev == 1)
        {
            if (!key->long_triggered)
            {
                key->short_toggle_state = !key->short_toggle_state;
            }
            key->press_counter = 0;
        }
    }

    key->prev_state = cur;


    // key->short_toggle_state = key->key_state;
    // key->long_toggle_state = key->key_state;
}

//����ϵͳ��غ���
void USER_USART1_RxHandler(UART_HandleTypeDef *huart, uint16_t Size)
{
    // ������·����
    // Referee_Data_Process(Size);

    // ͼ����·ͼ��ң��������
    Tranmission_Data_Process(Size);
}

void Transmission_Init(void) //����ϵͳ��ͼ����·���ڻ�������DMA����
{
    // HAL_UARTEx_ReceiveToIdle_DMA(&huart1, Referee, REFREE_RX_LEN);               //����ϵͳ��������
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, Transmission_rx_buf, REFREE_RX_LEN); //ͼ����·��������
}


void Referee_Data_Process(uint16_t Length)
{
    // ���ݴ�������
    Struct_Referee_UART_Data *tmp_buffer;

    for (int i = 0; i < Length;)
    {
        tmp_buffer = (Struct_Referee_UART_Data *) &refree_rx_buf[i];

        // δͨ��ͷУ��
        if (tmp_buffer->Frame_Header != 0xA5)
        {
            i++;
            continue;
        }
        // δͨ��CRC8У��, ˳һλ�����ж�
        if (Verify_CRC_8((uint8_t *) tmp_buffer, 4) != tmp_buffer->CRC_8)
        {
            i++;
            continue;
        }
        // δͨ��CRC16У��, �����ǰ�������ж�
        if (Verify_CRC_16((uint8_t *) tmp_buffer, 7 + tmp_buffer->Data_Length) != *(uint16_t *) (
                (uint32_t) tmp_buffer + 7 + tmp_buffer->Data_Length))
        {
            i += 9 + tmp_buffer->Data_Length;
            continue;
        }
        // ͨ��У�鵫֡������
        if (i + 7 + tmp_buffer->Data_Length + 2 > Length)
        {
            break;
        }

        switch (tmp_buffer->Referee_Command_ID)
        {
        case Referee_Command_ID_GAME_STATUS:
        {
            memcpy(&game_state, tmp_buffer->Data, sizeof(ext_game_state_t));
        }
        break;
        case Referee_Command_ID_GAME_RESULT:
        {
            memcpy(&game_result, tmp_buffer->Data, sizeof(ext_game_result_t));
        }
        break;
        case Referee_Command_ID_GAME_ROBOT_HP:
        {
            memcpy(&game_robot_HP, tmp_buffer->Data, sizeof(ext_game_robot_HP_t));
        }
        break;

        case Referee_Command_ID_EVENT_SELF_DATA:
        {
            memcpy(&event_data, tmp_buffer->Data, sizeof(ext_event_data_t));
        }
        break;
        case Referee_Command_ID_EVENT_SELF_REFEREE_WARNING:
        {
            memcpy(&referee_warning, tmp_buffer->Data, sizeof(ext_referee_warning_t));
        }
        break;
        case Referee_Command_ID_EVENT_SELF_DART_STATUS:
        {
            memcpy(&dart_info, tmp_buffer->Data, sizeof(ext_dart_info_t));
        }
        break;
        case Referee_Command_ID_ROBOT_STATUS:
        {
            memcpy(&robot_state, tmp_buffer->Data, sizeof(ext_robot_state_t));
        }
        break;
        case Referee_Command_ID_ROBOT_POWER_HEAT:
        {
            memcpy(&power_heat_data, tmp_buffer->Data, sizeof(ext_power_heat_data_t));
        }
        break;
        case Referee_Command_ID_ROBOT_POSITION:
        {
            memcpy(&robot_pos, tmp_buffer->Data, sizeof(ext_robot_pos_t));
        }
        break;
        case Referee_Command_ID_ROBOT_BUFF:
        {
            memcpy(&buff, tmp_buffer->Data, sizeof(ext_buff_t));
        }
        break;
        case Referee_Command_ID_ROBOT_DAMAGE:
        {
            memcpy(&hurt_data, tmp_buffer->Data, sizeof(ext_hurt_data_t));
        }
        break;
        case Referee_Command_ID_ROBOT_BOOSTER:
        {
            memcpy(&shoot_data, tmp_buffer->Data, sizeof(ext_shoot_data_t));
        }
        break;
        case Referee_Command_ID_ROBOT_REMAINING_AMMO:
        {
            memcpy(&projectile_allowance, tmp_buffer->Data, sizeof(ext_projectile_allowance_t));
        }
        break;
        case Referee_Command_ID_ROBOT_RFID:
        {
            memcpy(&rfid_status, tmp_buffer->Data, sizeof(ext_rfid_status_t));
        }
        break;
        case Referee_Command_ID_ROBOT_SENTRY_LOCATION:
        {
            memcpy(&groundRobotPosition, tmp_buffer->Data, sizeof(ground_robot_position_t));
        }
        break;
        case Referee_Command_ID_ROBOT_SENTRY_DECISION:
        {
            memcpy(&sentryInfo, tmp_buffer->Data, sizeof(sentry_info_t));
        }
        break;
        case Referee_Command_ID_INTERACTION:
        {
            memcpy(&robotInteractionData, tmp_buffer->Data, sizeof(robot_interaction_data_t));
        }
        break;
        case ROBOT_COMMAND_ID:
        {
            memcpy(&robot_command_t, tmp_buffer->Data, sizeof(ext_robot_command_t));
        }
        break;
        default:
        {
            break;
        }
        }

        //������ֱ������
        i += 7 + tmp_buffer->Data_Length + 2;
    }
}

void Sentry_Decision_Transmit(sentry_cmd_t *sentry_info, uint8_t *tx_buffer)
{
    Struct_Referee_UART_Data *tmp_buffer = (Struct_Referee_UART_Data *) tx_buffer;

    tmp_buffer->Frame_Header = 0xa5;
    tmp_buffer->Data_Length = sizeof(sentry_cmd_t) - 2;
    tmp_buffer->Sequence = SOF;
    tmp_buffer->CRC_8 = Verify_CRC_8((uint8_t *) tmp_buffer, 4);
    tmp_buffer->Referee_Command_ID = 0x0301;

    sentry_cmd_t *tmp_data = (sentry_cmd_t *) tmp_buffer->Data;
    tmp_data->Header = 0x0120;
    tmp_data->Sender = robot_state.robot_id;
    tmp_data->Receiver = Referee_Data_Robots_Server;

    tmp_data->Confirm_Respawn_Status = sentry_info->Confirm_Respawn_Status;
    tmp_data->Confirm_Exchange_Respawn_Status = sentry_info->Confirm_Exchange_Respawn_Status;
    tmp_data->Request_Exchange_Ammo_Number = sentry_info->Request_Exchange_Ammo_Number;
    tmp_data->Request_Exchange_Ammo_Time = sentry_info->Request_Exchange_Ammo_Time;
    tmp_data->Request_Exchange_HP_Time = sentry_info->Request_Exchange_HP_Time;

    tmp_data->CRC_16 = Verify_CRC_16((uint8_t *) tmp_buffer, 7 + tmp_buffer->Data_Length);

    HAL_UART_Transmit(&huart1, (uint8_t *) tmp_buffer, 7 + sizeof(sentry_cmd_t), 80);
    SOF++;
}

//ͼ����·���ݴ���
void Tranmission_Data_Process(uint16_t Length)
{
    for (int i = 0; i < Length;)
    {
        // ѭ����ȡ����

        // ��֤��һ����ͷ
        if (Transmission_rx_buf[i] == 0xA9 && (i + 1 < Length))
        {
            // ��֤�ڶ�����ͷ
            if (Transmission_rx_buf[i + 1] == 0x53)
            {
                // ȷ�����ݳ����㹻
                if (i + 21 > Length)
                {
                    break; //���ݲ���ȴ�����
                }

                // CRC16У��
                if (verify_CRC16_check_sum(&Transmission_rx_buf[i], 21))
                {
                    memcpy(&VT13_rc_ctrl, &Transmission_rx_buf[i], 21);
                    VT13_ctrl.ch_0 = ((float) VT13_rc_ctrl.ch_0 - 1024) / 660.0f;
                    VT13_ctrl.ch_1 = ((float) VT13_rc_ctrl.ch_1 - 1024) / 660.0f;
                    VT13_ctrl.ch_2 = ((float) VT13_rc_ctrl.ch_2 - 1024) / 660.0f;
                    VT13_ctrl.ch_3 = ((float) VT13_rc_ctrl.ch_3 - 1024) / 660.0f;
                    VT13_ctrl.wheel = -((float) VT13_rc_ctrl.wheel - 1024) / 660.0f;
                    VT13_ctrl.mouse_x = ((float) VT13_rc_ctrl.mouse_x) / 32768.0f;
                    VT13_ctrl.mouse_y = ((float) VT13_rc_ctrl.mouse_y) / 32768.0f;
                    VT13_ctrl.mouse_z = ((float) VT13_rc_ctrl.mouse_z) / 32768.0f;

                    VT13_ctrl.mode_sw = VT13_rc_ctrl.mode_sw;
                    VT13_ctrl.KEY[0].key_state = VT13_rc_ctrl.pause;
                    VT13_ctrl.KEY[1].key_state = VT13_rc_ctrl.fn_1;
                    VT13_ctrl.KEY[2].key_state = VT13_rc_ctrl.fn_2;
                    VT13_ctrl.KEY[3].key_state = VT13_rc_ctrl.trigger;
                    // VT13_ctrl.KEY[4].key_state = (VT13_rc_ctrl.key >> 8) & 1;
                    VT13_ctrl.KEY[4].key_state = (VT13_rc_ctrl.key & KEY_PRESSED_OFFSET_R);
                    VT13_ctrl.mouse_left = VT13_rc_ctrl.mouse_left;
                    VT13_ctrl.mouse_middle = VT13_rc_ctrl.mouse_middle;
                    VT13_ctrl.mouse_right = VT13_rc_ctrl.mouse_right;
                    VT13_ctrl.key = VT13_rc_ctrl.key;
                    StateChange(VT13_rc_ctrl.pause, &VT13_ctrl.KEY[0].prev_state, &VT13_ctrl.KEY[0].short_toggle_state);
                    StateChange(VT13_rc_ctrl.fn_1, &VT13_ctrl.KEY[1].prev_state, &VT13_ctrl.KEY[1].short_toggle_state);
                    StateChange(VT13_rc_ctrl.fn_2, &VT13_ctrl.KEY[2].prev_state, &VT13_ctrl.KEY[2].short_toggle_state);
                    StateChange(VT13_rc_ctrl.trigger, &VT13_ctrl.KEY[3].prev_state, &VT13_ctrl.KEY[3].short_toggle_state);
                    // StateChange(VT13_ctrl.KEY[4].key_state, &VT13_ctrl.KEY[4].prev_state, &VT13_ctrl.KEY[4].short_toggle_state);

                    // process_key(&VT13_ctrl.KEY[0]);
                    // process_key(&VT13_ctrl.KEY[1]);
                    // process_key(&VT13_ctrl.KEY[2]);
                    // process_key(&VT13_ctrl.KEY[3]);
                    process_key(&VT13_ctrl.KEY[4]);
                }
                i += 21;
                continue;
            }
        }
        else
        {
            i++;
            continue;
        }
    }
}

const VT13_RC_True_t *get_VT13_rc_control_point(void)
{
    return &VT13_ctrl;
}
