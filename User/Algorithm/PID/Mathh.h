

#ifndef MATHH_H
#define MATHH_H

#include "main.h"
#include "arm_math.h"
#include "float.h"

//m3508转化成底盘速度(m/s)的比例，
#define M3508_MOTOR_RPM_TO_VECTOR 0.000415809748903494517209f
#define CHASSIS_MOTOR_RPM_TO_VECTOR_SEN M3508_MOTOR_RPM_TO_VECTOR

// rpm换算到rad/s
#define RPM_TO_RADPS (2.0f * PI / 60.0f)
// deg换算到rad
#define DEG_TO_RAD (PI / 180.0f)
// 摄氏度换算到开氏度
#define CELSIUS_TO_KELVIN (273.15f)
// 圆周率PI
//#define PI (3.14159265358979323846f)

#define Math_Constrain(x, min, max) \
do {                            \
typeof(*(x)) _v = *(x);     \
typeof(_v) _min = (min);    \
typeof(_v) _max = (max);    \
if (_v < _min) _v = _min;   \
if (_v > _max) _v = _max;   \
*(x) = _v;                  \
} while(0)

typedef struct
{
    uint16_t max_len;    //max_len<2000
    uint16_t len;        //当前队列长度
    uint8_t data[2000];  //数据队列
    uint16_t head;       //队头头指针
    uint16_t tail;       //队尾尾指针
}myQueue_t;

// float Math_Constrain(float *x, float Min, float Max);
uint16_t Math_Endian_Reverse_16(void *Source, void *Destination);
float Math_Int_To_Float(int32_t x, int32_t Int_Min, int32_t Int_Max, float Float_Min, float Float_Max);
int32_t Math_Float_To_Int(float x, float Float_Min, float Float_Max, int32_t Int_Min, int32_t Int_Max);
float Float_Math_Abs(float x);
float Math_Sinc(float x);
float Math_Modulus_Normalization(float x, float modulus);
void Queue_input(myQueue_t *Queue, uint8_t Data);
uint8_t Queue_pop(myQueue_t *Queue);
void Queue_Init(myQueue_t *Queue, uint8_t max_len);

#endif
