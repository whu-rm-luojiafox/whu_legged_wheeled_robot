#include "ht_motor.h"
#include "mit_field.h"

#define HT_P_MIN -95.5f // Radians
#define HT_P_MAX 95.5f
#define HT_V_MIN -45.0f // Rad/s
#define HT_V_MAX 45.0f
#define HT_KP_MIN 0.0f // N-m/rad
#define HT_KP_MAX 500.0f
#define HT_KD_MIN 0.0f // N-m/rad/s
#define HT_KD_MAX 5.0f
#define HT_T_MIN -18.0f
#define HT_T_MAX 18.0f

void ht_pack_torque(uint8_t out[8], float torque)
{
    if (torque < HT_T_MIN)
        torque = HT_T_MIN;
    if (torque > HT_T_MAX)
        torque = HT_T_MAX;
    mit_pack(out, float_to_uint(0, HT_P_MIN, HT_P_MAX, 16),
             float_to_uint(0, HT_V_MIN, HT_V_MAX, 12), 0, 0,
             float_to_uint(torque, HT_T_MIN, HT_T_MAX, 12));
}
