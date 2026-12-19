#include "dm_motor.h"
#include "mit_field.h"

#define DM_P_MIN -12.5f
#define DM_P_MAX 12.5f

#define DM_V_MIN -45.0f
#define DM_V_MAX 45.0f

#define DM_KP_MIN 0.0f
#define DM_KP_MAX 500.0f

#define DM_KD_MIN 0.0f
#define DM_KD_MAX 5.0f

#define DM_T_MIN -18.0f
#define DM_T_MAX 18.0f
static inline float dm_velocity_from_uint12(uint16_t code)
{
    /* A symmetric 12-bit range has no exact zero: the two central codes
   * decode to +/- half an LSB. Treat only those bins as stationary so
   * quantization does not inject a persistent joint-rate feedback bias.
   * Keep every other code, and any asymmetric range, unchanged.
   */
    if ((DM_V_MIN == -DM_V_MAX) && (code == 2047U || code == 2048U))
    {
        return 0.0f;
    }
    return uint_to_float(code, DM_V_MIN, DM_V_MAX, 12);
}

uint8_t dm_decode_feedback(const uint8_t *data, uint8_t len, dm_motor_measure_t *out)
{
    if (!data || len != 8 || !out)
        return 0;
    out->ID = data[0] & 0x0f;
    out->state = data[0] >> 4;
    out->p_int = (data[1] << 8) | data[2];
    out->v_int = (data[3] << 4) | (data[4] >> 4);
    out->t_int = ((data[4] & 0xf) << 8) | data[5];
    out->pos = uint_to_float(out->p_int, DM_P_MIN, DM_P_MAX, 16);
    const float pi = 3.14159265358979f;
    while (out->pos > pi)
        out->pos -= 2 * pi;
    while (out->pos < -pi)
        out->pos += 2 * pi;
    out->vel = dm_velocity_from_uint12((uint16_t)out->v_int);
    out->torque = uint_to_float(out->t_int, DM_T_MIN, DM_T_MAX, 12);
    out->mos_temperate = data[6];
    out->rotor_temperate = data[7];
    return 1;
}

uint8_t dm_mode_ack(uint16_t id, uint16_t first_feedback_id, const uint8_t *data, uint8_t len)
{
    return data && len == 8 && data[0] >= 1 && data[0] <= 4 &&
           (id == 0x7ff || id == first_feedback_id + data[0] - 1) &&
           data[1] == 0 && data[2] == 0x55 && data[3] == 0x0a &&
           (data[4] == DM_CONTROL_MIT || data[4] == DM_CONTROL_SPEED) &&
           data[5] == 0 && data[6] == 0 && data[7] == 0;
}

void dm_pack_mit(uint8_t out[8], float position, float speed, float kp, float kd, float torque)
{
    mit_pack(out, float_to_uint(position, DM_P_MIN, DM_P_MAX, 16),
             float_to_uint(speed, DM_V_MIN, DM_V_MAX, 12),
             float_to_uint(kp, DM_KP_MIN, DM_KP_MAX, 12),
             float_to_uint(kd, DM_KD_MIN, DM_KD_MAX, 12),
             float_to_uint(torque, DM_T_MIN, DM_T_MAX, 12));
}
