#ifndef CHASSIS_COLLISION_CONFIG_H
#define CHASSIS_COLLISION_CONFIG_H

/* 碰撞退离的编译期参数。 */
/* Initial thresholds require restrained vehicle trials. The mass comes from
 * the existing model: body 12.01 + 2*leg 1.01 + 2*wheel .51 kg. */
#define COLLISION_MASS_KG 15.05f
#define COLLISION_PUSH_FORCE_N 18.0f
#define COLLISION_HIT_FORCE_N 35.0f
#define COLLISION_HIT_DELTA_V_M_S 0.04f
#define COLLISION_HIT_MIN_TIME_S 0.008f
#define COLLISION_RETREAT_SPEED_M_S 0.18f
#define COLLISION_RETREAT_DISTANCE_M 0.20f
#define COLLISION_RETREAT_TIMEOUT_S 1.8f
#define COLLISION_WHEEL_CURRENT_PER_NM 2598.20f

#endif
