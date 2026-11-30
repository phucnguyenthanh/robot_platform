/**
 * @file rc_profiles.h
 * @brief Built-in robot-type profiles.
 *
 *  - rc_profile_joint_direct : per-joint control only (arms, any robot,
 *                              when kinematics are computed on the host/ROS 2 side)
 *  - rc_profile_diff_drive   : differential drive / skid-steer, takes (v, w)
 *  - rc_profile_legged       : legged robot with 3 DOF per leg (hexapod, quadruped),
 *                              takes foot coordinates, solves inverse kinematics itself
 */
#ifndef RC_PROFILES_H
#define RC_PROFILES_H

#include "rc_robot.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
extern const rc_profile_t rc_profile_joint_direct;

/* ------------------------------------------------------------------ */
/* Xe vi sai. PROFILE_CMD:                                              */
/*   cmd 1 TWIST: v:f32 (m/s), w:f32 (rad/s)                            */
/* ------------------------------------------------------------------ */
#define RC_DIFF_MAX_WHEELS_PER_SIDE 4
#define RC_DIFF_CMD_TWIST 1

typedef struct {
    uint8_t left[RC_DIFF_MAX_WHEELS_PER_SIDE];  /**< Joint indices of the left wheels */
    uint8_t n_left;
    uint8_t right[RC_DIFF_MAX_WHEELS_PER_SIDE]; /**< Joint indices of the right wheels */
    uint8_t n_right;
    float wheel_radius; /**< m */
    float track_width;  /**< m, distance between left and right wheel centres */
    float max_lin_vel;  /**< m/s */
    float max_ang_vel;  /**< rad/s */
} rc_diff_drive_cfg_t;

extern const rc_profile_t rc_profile_diff_drive;

/** Kinematics: (v, w) -> left/right wheel angular velocities (rad/s). */
void rc_diff_drive_kinematics(const rc_diff_drive_cfg_t *c, float v, float w,
                              float *wl, float *wr);

/* ------------------------------------------------------------------ */
/* Legged robot with 3 DOF per leg (coxa - femur - tibia). PROFILE_CMD: */
/*   cmd 1 FOOT_TARGETS: n:u8, n x (leg:u8, x:f32, y:f32, z:f32)  (m)   */
/*   Coordinates in the leg frame: origin at the coxa axis, x outward,  */
/*   y sideways, z up (z < 0 when the foot touches the ground).         */
/*   If any leg cannot reach its target, the WHOLE command is rejected (no motion). */
/* ------------------------------------------------------------------ */
#define RC_LEGGED_MAX_LEGS 8
#define RC_LEGGED_CMD_FOOT_TARGETS 1

typedef struct {
    uint8_t coxa, femur, tibia; /**< Joint indices */
    float coxa_len, femur_len, tibia_len; /**< m */
} rc_leg_cfg_t;

typedef struct {
    const rc_leg_cfg_t *legs;
    uint8_t num_legs;
} rc_legged_cfg_t;

extern const rc_profile_t rc_profile_legged;

/**
 * Inverse kinematics for one leg. Angles (rad): coxa about the z axis, femur positive when raised,
 * tibia is the angle relative to the femur (0 = fully extended, negative = folded down).
 */
rc_err_t rc_leg_ik(const rc_leg_cfg_t *leg, float x, float y, float z,
                   float *coxa, float *femur, float *tibia);

/** Forward kinematics (used for verification). */
void rc_leg_fk(const rc_leg_cfg_t *leg, float coxa, float femur, float tibia,
               float *x, float *y, float *z);

#ifdef __cplusplus
}
#endif

#endif /* RC_PROFILES_H */
