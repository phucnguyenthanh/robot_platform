/**
 * @file profile_legged.c
 * @brief Legged robots with 3 DOF per leg: hexapod, quadruped, 8-legged robot...
 *
 * Leg plane (after the coxa rotation): the rr axis points outward, the z axis points up.
 *
 *        hip(femur)      knee(tibia)
 *   coxa ----o==========o
 *     L1          L2      \  L3
 *                          \
 *                           * foot
 */
#include <math.h>

#include "rc/rc_profiles.h"
#include "rc/rc_protocol.h"

#define IK_EPS 1e-6f

rc_err_t rc_leg_ik(const rc_leg_cfg_t *leg, float x, float y, float z,
                   float *coxa, float *femur, float *tibia)
{
    if (!leg || !coxa || !femur || !tibia || !isfinite(x) || !isfinite(y) || !isfinite(z)) {
        return RC_ERR_PARAM;
    }
    const float l2 = leg->femur_len;
    const float l3 = leg->tibia_len;

    float c = atan2f(y, x);
    float rr = sqrtf(x * x + y * y) - leg->coxa_len;
    float d2 = rr * rr + z * z;
    float d = sqrtf(d2);
    if (d > l2 + l3 - IK_EPS || d < fabsf(l2 - l3) + IK_EPS) {
        return RC_ERR_RANGE; /* out of reach */
    }
    float alpha = atan2f(z, rr);
    float beta = acosf(rc_clampf((l2 * l2 + d2 - l3 * l3) / (2.0f * l2 * d), -1.0f, 1.0f));
    float gamma = acosf(rc_clampf((l2 * l2 + l3 * l3 - d2) / (2.0f * l2 * l3), -1.0f, 1.0f));

    *coxa = c;
    *femur = alpha + beta;   /* knee points upward */
    *tibia = gamma - RC_PI;  /* 0 = fully extended, negative = folded down */
    return RC_OK;
}

void rc_leg_fk(const rc_leg_cfg_t *leg, float coxa, float femur, float tibia,
               float *x, float *y, float *z)
{
    float rr = leg->coxa_len + leg->femur_len * cosf(femur) + leg->tibia_len * cosf(femur + tibia);
    *z = leg->femur_len * sinf(femur) + leg->tibia_len * sinf(femur + tibia);
    *x = rr * cosf(coxa);
    *y = rr * sinf(coxa);
}

static const rc_legged_cfg_t *lg_cfg(const rc_robot_t *r)
{
    return (const rc_legged_cfg_t *)r->desc->profile_cfg;
}

static bool joint_ok(const rc_robot_t *r, uint8_t j)
{
    return j < r->desc->num_joints && r->desc->joints[j].mode == RC_MODE_POSITION;
}

static rc_err_t lg_init(rc_robot_t *r)
{
    const rc_legged_cfg_t *c = lg_cfg(r);
    if (!c || !c->legs || c->num_legs == 0 || c->num_legs > RC_LEGGED_MAX_LEGS) {
        return RC_ERR_PARAM;
    }
    for (uint8_t i = 0; i < c->num_legs; i++) {
        const rc_leg_cfg_t *l = &c->legs[i];
        if (!(l->coxa_len >= 0.0f) || !(l->femur_len > 0.0f) || !(l->tibia_len > 0.0f) ||
            !joint_ok(r, l->coxa) || !joint_ok(r, l->femur) || !joint_ok(r, l->tibia)) {
            return RC_ERR_PARAM;
        }
    }
    return RC_OK;
}

static rc_err_t lg_on_command(rc_robot_t *r, uint8_t cmd, const uint8_t *data, size_t len)
{
    const rc_legged_cfg_t *c = lg_cfg(r);
    if (cmd != RC_LEGGED_CMD_FOOT_TARGETS) {
        return RC_ERR_UNSUPPORTED;
    }
    rc_reader_t rd;
    rc_reader_init(&rd, data, len);
    uint8_t n = rc_r_u8(&rd);
    if (rd.err || n == 0 || n > c->num_legs || rc_r_remaining(&rd) != (size_t)n * 13u) {
        return RC_ERR_PARAM;
    }

    /* Solve IK for every leg first; apply only if all legs are valid */
    uint8_t legs[RC_LEGGED_MAX_LEGS];
    float ang[RC_LEGGED_MAX_LEGS][3];
    for (uint8_t i = 0; i < n; i++) {
        legs[i] = rc_r_u8(&rd);
        float x = rc_r_f32(&rd);
        float y = rc_r_f32(&rd);
        float z = rc_r_f32(&rd);
        if (legs[i] >= c->num_legs) {
            return RC_ERR_PARAM;
        }
        const rc_leg_cfg_t *l = &c->legs[legs[i]];
        rc_err_t err = rc_leg_ik(l, x, y, z, &ang[i][0], &ang[i][1], &ang[i][2]);
        if (err != RC_OK) {
            return err;
        }
        if (!rc_robot_joint_in_limits(r, l->coxa, ang[i][0]) ||
            !rc_robot_joint_in_limits(r, l->femur, ang[i][1]) ||
            !rc_robot_joint_in_limits(r, l->tibia, ang[i][2])) {
            return RC_ERR_RANGE;
        }
    }
    for (uint8_t i = 0; i < n; i++) {
        const rc_leg_cfg_t *l = &c->legs[legs[i]];
        (void)rc_robot_set_joint_target(r, l->coxa, RC_MODE_POSITION, ang[i][0]);
        (void)rc_robot_set_joint_target(r, l->femur, RC_MODE_POSITION, ang[i][1]);
        (void)rc_robot_set_joint_target(r, l->tibia, RC_MODE_POSITION, ang[i][2]);
    }
    return RC_OK;
}

const rc_profile_t rc_profile_legged = {
    .name = "legged",
    .init = lg_init,
    .on_command = lg_on_command,
    .update = NULL,  /* a gait could be added here, see README */
    .on_stop = NULL, /* the core already holds every joint in place */
};
