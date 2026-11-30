/**
 * @file profile_basic.c
 * @brief Profiles joint_direct (per-joint control only) and diff_drive (differential drive).
 */
#include <math.h>

#include "rc/rc_profiles.h"
#include "rc/rc_protocol.h"

/* ------------------------------------------------------------------ */
/* joint_direct: no high-level commands, the host sends JOINT_TARGETS directly */
/* ------------------------------------------------------------------ */
const rc_profile_t rc_profile_joint_direct = {
    .name = "joint_direct",
    .init = NULL,
    .on_command = NULL,
    .update = NULL,
    .on_stop = NULL,
};

/* ------------------------------------------------------------------ */
/* diff_drive                                                          */
/* ------------------------------------------------------------------ */
static const rc_diff_drive_cfg_t *dd_cfg(const rc_robot_t *r)
{
    return (const rc_diff_drive_cfg_t *)r->desc->profile_cfg;
}

static rc_err_t dd_check_side(const rc_robot_t *r, const uint8_t *idx, uint8_t n)
{
    if (n == 0 || n > RC_DIFF_MAX_WHEELS_PER_SIDE) {
        return RC_ERR_PARAM;
    }
    for (uint8_t i = 0; i < n; i++) {
        if (idx[i] >= r->desc->num_joints) {
            return RC_ERR_PARAM;
        }
        if (r->desc->joints[idx[i]].mode != RC_MODE_VELOCITY) {
            return RC_ERR_PARAM; /* wheel joints must be declared in VELOCITY mode */
        }
    }
    return RC_OK;
}

static rc_err_t dd_init(rc_robot_t *r)
{
    const rc_diff_drive_cfg_t *c = dd_cfg(r);
    if (!c || !(c->wheel_radius > 0.0f) || !(c->track_width > 0.0f) ||
        !(c->max_lin_vel > 0.0f) || !(c->max_ang_vel > 0.0f)) {
        return RC_ERR_PARAM;
    }
    rc_err_t err = dd_check_side(r, c->left, c->n_left);
    if (err == RC_OK) {
        err = dd_check_side(r, c->right, c->n_right);
    }
    return err;
}

void rc_diff_drive_kinematics(const rc_diff_drive_cfg_t *c, float v, float w, float *wl, float *wr)
{
    float half = 0.5f * c->track_width;
    *wl = (v - w * half) / c->wheel_radius;
    *wr = (v + w * half) / c->wheel_radius;
}

static void dd_set_wheels(rc_robot_t *r, float wl, float wr)
{
    const rc_diff_drive_cfg_t *c = dd_cfg(r);
    for (uint8_t i = 0; i < c->n_left; i++) {
        (void)rc_robot_set_joint_target(r, c->left[i], RC_MODE_VELOCITY, wl);
    }
    for (uint8_t i = 0; i < c->n_right; i++) {
        (void)rc_robot_set_joint_target(r, c->right[i], RC_MODE_VELOCITY, wr);
    }
}

static rc_err_t dd_on_command(rc_robot_t *r, uint8_t cmd, const uint8_t *data, size_t len)
{
    const rc_diff_drive_cfg_t *c = dd_cfg(r);
    if (cmd != RC_DIFF_CMD_TWIST) {
        return RC_ERR_UNSUPPORTED;
    }
    rc_reader_t rd;
    rc_reader_init(&rd, data, len);
    float v = rc_r_f32(&rd);
    float w = rc_r_f32(&rd);
    if (rd.err || rc_r_remaining(&rd) != 0 || !isfinite(v) || !isfinite(w)) {
        return RC_ERR_PARAM;
    }
    v = rc_clampf(v, -c->max_lin_vel, c->max_lin_vel);
    w = rc_clampf(w, -c->max_ang_vel, c->max_ang_vel);

    float wl, wr;
    rc_diff_drive_kinematics(c, v, w, &wl, &wr);

    /* If either wheel exceeds max_vel, scale BOTH down by the same ratio to keep the turn radius */
    float limit = INFINITY;
    for (uint8_t i = 0; i < c->n_left; i++) {
        limit = fminf(limit, r->desc->joints[c->left[i]].max_vel);
    }
    for (uint8_t i = 0; i < c->n_right; i++) {
        limit = fminf(limit, r->desc->joints[c->right[i]].max_vel);
    }
    float peak = fmaxf(rc_absf(wl), rc_absf(wr));
    if (peak > limit) {
        float k = limit / peak;
        wl *= k;
        wr *= k;
    }
    dd_set_wheels(r, wl, wr);
    return RC_OK;
}

static void dd_on_stop(rc_robot_t *r)
{
    dd_set_wheels(r, 0.0f, 0.0f);
}

const rc_profile_t rc_profile_diff_drive = {
    .name = "diff_drive",
    .init = dd_init,
    .on_command = dd_on_command,
    .update = NULL,
    .on_stop = dd_on_stop,
};
