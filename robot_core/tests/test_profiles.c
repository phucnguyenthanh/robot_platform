/**
 * @file test_profiles.c
 * @brief TC-PRF-*: legged robot (IK) and differential drive profiles.
 */
#include <string.h>

#include "host_sim.h"
#include "tc.h"

static const rc_leg_cfg_t *leg0(void)
{
    return &((const rc_legged_cfg_t *)hexapod_desc.profile_cfg)->legs[0];
}

static void tc_prf_001(void)
{
    rc_leg_cfg_t leg = {0, 1, 2, 0.03f, 0.06f, 0.09f};
    int n = 0;
    for (float x = 0.04f; x <= 0.16f; x += 0.02f) {
        for (float y = -0.06f; y <= 0.06f; y += 0.03f) {
            for (float z = -0.12f; z <= 0.04f; z += 0.02f) {
                float c, f, t, fx, fy, fz;
                if (rc_leg_ik(&leg, x, y, z, &c, &f, &t) != RC_OK) {
                    continue;
                }
                rc_leg_fk(&leg, c, f, t, &fx, &fy, &fz);
                CHECK_NEAR(fx, x, 1e-4);
                CHECK_NEAR(fy, y, 1e-4);
                CHECK_NEAR(fz, z, 1e-4);
                CHECK(t <= 0.0f && t >= -RC_PI);
                n++;
            }
        }
    }
    printf("    %d IK/FK points\n", n);
    CHECK(n >= 50);
}

static void tc_prf_002(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
    float c, f, t;
    CHECK(rc_leg_ik(leg0(), 0.10f, 0.02f, -0.08f, &c, &f, &t) == RC_OK);
    CHECK(cmd_foot(0, 0.10f, 0.02f, -0.08f) == RC_OK);
    CHECK_NEAR(robot.joint[0].target, c, 1e-6);
    CHECK_NEAR(robot.joint[1].target, f, 1e-6);
    CHECK_NEAR(robot.joint[2].target, t, 1e-6);
    ticks(100);
    float x, y, z;
    rc_leg_fk(leg0(), robot.joint[0].state.position, robot.joint[1].state.position,
              robot.joint[2].state.position, &x, &y, &z);
    CHECK_NEAR(x, 0.10f, 1e-4);
    CHECK_NEAR(y, 0.02f, 1e-4);
    CHECK_NEAR(z, -0.08f, 1e-4);
    /* Right legs use the same leg frame: same target -> same joint angles */
    CHECK(cmd_foot(3, 0.10f, 0.02f, -0.08f) == RC_OK);
    CHECK_NEAR(robot.joint[9].target, c, 1e-6);
    CHECK_NEAR(robot.joint[11].target, t, 1e-6);
}

static void tc_prf_003(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
    float before[18];
    for (int j = 0; j < 18; j++) {
        before[j] = robot.joint[j].target;
    }
    CHECK(cmd_foot(0, 0.5f, 0.0f, 0.0f) == RC_ERR_RANGE); /* too far */
    CHECK(cmd_foot(9, 0.1f, 0.0f, -0.08f) == RC_ERR_PARAM);
    /* 2 legs: leg 0 valid, leg 1 unreachable => the whole command is rejected */
    uint8_t b[64];
    rc_writer_t w;
    begin(&w, b, sizeof b, RC_MSG_PROFILE_CMD);
    rc_w_u8(&w, RC_LEGGED_CMD_FOOT_TARGETS);
    rc_w_u8(&w, 2);
    rc_w_u8(&w, 0);
    rc_w_f32(&w, 0.10f);
    rc_w_f32(&w, 0.0f);
    rc_w_f32(&w, -0.08f);
    rc_w_u8(&w, 1);
    rc_w_f32(&w, 0.9f);
    rc_w_f32(&w, 0.0f);
    rc_w_f32(&w, 0.0f);
    CHECK(transact(&w) == RC_ERR_RANGE);
    for (int j = 0; j < 18; j++) {
        CHECK(robot.joint[j].target == before[j]);
    }
    begin(&w, b, sizeof b, RC_MSG_PROFILE_CMD);
    rc_w_u8(&w, RC_LEGGED_CMD_FOOT_TARGETS);
    rc_w_u8(&w, 0); /* n = 0 */
    CHECK(transact(&w) == RC_ERR_PARAM);
}

static void tc_prf_004(void)
{
    const rc_diff_drive_cfg_t *c = (const rc_diff_drive_cfg_t *)diffdrive_desc.profile_cfg;
    float wl, wr;
    rc_diff_drive_kinematics(c, 0.5f, 0.0f, &wl, &wr);
    CHECK_NEAR(wl, 0.5f / 0.033f, 1e-4);
    CHECK_NEAR(wr, 0.5f / 0.033f, 1e-4);
    rc_diff_drive_kinematics(c, 0.0f, 2.0f, &wl, &wr);
    CHECK_NEAR(wl, -2.0f * 0.08f / 0.033f, 1e-4);
    CHECK_NEAR(wr, 2.0f * 0.08f / 0.033f, 1e-4);

    dd_setup();
    CHECK(cmd_enable(true) == RC_OK);
    CHECK(cmd_twist(0.5f, 0.0f) == RC_OK);
    CHECK_NEAR(robot.joint[0].target, 0.5f / 0.033f, 1e-3);
    CHECK_NEAR(robot.joint[1].target, 0.5f / 0.033f, 1e-3);
    CHECK(cmd_twist(0.0f, 2.0f) == RC_OK);
    CHECK(robot.joint[0].target < 0.0f && robot.joint[1].target > 0.0f);
    CHECK_NEAR(robot.joint[0].target, -robot.joint[1].target, 1e-4);
    CHECK(cmd_twist(NAN, 0.0f) == RC_ERR_PARAM);
}

static void tc_prf_005(void)
{
    dd_setup();
    CHECK(cmd_enable(true) == RC_OK);
    CHECK(cmd_twist(0.8f, 4.0f) == RC_OK);
    float wl, wr;
    rc_diff_drive_kinematics((const rc_diff_drive_cfg_t *)diffdrive_desc.profile_cfg, 0.8f, 4.0f,
                             &wl, &wr);
    CHECK_NEAR(robot.joint[1].target, 28.0f, 1e-3); /* fastest wheel = joint max_vel */
    CHECK_NEAR(robot.joint[0].target / robot.joint[1].target, wl / wr, 1e-4);
    CHECK(cmd_twist(5.0f, 0.0f) == RC_OK); /* v clamped to max_lin_vel 0.8 */
    CHECK_NEAR(robot.joint[0].target, 0.8f / 0.033f, 1e-3);
    CHECK(cmd_twist(0.0f, -50.0f) == RC_OK); /* w clamped to -4 */
    CHECK_NEAR(robot.joint[1].target, -4.0f * 0.08f / 0.033f, 1e-3);
}

static void tc_prf_006(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
    float c, f, t;
    /* Geometrically reachable, but coxa = atan2(0.08, 0.05) ~ 1.01 rad > limit 0.8 */
    CHECK(rc_leg_ik(leg0(), 0.05f, 0.08f, -0.08f, &c, &f, &t) == RC_OK);
    CHECK(c > 0.8f);
    CHECK(cmd_foot(0, 0.05f, 0.08f, -0.08f) == RC_ERR_RANGE);
    CHECK(robot.joint[0].target == 0.0f);
}

static void tc_prf_007(void)
{
    rc_leg_cfg_t leg = {0, 1, 2, 0.03f, 0.06f, 0.09f};
    float c, f, t;
    CHECK(rc_leg_ik(&leg, NAN, 0.0f, 0.0f, &c, &f, &t) == RC_ERR_PARAM);
    CHECK(rc_leg_ik(&leg, 0.03f + 0.02f, 0.0f, 0.0f, &c, &f, &t) == RC_ERR_RANGE); /* too close: d < |l2-l3| */
    CHECK(rc_leg_ik(&leg, 0.03f + 0.15f, 0.0f, 0.0f, &c, &f, &t) == RC_ERR_RANGE); /* fully extended, exactly at the limit */
    CHECK(rc_leg_ik(NULL, 0.1f, 0.0f, 0.0f, &c, &f, &t) == RC_ERR_PARAM);
}

const tc_entry_t tc_profiles[] = {
    {"TC-PRF-001", "IK/FK round trip on a point grid, error <= 0.1 mm", tc_prf_001},
    {"TC-PRF-002", "FOOT_TARGETS: joint targets = IK, foot reaches the right spot", tc_prf_002},
    {"TC-PRF-003", "Atomic FOOT_TARGETS: one bad leg -> no leg changes", tc_prf_003},
    {"TC-PRF-004", "Differential drive: straight-line and spin-in-place kinematics", tc_prf_004},
    {"TC-PRF-005", "Differential drive: saturation keeps the wheel ratio, clamps v/w", tc_prf_005},
    {"TC-PRF-006", "IK valid but beyond joint limits -> RANGE", tc_prf_006},
    {"TC-PRF-007", "IK rejects NaN input, too close, too far", tc_prf_007},
};
const size_t tc_profiles_n = RC_ARRAY_LEN(tc_profiles);
