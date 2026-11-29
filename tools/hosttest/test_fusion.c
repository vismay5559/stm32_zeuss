/*
 * Host test for fusion.c - the bridge between the sensors and the estimator.
 *
 * fusion.c, inekf.c, lie_group.c and zeus_kinematics.c touch no hardware at all:
 * they take structs in and produce a state estimate. That makes them the part
 * of this firmware most worth testing on a workstation, and until now the only
 * way to run a line of any of it was to flash a robot.
 *
 * These tests are about the RULES fusion.c enforces, not about whether the
 * filter's numbers are right - that needs recorded sensor traces and a
 * measured robot.
 */

#include "fusion.h"
#include "robot_config.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int s_fail;

#define CHECK(cond, fmt, ...)                                            \
    do {                                                                 \
        if (!(cond)) {                                                   \
            s_fail++;                                                    \
            printf("  FAIL  " fmt "\n", ##__VA_ARGS__);                  \
        }                                                                \
    } while (0)

/* ---- fixtures -------------------------------------------------------- */

static imu_sample_t    s_imu;
static act_telemetry_t s_act;
static float           s_spring[NEXUS_NUM_ENCODERS];
static uint8_t         s_spring_valid;
static uint32_t        s_now_us;

#define ALL_SWITCHES  ((uint8_t)(NEXUS_CONTACT_L_BIT | NEXUS_CONTACT_R_BIT))

static void fixtures_reset(void)
{
    memset(&s_imu, 0, sizeof(s_imu));
    memset(&s_act, 0, sizeof(s_act));
    memset(s_spring, 0, sizeof(s_spring));
    s_spring_valid = 0x0Fu;
    s_now_us = 0;

    s_imu.quat[0] = 1.0f;
    s_imu.accel[2] = 9.81f;     /* at rest: the accelerometer reads +g up */

    /* Every joint fresh and fault-free. */
    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        s_act.pos_age[j] = 0u;
    }
}

/* One 1 kHz tick. `inertial` says whether a new gyro+accel pair arrived. */
static void tick(uint8_t inertial, uint8_t contacts)
{
    s_now_us += 1000u;

    if (inertial)
    {
        s_imu.accel_seq++;
        s_imu.gyro_seq++;
        s_imu.seq++;
    }

    /* A joint this harness marks age 0 is one whose frame just arrived. */
    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        s_act.pos_new[j] = (uint8_t)(s_act.pos_age[j] == 0u);
    }

    fusion_tick(&s_imu, &s_act, s_spring, s_spring_valid, contacts, s_now_us);
}

static void age_all_joints(uint16_t by)
{
    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        s_act.pos_age[j] = by;
    }
}

/* ---- tests ----------------------------------------------------------- */

/*
 * The rotation vector runs at 100 Hz, independent of the gyro and
 * accelerometer at 400 Hz. Keying the prediction off the shared imu->seq
 * propagated on quaternion-only frames, integrating the same inertial sample
 * a second time over a fresh dt.
 */
static void test_quat_only_frames_do_not_propagate(void)
{
    printf("a quaternion-only IMU frame does not advance the estimate\n");

    fixtures_reset();
    fusion_init();

    /* Two real inertial samples, so the filter has a dt to work from. */
    s_imu.accel[0] = 2.0f;              /* a clear horizontal acceleration */
    tick(1, 0);
    tick(1, 0);

    nexus_state_t before;
    memset(&before, 0, sizeof(before));
    fusion_fill_state(&before);

    /* Now ten frames where ONLY the rotation vector updated. */
    for (int i = 0; i < 10; i++)
    {
        s_imu.quat_seq++;
        s_imu.seq++;                    /* the shared counter moves too */
        s_now_us += 1000u;
        fusion_tick(&s_imu, &s_act, s_spring, s_spring_valid, 0u, s_now_us);
    }

    nexus_state_t after;
    memset(&after, 0, sizeof(after));
    fusion_fill_state(&after);

    for (int i = 0; i < 3; i++)
    {
        CHECK(before.fused_vel[i] == after.fused_vel[i],
              "velocity[%d] moved from %f to %f on quaternion-only frames",
              i, (double)before.fused_vel[i], (double)after.fused_vel[i]);
    }
}

static void test_inertial_frames_do_propagate(void)
{
    printf("a real gyro+accel sample does advance the estimate\n");

    fixtures_reset();
    fusion_init();

    s_imu.accel[0] = 2.0f;
    tick(1, 0);
    tick(1, 0);

    nexus_state_t before;
    memset(&before, 0, sizeof(before));
    fusion_fill_state(&before);

    for (int i = 0; i < 10; i++)
    {
        tick(1, 0);
    }

    nexus_state_t after;
    memset(&after, 0, sizeof(after));
    fusion_fill_state(&after);

    CHECK(before.fused_vel[0] != after.fused_vel[0],
          "velocity did not move under a sustained 2 m/s^2 acceleration");
}

/* Moving a leg's drives must move that leg's foot. */
static void test_foot_follows_the_drives(void)
{
    printf("foot height follows the drives\n");

    fixtures_reset();
    fusion_init();
    tick(1, 0);

    nexus_state_t a;
    memset(&a, 0, sizeof(a));
    fusion_fill_state(&a);

    /* Bend every joint on the right leg by a quarter turn. */
    for (int j = NEXUS_J_R_HIP_PITCH; j <= NEXUS_J_R_ANKLE_PITCH; j++)
    {
        s_act.pos[j] = 0.25f;
    }
    tick(1, 0);

    nexus_state_t b;
    memset(&b, 0, sizeof(b));
    fusion_fill_state(&b);

    CHECK(a.foot_z[0] != b.foot_z[0],
          "right foot height did not change when its drives moved (%f -> %f)",
          (double)a.foot_z[0], (double)b.foot_z[0]);
}

/*
 * A leg whose drives have gone quiet must not produce a foot height at all.
 * It used to be reported as 0.0, which to a gait policy reads as "this foot is
 * exactly on the ground".
 */
static void test_stale_leg_reports_nan_not_zero(void)
{
    printf("a leg with stale telemetry reports NaN, not 0.0\n");

    fixtures_reset();
    fusion_init();
    tick(1, 0);

    nexus_state_t good;
    memset(&good, 0, sizeof(good));
    fusion_fill_state(&good);

    CHECK(good.fk_valid == 0x3u,
          "fk_valid = 0x%02X with fresh telemetry, expected both feet valid",
          good.fk_valid);
    CHECK(!isnan(good.foot_z[0]) && !isnan(good.foot_z[1]),
          "a valid foot height came out NaN");

    /* Both buses go quiet. */
    age_all_joints((uint16_t)(ACT_POS_STALE_TICKS + 1u));
    tick(1, 0);

    nexus_state_t stale;
    memset(&stale, 0, sizeof(stale));
    fusion_fill_state(&stale);

    CHECK(stale.fk_valid == 0u,
          "fk_valid = 0x%02X with stale telemetry, expected 0", stale.fk_valid);
    CHECK(isnan(stale.foot_z[0]) && isnan(stale.foot_z[1]),
          "stale foot heights read %f / %f, expected NaN",
          (double)stale.foot_z[0], (double)stale.foot_z[1]);
    CHECK(stale.foot_z[0] != 0.0f,
          "a stale foot height read exactly 0.0 - indistinguishable from "
          "a foot resting on the ground");
}

/* An axis reporting a fault is not reporting a trustworthy angle either. */
static void test_faulted_axis_invalidates_its_leg(void)
{
    printf("an axis in a fault state invalidates its leg\n");

    fixtures_reset();
    fusion_init();
    tick(1, 0);

    s_act.axis_error[g_leg_joints[1][ROBOT_JOINT_KNEE].act_index] = 0x20u;
    tick(1, 0);

    nexus_state_t st;
    memset(&st, 0, sizeof(st));
    fusion_fill_state(&st);

    CHECK((st.fk_valid & NEXUS_FK_RIGHT_VALID) == 0u,
          "right leg still valid with a faulted knee axis");
    CHECK((st.fk_valid & NEXUS_FK_LEFT_VALID) != 0u,
          "left leg was invalidated by a fault on the right");
}

/*
 * A drive reporting NaN - both ankle drives do after a reboot until they are
 * zeroed - must take only ITS leg out, exactly like a faulted axis. Measured on
 * the robot before this was checked: the NaN went into the leg's kinematics,
 * the filter's state went NaN, and the whole estimator reset itself every tick
 * - INVALID, with the other leg perfectly good and both feet on the ground.
 */
static void test_a_nan_drive_drops_its_leg_not_the_estimator(void)
{
    printf("a drive reporting NaN drops its leg; the estimator runs on the other\n");

    fixtures_reset();
    fusion_init();
    for (int i = 0; i < 1500; i++) { tick(1, 0x3u); }

    CHECK(fusion_status() != NEXUS_FUSION_INVALID,
          "the estimator did not start with both legs good (status %u)",
          (unsigned)fusion_status());

    s_act.pos[g_leg_joints[1][ROBOT_JOINT_ANKLE].act_index] = NAN;
    for (int i = 0; i < 500; i++) { tick(1, 0x3u); }

    nexus_state_t st;
    memset(&st, 0, sizeof(st));
    fusion_fill_state(&st);

    CHECK((st.fk_valid & NEXUS_FK_RIGHT_VALID) == 0u,
          "right leg still counted valid with its ankle reading NaN");
    CHECK((st.fk_valid & NEXUS_FK_LEFT_VALID) != 0u,
          "left leg was dropped over a NaN on the right");
    CHECK(fusion_status() != NEXUS_FUSION_INVALID,
          "one NaN ankle took the whole estimator to INVALID");
    CHECK(isfinite(st.pelvis_z) && isfinite(st.vel_hdg[0]),
          "height %f / velocity %f went non-finite", (double)st.pelvis_z,
          (double)st.vel_hdg[0]);
}

/*
 * A series-elastic joint's real angle is the motor side plus the spring. So a
 * knee whose drive reads 0.10 rad with 0.02 rad of spring wind-up must put the
 * foot exactly where a rigid knee at 0.12 rad would - not at 0.10 (springs
 * ignored) and not at 0.02 (spring read as the joint angle), which are the two
 * ways this has been wrong before.
 */
static float left_foot_z_after(float knee_drive_rad, float knee_spring_rad, uint8_t valid)
{
    fixtures_reset();
    fusion_init();

    s_act.pos[g_leg_joints[0][ROBOT_JOINT_KNEE].act_index] = knee_drive_rad / 6.28318531f;
    s_spring[g_leg_springs[0][ROBOT_SPRING_KNEE]] = knee_spring_rad;
    s_spring_valid = valid;
    tick(1, 0);

    nexus_state_t st;
    memset(&st, 0, sizeof(st));
    fusion_fill_state(&st);
    return st.foot_z[1];                    /* [1] = left */
}

static void test_spring_deflection_adds_to_the_drive(void)
{
    printf("a spring's deflection adds to its drive's angle\n");

    /* 0.02 rad is 1.15 deg, inside the spring's +/-1.7 deg of travel. It was
       0.05 rad, which the board now rejects as further than the spring can
       physically bend (ROBOT_SPRING_MAX_DEFLECTION_RAD) - so the test was
       feeding in a deflection this robot cannot produce, and the guard
       catching it is correct behaviour, not a regression. */
    float rigid   = left_foot_z_after(0.12f, 0.00f, 0x0Fu);
    float sprung  = left_foot_z_after(0.10f, 0.02f, 0x0Fu);
    float ignored = left_foot_z_after(0.10f, 0.00f, 0x0Fu);

    CHECK(fabsf(sprung - rigid) < 1e-5f,
          "drive 0.10 + spring 0.02 put the left foot at %f, a rigid 0.12 at %f",
          (double)sprung, (double)rigid);
    CHECK(fabsf(ignored - rigid) > 1e-4f,
          "setup: 0.05 rad of knee made no difference to the foot");
}

static void test_an_unreadable_spring_is_not_believed(void)
{
    printf("an invalid or impossible spring reading is not bent into the leg\n");

    float rigid = left_foot_z_after(0.10f, 0.00f, 0x0Fu);

    /* The encoder says 0.05 but its valid bit is clear. */
    uint8_t without_left_knee = (uint8_t)(0x0Fu & ~(1u << NEXUS_ENC_L_KNEE_PITCH));
    float invalid = left_foot_z_after(0.10f, 0.05f, without_left_knee);
    CHECK(fabsf(invalid - rigid) < 1e-5f,
          "an invalid spring reading still moved the foot (%f vs %f)",
          (double)invalid, (double)rigid);

    /* Valid, but a full radian: no spring winds up that far. This is what an
       unmeasured encoder zero looks like. */
    float impossible = left_foot_z_after(0.10f, 1.0f, 0x0Fu);
    CHECK(fabsf(impossible - rigid) < 1e-5f,
          "a 1 rad 'deflection' was bent into the leg (%f vs %f)",
          (double)impossible, (double)rigid);
}

/*
 * One leg's drives must not move the other leg's foot.
 *
 * This replaces a test that checked the bolted waist never moved. There is no
 * waist now - both hips bolt straight to the torso - and with all eight packet
 * indices being leg joints, that test had quietly become a loop whose body
 * never ran: it passed by describing a robot that no longer exists.
 *
 * What is still worth pinning down is the property it was really protecting:
 * each leg's kinematics read only that leg's drives. The two legs share a q
 * vector layout but not a q vector, and getting an index wrong there moves a
 * foot that nobody touched - which looks exactly like an estimator drifting
 * for no reason.
 */
static void test_one_legs_drives_do_not_move_the_other_foot(void)
{
    printf("one leg's drives never move the other leg's foot\n");

    fixtures_reset();
    fusion_init();
    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        s_act.pos[j] = 0.0f;
    }
    tick(1, 0);

    nexus_state_t before;
    memset(&before, 0, sizeof(before));
    fusion_fill_state(&before);

    /* Move every LEFT drive and nothing else. foot_z is [0] right, [1] left. */
    for (int j = NEXUS_J_L_HIP_PITCH; j <= NEXUS_J_L_ANKLE_PITCH; j++)
    {
        s_act.pos[j] = 0.25f;
    }
    tick(1, 0);

    nexus_state_t after;
    memset(&after, 0, sizeof(after));
    fusion_fill_state(&after);

    CHECK(after.foot_z[0] == before.foot_z[0],
          "moving the left leg moved the RIGHT foot (%f -> %f)",
          (double)before.foot_z[0], (double)after.foot_z[0]);
    CHECK(after.foot_z[1] != before.foot_z[1],
          "moving the left leg did not move the left foot at all (%f) - the "
          "test proves nothing if the drives are not reaching the kinematics",
          (double)after.foot_z[1]);
    CHECK(after.fk_valid == 0x3u,
          "fk_valid = 0x%02X: a leg went invalid on a plain joint move", after.fk_valid);
}

/* Each foot switch is its own contact point, keyed off its own bit. */
static void test_each_switch_is_its_own_contact(void)
{
    printf("each foot switch is its own contact point\n");

    fixtures_reset();
    fusion_init();

    tick(1, NEXUS_CONTACT_L_BIT);
    CHECK(fusion_num_contacts() == 1u, "left alone gave %u contacts", fusion_num_contacts());

    tick(1, ALL_SWITCHES);
    CHECK(fusion_num_contacts() == 2u, "both feet gave %u contacts", fusion_num_contacts());

    /*
     * The left foot lifts while the right stays down. There is no longer a
     * toe and a heel to lift separately, so what this pins down is that a
     * released switch actually drops its anchor - a contact left active under
     * a foot that is in the air drags the whole estimate with it.
     */
    tick(1, NEXUS_CONTACT_R_BIT);
    CHECK(fusion_num_contacts() == 1u, "right alone gave %u contacts", fusion_num_contacts());

    tick(1, 0u);
    CHECK(fusion_num_contacts() == 0u, "both feet up gave %u contacts", fusion_num_contacts());
}

/*
 * The whole point of the calibration gate: a filter can converge beautifully
 * onto geometry that does not match the robot, and the Pi cannot tell the
 * difference from the covariance alone.
 */
static void test_never_reports_ok_while_uncalibrated(void)
{
    printf("status never reaches OK while the robot is uncalibrated\n");

    fixtures_reset();
    fusion_init();

    /* Stand on both feet and run for well past the convergence hold time. */
    uint8_t both = (uint8_t)(ALL_SWITCHES);

    for (int i = 0; i < 3000; i++)
    {
        /* Refresh telemetry so the legs stay usable and each tick counts as a
           new measurement. */
        for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
        {
            s_act.pos_age[j] = 0u;
        }
        tick(1, both);
    }

    uint8_t st = fusion_status();

    if (robot_config_is_calibrated())
    {
        printf("  note: robot_config.h is marked calibrated, so OK is allowed\n");
        return;
    }

    CHECK(st != NEXUS_FUSION_OK,
          "reported FUSION_OK after %u converged ticks while robot_config.h "
          "still says the robot has not been measured",
          fusion_converged_ticks());
    CHECK(st == NEXUS_FUSION_CONVERGING,
          "expected CONVERGING, got %u", st);
}

/*
 * What a failure means on the robot: drives unpowered for a while, the filter
 * integrating the IMU alone, and then - with the legs back - carrying on from
 * millions of metres and a 100 degree roll (seen 2026-11-23) instead of
 * starting again. Or the opposite: a stance switch flickering for a few
 * hundred milliseconds mid-walk throwing the whole estimate away.
 */
static float speed(void)
{
    nexus_state_t st;
    memset(&st, 0, sizeof(st));
    fusion_fill_state(&st);
    return sqrtf(st.fused_vel[0] * st.fused_vel[0] + st.fused_vel[1] * st.fused_vel[1] +
                 st.fused_vel[2] * st.fused_vel[2]);
}

static void blackout_then_touchdown(int blackout_ticks, float *v_before, float *v_after,
                                    uint8_t *st_during)
{
    uint8_t both = (uint8_t)(ALL_SWITCHES);

    fixtures_reset();
    fusion_init();
    for (int i = 0; i < 500; i++) { age_all_joints(0); tick(1, both); }

    /* Legs gone (drives silent), and the accelerometer 1 m/s^2 off level:
       with nothing to correct it, the velocity estimate runs away at 1 m/s^2. */
    s_imu.accel[0] = 1.0f;
    for (int i = 0; i < blackout_ticks; i++) { age_all_joints(60000u); tick(1, both); }
    *st_during = fusion_status();
    *v_before  = speed();

    /* Legs back, at rest, both feet planted. */
    s_imu.accel[0] = 0.0f;
    age_all_joints(0);
    tick(1, both);
    *v_after = speed();
}

static void test_a_long_blackout_restarts_on_touchdown(void)
{
    printf("5 s with no contact: the next touchdown restarts the filter from rest\n");
    float before, after;
    uint8_t during;
    blackout_then_touchdown(5000, &before, &after, &during);

    CHECK(during == NEXUS_FUSION_INVALID, "status %u with no contact, expected INVALID", during);
    CHECK(before > 2.0f, "setup: only %.2f m/s of drift after 5 s at 1 m/s^2", (double)before);
    CHECK(after < 0.05f, "touchdown after a 5 s blackout kept %.2f m/s - it carried on from "
          "the dead-reckoned state instead of restarting", (double)after);

    for (int i = 0; i < 10; i++) { age_all_joints(0); tick(1, (uint8_t)ALL_SWITCHES); }
    CHECK(fusion_status() == NEXUS_FUSION_CONVERGING,
          "status %u after the restart, expected CONVERGING", fusion_status());
}

static void test_a_short_dropout_does_not_restart(void)
{
    printf("0.3 s with no contact: the estimate is kept, not thrown away\n");
    float before, after;
    uint8_t during;
    blackout_then_touchdown(300, &before, &after, &during);

    /* 0.3 s at 1 m/s^2: ~0.3 m/s, still there right at touchdown. */
    CHECK(before > 0.2f, "setup: only %.3f m/s of drift", (double)before);
    CHECK(after > 0.2f, "a 0.3 s dropout restarted the filter (%.3f -> %.3f m/s)",
          (double)before, (double)after);
}

static float yaw_now(void)
{
    nexus_state_t st;
    memset(&st, 0, sizeof(st));
    fusion_fill_state(&st);
    float w = st.quat[0], x = st.quat[1], y = st.quat[2], z = st.quat[3];
    return atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
}

static void stand_still(int ticks)
{
    for (int i = 0; i < ticks; i++) { age_all_joints(0); tick(1, (uint8_t)ALL_SWITCHES); }
}

/*
 * What a failure means on the robot: one garbled gyro sample out of the
 * IMU's checksum-less serial link (12.5 rad/s seen, standing still) taken as
 * real - a sudden turn the feet then fight, and the estimate jumps.
 */
static void test_a_single_garbled_imu_sample_is_ignored(void)
{
    printf("one garbled IMU sample (12.5 rad/s, standing still) does not turn the robot\n");
    fixtures_reset();
    fusion_init();
    stand_still(500);
    float before = yaw_now();
    uint32_t rej0 = fusion_imu_rejected();

    s_imu.gyro[2] = 12.5f;            /* the value seen on 2026-11-23 */
    age_all_joints(0);
    tick(1, (uint8_t)ALL_SWITCHES);
    s_imu.gyro[2] = 0.0f;
    stand_still(20);

    /* Taken as real, 12.5 rad/s for this harness's 1 ms is 0.0125 rad. */
    CHECK(fabsf(yaw_now() - before) < 0.001f,
          "a single garbled sample turned the estimate %.4f rad", (double)(yaw_now() - before));
    CHECK(fusion_imu_rejected() - rej0 == 1u, "%u samples rejected, expected exactly the one",
          fusion_imu_rejected() - rej0);
}

static void test_a_real_change_still_gets_through(void)
{
    printf("a real, sustained change in rotation rate is taken, one sample late\n");
    fixtures_reset();
    fusion_init();
    stand_still(500);
    float before = yaw_now();

    s_imu.gyro[2] = 0.6f;             /* a step above the threshold, and it stays */
    stand_still(100);
    s_imu.gyro[2] = 0.0f;

    /* 0.6 rad/s for 100 ms is 0.06 rad. The first sample is held one sample,
       then integrated over its own dt - late, not lost - so all of it counts. */
    float turned = yaw_now() - before;
    CHECK(fabsf(turned - 0.06f) < 0.001f, "turned %.4f rad, expected 0.060", (double)turned);
    CHECK(fusion_imu_rejected() == 0u, "%u samples of a real turn called glitches",
          fusion_imu_rejected());
}


static float vel_z_now(void)
{
    nexus_state_t st;
    memset(&st, 0, sizeof(st));
    fusion_fill_state(&st);
    return st.fused_vel[2];
}

/*
 * What a failure means on the robot: the estimator throws away real foot
 * strikes, and the velocity the policy walks on is wrong. The old filter held
 * any accelerometer step over 3 m/s^2 - 59% of samples in the first second of
 * every recorded walk - and the policy, fed that velocity in simulation, fell
 * after 1.9 s. A foot strike is jagged: it rings, sample to sample, by tens
 * of m/s^2. Every m/s^2 of it must reach the velocity.
 */
static void test_a_foot_strike_is_integrated_in_full(void)
{
    printf("a jagged foot strike on the accelerometer reaches the velocity, all of it\n");
    fixtures_reset();
    fusion_init();
    stand_still(500);

    /* No contact during the strike, so nothing but the IMU moves velocity. */
    for (int i = 0; i < 5; i++) { age_all_joints(0); tick(1, 0u); }
    float before = vel_z_now();

    static const float strike[] = { 20.0f, 5.0f, 25.0f, 8.0f, 18.0f, -6.0f, 12.0f };
    float sum = 0.0f;
    for (unsigned i = 0; i < sizeof(strike) / sizeof(strike[0]); i++)
    {
        s_imu.accel[2] = 9.81f + strike[i];
        sum += strike[i];
        age_all_joints(0);
        tick(1, 0u);
    }
    s_imu.accel[2] = 9.81f;
    age_all_joints(0);
    tick(1, 0u);

    /* 82 m/s^2 summed over 1 ms samples: 0.082 m/s up. */
    float dv = vel_z_now() - before, want = sum * 1e-3f;
    CHECK(fabsf(dv - want) < 0.002f, "the strike moved velocity %.4f m/s, expected %.4f",
          (double)dv, (double)want);
}

/*
 * What a failure means on the robot: a leg swinging through takes the torso's
 * rotation rate from 0 to 1.5 rad/s in a few samples, each step past the
 * glitch threshold. Called glitches, those samples are smoothed away and the
 * attitude the policy sees lags the real one.
 *
 * Measured on yaw because nothing but the gyro moves yaw: roll and pitch are
 * also pulled by the accelerometer and the legs, and half a second after
 * start, with the filter still carrying its 30 deg of initial doubt, that
 * pull is large enough to hide what the gyro integrated.
 *
 * The peak lasts three samples. A peak of ONE sample - up 0.5 and straight
 * back down - is exactly a glitch's shape and is smoothed as one; no test that
 * looks one sample ahead can do otherwise, and what it costs is bounded by the
 * leap times one sample (0.0005 rad here). Neither the recorded walks nor the
 * simulated one contain such a gyro peak.
 */
static void test_a_fast_real_rotation_is_not_a_glitch(void)
{
    printf("a fast real turn (0.5 rad/s per sample, past the threshold) is all taken\n");
    fixtures_reset();
    fusion_init();
    stand_still(500);
    float before = yaw_now();
    uint32_t rej0 = fusion_imu_rejected();

    static const float rate[] = { 0.5f, 1.0f, 1.5f, 1.5f, 1.5f, 1.0f, 0.5f };
    float sum = 0.0f;
    for (unsigned i = 0; i < sizeof(rate) / sizeof(rate[0]); i++)
    {
        s_imu.gyro[2] = rate[i];
        sum += rate[i];
        age_all_joints(0);
        tick(1, (uint8_t)ALL_SWITCHES);
    }
    s_imu.gyro[2] = 0.0f;
    stand_still(5);

    /* 7.5 rad/s summed over 1 ms samples: 0.0075 rad. */
    float turned = yaw_now() - before;
    CHECK(fabsf(turned - sum * 1e-3f) < 0.0002f, "turned %.5f rad, expected %.5f",
          (double)turned, (double)(sum * 1e-3f));
    CHECK(fusion_imu_rejected() - rej0 == 0u, "%u real samples called glitches",
          fusion_imu_rejected() - rej0);
}

/*
 * What a failure means on the robot: the 1 kHz loop overruns. A prediction
 * is most of the estimator's 0.41 ms; resolving a held sample yields two at
 * once, and running both in one tick is ~0.8 ms of estimator in a 1 ms loop -
 * on exactly the ticks after the torso's rotation changes fastest.
 *
 * Fed at the IMU's real cadence (a sample on 2 ticks in 5: 400 Hz) through a
 * glitch and a fast real turn, no tick may run two, and none may be lost.
 */
static void test_never_two_predictions_in_one_tick(void)
{
    printf("at 400 Hz, through a glitch and a fast turn: one prediction a tick at most\n");
    fixtures_reset();
    fusion_init();
    stand_still(500);
    float before = yaw_now();
    uint32_t rej0 = fusion_imu_rejected();

    /* gyro z per IMU sample; 9.5 is a glitch, the 0.5..1.5 ramp is real */
    static const float rate[] = { 0.0f, 9.5f, 0.0f, 0.0f, 0.5f, 1.0f, 1.5f, 1.5f, 1.5f,
                                  1.0f, 0.5f, 0.0f, 0.0f, 0.0f, 0.0f };
    static const uint8_t cadence[5] = { 1, 0, 1, 0, 0 };
    float want = 0.0f, last_us = 0.0f;
    unsigned k = 0;
    for (int t = 0; k < sizeof(rate) / sizeof(rate[0]); t++)
    {
        uint8_t sample = cadence[t % 5];
        if (sample)
        {
            s_imu.gyro[2] = rate[k];
            /* each sample counts over the interval that ends at it; the
               glitch counts as the midpoint of its neighbours, 0 */
            if (k > 0) { want += (rate[k] == 9.5f ? 0.0f : rate[k]) * ((float)(s_now_us + 1000u) - last_us) * 1e-6f; }
            last_us = (float)(s_now_us + 1000u);
            k++;
        }
        age_all_joints(0);
        tick(sample, (uint8_t)ALL_SWITCHES);
    }
    for (int t = 0; t < 5; t++) { age_all_joints(0); tick(0, (uint8_t)ALL_SWITCHES); }

    float turned = yaw_now() - before;
    CHECK(fusion_max_predicts_per_tick() == 1u, "a tick ran %u predictions",
          (unsigned)fusion_max_predicts_per_tick());
    CHECK(fabsf(turned - want) < 0.0002f, "turned %.5f rad, expected %.5f",
          (double)turned, (double)want);
    CHECK(fusion_imu_rejected() - rej0 == 1u, "%u glitches, expected the one",
          fusion_imu_rejected() - rej0);
}

/*
 * The board's view of a drive reporting every millisecond: its age always
 * reads 1 (aged at the start of the tick, before the read) but there is a new
 * frame every tick. Contact updates must run on that - when they keyed off
 * age == 0 instead, the estimate on the robot dead-reckoned to 3 m/s.
 */
static void test_contact_updates_run_on_new_frames_not_on_age_zero(void)
{
    printf("contact updates run on every new frame, even though its age reads 1\n");
    uint8_t both = (uint8_t)(ALL_SWITCHES);
    float v_new = 0.0f, v_none = 0.0f;

    for (int run = 0; run < 2; run++)
    {
        fixtures_reset();
        fusion_init();
        s_imu.accel[0] = 0.3f;       /* a constant error the contacts must hold */
        for (int i = 0; i < 5000; i++)
        {
            s_now_us += 1000u;
            s_imu.accel_seq++; s_imu.gyro_seq++; s_imu.seq++;
            for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
            {
                s_act.pos_age[j] = 1u;
                s_act.pos_new[j] = (uint8_t)(run == 0);
            }
            fusion_tick(&s_imu, &s_act, s_spring, s_spring_valid, both, s_now_us);
        }
        if (run == 0) { v_new = speed(); } else { v_none = speed(); }
    }
    /* Without updates, 0.3 m/s^2 for 5 s is ~1.5 m/s. With them, near zero. */
    CHECK(v_none > 1.0f, "setup: with no new frames the drift was only %.2f m/s", (double)v_none);
    CHECK(v_new < 0.05f, "a new frame every tick (age 1) still drifted to %.3f m/s - contact "
          "updates are keyed off something the board never sees", (double)v_new);
}

/* No NaN may ever reach the packet from a healthy run. */
static void test_no_nan_in_a_healthy_run(void)
{
    printf("a healthy run produces no NaN in the estimate\n");

    fixtures_reset();
    fusion_init();

    uint8_t both = (uint8_t)(ALL_SWITCHES);

    for (int i = 0; i < 1000; i++)
    {
        s_imu.gyro[2] = 0.1f;
        for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
        {
            s_act.pos_age[j] = 0u;
        }
        tick(1, both);
    }

    nexus_state_t st;
    memset(&st, 0, sizeof(st));
    fusion_fill_state(&st);

    CHECK(!isnan(st.pelvis_z), "pelvis_z is NaN");
    for (int i = 0; i < 3; i++)
    {
        CHECK(!isnan(st.fused_vel[i]), "fused_vel[%d] is NaN", i);
        CHECK(!isnan(st.vel_hdg[i]), "vel_hdg[%d] is NaN", i);
    }
    for (int i = 0; i < 4; i++)
    {
        CHECK(!isnan(st.quat[i]), "quat[%d] is NaN", i);
    }
}

int main(void)
{
    printf("fusion.c host tests\n-------------------\n");

    test_a_long_blackout_restarts_on_touchdown();
    test_a_single_garbled_imu_sample_is_ignored();
    test_contact_updates_run_on_new_frames_not_on_age_zero();
    test_a_real_change_still_gets_through();
    test_a_foot_strike_is_integrated_in_full();
    test_a_fast_real_rotation_is_not_a_glitch();
    test_never_two_predictions_in_one_tick();
    test_a_short_dropout_does_not_restart();
    test_quat_only_frames_do_not_propagate();
    test_inertial_frames_do_propagate();
    test_foot_follows_the_drives();
    test_stale_leg_reports_nan_not_zero();
    test_faulted_axis_invalidates_its_leg();
    test_a_nan_drive_drops_its_leg_not_the_estimator();
    test_spring_deflection_adds_to_the_drive();
    test_an_unreadable_spring_is_not_believed();
    test_one_legs_drives_do_not_move_the_other_foot();
    test_each_switch_is_its_own_contact();
    test_never_reports_ok_while_uncalibrated();
    test_no_nan_in_a_healthy_run();

    printf("-------------------\n%s (%d failure%s)\n",
           s_fail ? "FAILED" : "PASSED", s_fail, s_fail == 1 ? "" : "s");

    return s_fail ? 1 : 0;
}
