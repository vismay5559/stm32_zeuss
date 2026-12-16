/*
 * Host test for robot_config.c - specifically the encoder conversion.
 *
 * The numbers in robot_config.h are placeholders and a test cannot say
 * anything about whether they match the robot. What it CAN pin down is the
 * conversion around them: spring deflection is a small signed quantity either
 * side of a mechanical zero, and the raw AS5047P count is an unsigned 0..2pi
 * angle that wraps. Getting that wrong puts a 6.28 rad step into the torque
 * the Pi computes, once per revolution, for any joint whose rest position
 * happens to sit near the wrap point.
 */

#include "robot_config.h"
#include "gait_ref.h"

#include <math.h>
#include <stdio.h>

static int s_fail;

#define CHECK(cond, fmt, ...)                                            \
    do {                                                                 \
        if (!(cond)) {                                                   \
            s_fail++;                                                    \
            printf("  FAIL  " fmt "\n", ##__VA_ARGS__);                  \
        }                                                                \
    } while (0)

#define COUNTS      16384
#define TWO_PI      6.28318531f
#define PI_F        3.14159265f
#define PER_COUNT   (TWO_PI / (float)COUNTS)

static void test_always_within_pi(void)
{
    printf("every raw count maps into -pi..+pi\n");

    for (int e = 0; e < NEXUS_NUM_ENCODERS; e++)
    {
        for (int raw = 0; raw < COUNTS; raw += 37)   /* 443 samples per encoder */
        {
            float d = robot_spring_deflection((uint8_t)e, (uint16_t)raw);

            if (!(d >= -PI_F - 1e-3f && d <= PI_F + 1e-3f))
            {
                s_fail++;
                printf("  FAIL  enc %d raw %d -> %f, outside +/-pi\n",
                       e, raw, (double)d);
                return;      /* one report is enough */
            }
        }
    }
}

/*
 * The thing the old code got wrong. Two counts either side of the zero must
 * differ by two counts' worth of angle - not by a full turn.
 */
static void test_continuous_across_the_zero(void)
{
    printf("deflection is continuous through the mechanical zero\n");

    for (int e = 0; e < NEXUS_NUM_ENCODERS; e++)
    {
        uint16_t zero = g_spring_enc[e].zero_counts;

        uint16_t just_below = (uint16_t)((zero + COUNTS - 1) % COUNTS);
        uint16_t just_above = (uint16_t)((zero + 1) % COUNTS);

        float below = robot_spring_deflection((uint8_t)e, just_below);
        float above = robot_spring_deflection((uint8_t)e, just_above);

        CHECK(fabsf(above - below) < (3.0f * PER_COUNT),
              "enc %d: one count either side of zero differ by %f rad "
              "(expected about %f) - the wrap is not being folded",
              e, (double)fabsf(above - below), (double)(2.0f * PER_COUNT));

        /* And they must straddle zero, in the direction the encoder's sign
           says: the right leg's magnets are mirrored (sign -1), so a count
           above zero is a NEGATIVE deflection there. */
        float sg = g_spring_enc[e].sign;
        CHECK(below * sg < 0.0f, "enc %d: one count below zero read %f with sign %+.0f",
              e, (double)below, (double)sg);
        CHECK(above * sg > 0.0f, "enc %d: one count above zero read %f with sign %+.0f",
              e, (double)above, (double)sg);
    }
}

static void test_zero_reads_zero(void)
{
    printf("the calibrated zero reads exactly zero deflection\n");

    for (int e = 0; e < NEXUS_NUM_ENCODERS; e++)
    {
        float d = robot_spring_deflection((uint8_t)e, g_spring_enc[e].zero_counts);

        CHECK(fabsf(d) < 1e-6f, "enc %d: zero count read %f", e, (double)d);
    }
}

static void test_half_turn_is_pi(void)
{
    printf("half a turn from zero is +/-pi, not 0 and not 2pi\n");

    for (int e = 0; e < NEXUS_NUM_ENCODERS; e++)
    {
        uint16_t half = (uint16_t)((g_spring_enc[e].zero_counts + COUNTS / 2) % COUNTS);
        float    d    = robot_spring_deflection((uint8_t)e, half);

        CHECK(fabsf(fabsf(d) - PI_F) < 1e-3f,
              "enc %d: half a turn read %f, expected +/-pi", e, (double)d);
    }
}

static void test_out_of_range_index(void)
{
    printf("an out-of-range encoder index reads zero rather than off the end\n");

    CHECK(robot_spring_deflection(NEXUS_NUM_ENCODERS, 1234u) == 0.0f,
          "out-of-range index did not return 0");
    CHECK(robot_spring_deflection(200u, 1234u) == 0.0f,
          "far out-of-range index did not return 0");
}

/*
 * Not a correctness test - a reminder. If someone sets the calibrated flag
 * without touching the numbers, this fails and says why.
 */
static void test_the_gearing_and_spring_tables_agree_with_each_other(void)
{
    printf("the gear ratios and the spring flags are mutually consistent\n");

    /*
     * These tables have to describe the same robot, and nothing in the
     * compiler notices if they stop. The failure is quiet and expensive: a
     * joint wrongly marked series-elastic gets its target pre-deflected by a
     * spring it does not have, and one wrongly marked rigid trails its
     * reference by the wind-up for the whole of stance.
     *
     * A series-elastic joint is exactly one with an AS5047P reading its
     * spring, so g_joint_is_sea and g_leg_springs are two views of one fact
     * and are checked against each other rather than both against a literal.
     */
    int sea = 0;

    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        CHECK(g_joint_gear[j] > 0.0f,
              "joint %d has gear ratio %.1f - a zero or negative ratio divides "
              "the torque feedforward into infinity", j, (double)g_joint_gear[j]);
        CHECK(g_joint_is_sea[j] == 0u || g_joint_is_sea[j] == 1u,
              "joint %d's series-elastic flag is %u, not 0 or 1",
              j, g_joint_is_sea[j]);
        sea += (g_joint_is_sea[j] != 0u);
    }

    CHECK(sea == NEXUS_NUM_ENCODERS,
          "%d joints are marked series-elastic but there are %d spring "
          "encoders - one spring is either unread or read twice",
          sea, NEXUS_NUM_ENCODERS);

    /* And they are the SAME joints: each leg's hip pitch and knee pitch. */
    const uint8_t want[4] = {
        NEXUS_J_L_HIP_PITCH, NEXUS_J_L_KNEE_PITCH,
        NEXUS_J_R_HIP_PITCH, NEXUS_J_R_KNEE_PITCH,
    };

    for (int i = 0; i < 4; i++)
    {
        CHECK(g_joint_is_sea[want[i]] != 0u,
              "joint %u carries a spring encoder but is not marked "
              "series-elastic, so its target is never pre-deflected", want[i]);
    }

    /*
     * The spring model has to be self-consistent too. K at the travel limit is
     * the most torque the spring can transmit before it is on its stop. If
     * that product came out BELOW the gait's demand the spring would bottom
     * out mid-stride and the pre-deflection would be clamping for real rather
     * than as a guard.
     */
    float max_torque = ROBOT_SPRING_K_NM_PER_RAD * ROBOT_SPRING_MAX_DEFLECTION_RAD;

    CHECK(max_torque > 20.0f,
          "the spring tops out at %.1f Nm (K %.1f x travel %.4f rad), which is "
          "less than the gait asks of it - check which of the two is wrong",
          (double)max_torque, (double)ROBOT_SPRING_K_NM_PER_RAD,
          (double)ROBOT_SPRING_MAX_DEFLECTION_RAD);
}

static void test_the_envelope_admits_everything_the_policy_may_ask(void)
{
    printf("the command envelope is wide enough for the gait plus a full residual\n");

    /*
     * THE FAILURE THIS CATCHES IS A HEALTHY ROBOT BEING STOPPED.
     *
     * safety.c refuses a target outside g_joint_limit, and counts repeated
     * refusals as a fault in themselves. So an envelope narrower than the
     * policy's own authority does not make the robot safer - it makes a
     * correctly working policy trip the board, once per stride, at the moment
     * the gait is furthest from zero.
     *
     * The envelope was derived from the gait table compiled into this build
     * plus act_scale. Those are two separate files, and a new gait row with a
     * larger reach would silently narrow the margin. This recomputes the reach
     * from g_gait_turns and checks the table still covers it.
     *
     * act_scale per joint class, from the policy bundle (rad):
     *     hip pitch, knee 0.25   hip roll 0.12   ankle 0.15
     */
    static const float act_scale_rad[ROBOT_LEG_MOTORS] = {
        [ROBOT_JOINT_HIP_PITCH] = 0.25f,
        [ROBOT_JOINT_HIP_ROLL]  = 0.12f,
        [ROBOT_JOINT_KNEE]      = 0.25f,
        [ROBOT_JOINT_ANKLE]     = 0.15f,
    };
    /* gait column per leg slot, same mapping app.c's build_reference uses */
    static const uint8_t col[ROBOT_LEG_MOTORS] = {
        [ROBOT_JOINT_HIP_PITCH] = GAIT_COL_HIP_PITCH,
        [ROBOT_JOINT_HIP_ROLL]  = GAIT_COL_HIP_ROLL,
        [ROBOT_JOINT_KNEE]      = GAIT_COL_KNEE,
        [ROBOT_JOINT_ANKLE]     = GAIT_COL_ANKLE,
    };

    const float tp = 6.28318530718f;

    for (int leg = 0; leg < 2; leg++)
    {
        for (int slot = 0; slot < ROBOT_LEG_MOTORS; slot++)
        {
            int j = g_leg_joints[leg][slot].act_index;
            int k = col[slot];

            float lo = g_gait_turns[0][k], hi = g_gait_turns[0][k];
            for (int i = 1; i < GAIT_SAMPLES; i++)
            {
                if (g_gait_turns[i][k] < lo) { lo = g_gait_turns[i][k]; }
                if (g_gait_turns[i][k] > hi) { hi = g_gait_turns[i][k]; }
            }

            /*
             * The gait is NOT symmetric about zero, and the left leg plays the
             * roll columns NEGATED - which swaps that joint's two ends over.
             * Collapsing this to a magnitude over-states the reach on the
             * narrow side and would demand an envelope wider than the policy
             * can use. Mirror it the way build_reference() does instead.
             */
            if ((leg == 0) && (slot == ROBOT_JOINT_HIP_ROLL))
            {
                float t = lo;
                lo = -hi;
                hi = -t;
            }

            /*
             * The policy's residual applies only to a table it runs on. The
             * hard-coded gait is walked with zero residual (the policy refuses
             * it), so there the margin required is a plain 3 deg - room for a
             * joint zeroed 1 deg out and tracking error, which is what would
             * otherwise reach the envelope - rather than a residual that can
             * never be sent. Added 2026-12-05: the 4 Dec hard-coded gait's
             * hip roll reaches 5.5 deg, which plus the policy's 6.9 deg would
             * pass 12.0 by 0.3 deg and fail a gait nothing can push there.
             */
#if GAIT_FOR_POLICY
            float res = act_scale_rad[slot] / tp;
#else
            float res = 3.0f / 360.0f;
            (void)act_scale_rad;
#endif
            float need_hi = hi + res;
            float need_lo = lo - res;

            /* Pre-deflection only ever lowers a target, so it widens the low
               side alone - and only on a series-elastic joint. */
            if (g_joint_is_sea[j])
            {
                need_lo -= ROBOT_SPRING_MAX_DEFLECTION_RAD / tp;
            }

            CHECK(g_joint_limit[j].max_turns >= need_hi,
                  "joint %d: envelope tops out at %+.4f turns but the gait "
                  "plus a full residual reaches %+.4f - a working policy "
                  "would be refused at the peak of every stride",
                  j, (double)g_joint_limit[j].max_turns, (double)need_hi);
            CHECK(g_joint_limit[j].min_turns <= need_lo,
                  "joint %d: envelope bottoms out at %+.4f turns but the gait "
                  "plus a full residual and the spring pre-deflection reaches "
                  "%+.4f", j, (double)g_joint_limit[j].min_turns,
                  (double)need_lo);

            /* And it is not the old +/-10 turn barn door either. A limit that
               cannot be reached is not a limit. */
            CHECK(g_joint_limit[j].max_turns < 1.0f &&
                  g_joint_limit[j].min_turns > -1.0f,
                  "joint %d's envelope is %+.4f .. %+.4f turns, which no gait "
                  "on this robot could approach - that is the loose placeholder "
                  "back again", j, (double)g_joint_limit[j].min_turns,
                  (double)g_joint_limit[j].max_turns);
        }
    }
}

static void test_calibration_flag_matches_the_data(void)
{
    printf("the calibrated flag is not set while the values are placeholders\n");

    if (!robot_config_is_calibrated())
    {
        printf("  note: robot_config.h is marked UNCALIBRATED, so the estimator\n"
               "        will report CONVERGING and never OK. That is correct\n"
               "        until the robot has been measured.\n");
        return;
    }

    int all_default = 1;

    for (int leg = 0; leg < 2; leg++)
    {
        for (int j = 0; j < ROBOT_LEG_MOTORS; j++)
        {
            if (g_leg_joints[leg][j].offset != 0.0f)
            {
                all_default = 0;
            }
        }
    }
    for (int e = 0; e < NEXUS_NUM_ENCODERS; e++)
    {
        if (g_spring_enc[e].zero_counts != 0u)
        {
            all_default = 0;
        }
    }

    CHECK(!all_default,
          "ROBOT_CONFIG_CALIBRATED is 1 but every joint offset and encoder "
          "zero is still at its placeholder value");
}

static void test_the_imu_mounting_is_one_rotation_written_twice(void)
{
    printf("IMU mounting: the matrix and the quaternion are the same rotation\n");

    /*
     * Since the re-mount of 2026-11-28 the chip points X to the robot's RIGHT,
     * Y FORWARD, Z up (measured, within 5 deg). Written down first, as what
     * each chip axis must become, so a wrong table fails here and not as a
     * robot that thinks forward is backward - which the previous table did.
     * 2026-12-14: on the new torso plate (12-04) the board sits ~24 deg rolled
     * about the forward axis (chip gravity standing straight went from
     * (-0.91, 0.74, 9.71) to (-4.43, -0.04, 9.38)), so 0.30 became 0.45 -
     * still far inside the 1-2 a swapped or reversed axis would be off by.
     */
    const float chip_axis[3][3] = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
    const float want[3][3]      = { { 0, -1, 0 }, { 1, 0, 0 }, { 0, 0, 1 } };
    const float *R = g_imu_mount_R;

    for (int a = 0; a < 3; a++)
    {
        for (int r = 0; r < 3; r++)
        {
            float got = R[3 * r] * chip_axis[a][0] + R[3 * r + 1] * chip_axis[a][1] +
                        R[3 * r + 2] * chip_axis[a][2];
            CHECK(fabsf(got - want[a][r]) < 0.45f,
                  "chip axis %d lands at robot component %d = %.3f, expected about %.0f",
                  a, r, (double)got, (double)want[a][r]);
        }
    }

    /* A proper rotation: orthonormal, determinant +1. */
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            float d = R[3 * i] * R[3 * j] + R[3 * i + 1] * R[3 * j + 1] + R[3 * i + 2] * R[3 * j + 2];
            CHECK(fabsf(d - (i == j ? 1.0f : 0.0f)) < 1e-5f, "mount R rows %d,%d dot %.6f", i, j, (double)d);
        }
    }

    /*
     * The point of the level correction: gravity as the chip measured it with
     * the robot standing straight on 2026-11-24 (chip axes, m/s^2) must come
     * out vertical in the robot's frame. Before it, this read 8.8 deg of roll.
     */
    /* The two positions the table was built from (2026-11-28): standing
       straight must read upright, and the robot tipped FORWARD on its flat
       feet must read as PITCH, nose down (+), and no roll at all. */
    const float g_chip[3] = { -3.3853f, 0.0029f, 9.4983f };   /* level, 2026-12-16 14:22 IST (zeus_20261216_141248.flt 566-598 s) */
    float g[3];
    for (int r = 0; r < 3; r++)
    {
        g[r] = R[3 * r] * g_chip[0] + R[3 * r + 1] * g_chip[1] + R[3 * r + 2] * g_chip[2];
    }
    float roll  = atan2f(g[1], g[2]) * 57.29578f;
    float pitch = atan2f(-g[0], sqrtf(g[1] * g[1] + g[2] * g[2])) * 57.29578f;
    CHECK(fabsf(roll - (+0.00f)) < 0.1f && fabsf(pitch - (+0.00f)) < 0.1f,
          "standing straight reads roll %.2f pitch %.2f deg, not what the level read (the CHECK)",
          (double)roll, (double)pitch);

    const float g_fwd[3] = { -0.7014f, -2.7238f, 9.4311f };    /* tipped forward, 2026-11-28 */
    for (int r = 0; r < 3; r++)
    {
        g[r] = R[3 * r] * g_fwd[0] + R[3 * r + 1] * g_fwd[1] + R[3 * r + 2] * g_fwd[2];
    }
    roll  = atan2f(g[1], g[2]) * 57.29578f;
    pitch = atan2f(-g[0], sqrtf(g[1] * g[1] + g[2] * g[2])) * 57.29578f;
    /* Built from these two positions, the table read this as pitch +16, roll
       0. Levelled against a level on the torso since (tools/imu_level.py,
       which writes the expected values below), it reads what that level
       implies instead: about 4 deg more pitch and 2.4 deg of roll. The two
       references disagree by that much; the next held measurement says which
       was right. The message gives the numbers, not a guess at them, so a
       re-levelling never leaves it stale.
       2026-12-14: the board sits ~20 deg differently on the new torso plate
       (12-04) - this tipped-forward vector is from the OLD mount, so its
       reading here only pins the table; the tip test on the robot is what
       proves the axes now. */
    CHECK(fabsf(roll - (-16.02f)) < 0.1f && fabsf(pitch - (+15.43f)) < 0.2f,
          "tipped forward reads roll %.2f pitch %.2f, not what the levelled table "
          "predicts (the values in this CHECK)", (double)roll, (double)pitch);

    /* The quaternion is R_chip_body = R^T. Its matrix must match entry for
       entry; one sign typed wrong in either is a 180-degree disagreement. */
    const float *q = g_imu_mount_q;
    float w = q[0], x = q[1], y = q[2], z = q[3];
    float Q[9] = {
        1 - 2 * (y * y + z * z), 2 * (x * y - w * z),     2 * (x * z + w * y),
        2 * (x * y + w * z),     1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
        2 * (x * z - w * y),     2 * (y * z + w * x),     1 - 2 * (x * x + y * y),
    };
    for (int r = 0; r < 3; r++)
    {
        for (int c = 0; c < 3; c++)
        {
            CHECK(fabsf(Q[3 * r + c] - R[3 * c + r]) < 1e-5f,
                  "mount quaternion entry (%d,%d) is %.4f, the matrix says %.4f",
                  r, c, (double)Q[3 * r + c], (double)R[3 * c + r]);
        }
    }
}

/*
 * POLICY MODE'S TABLES SAY WHAT THE POLICY'S MANIFEST SAYS.
 *
 * Written down here from zeus_control_interface/policy/lower_ankle_v1/
 * manifest.json, in the POLICY's own convention, and the sign map from
 * robot_config.h - so a table typed with a sign wrong, or a manifest that
 * moved, fails here instead of driving a leg the wrong way on the robot.
 *
 * A wrong sign is the expensive failure: the team's own default joint map had
 * three of eight joints reversed for this board.
 */
static void test_policy_mode_matches_its_manifest(void)
{
    printf("policy mode: standing pose, envelope and gains are the manifest's\n");

    const float d2t = 1.0f / 360.0f, r2t = 1.0f / 6.28318530718f;

    /* policy = sign * board, NEXUS_J_* order: every pitch joint flipped, the
       left hip roll flipped, the right hip roll not. */
    static const float sign[NEXUS_NUM_JOINTS] = { -1, -1, -1, -1, -1, +1, -1, -1 };
    /* manifest stand_qpos, rad, policy convention, per class:
       hip pitch, hip roll, knee, ankle */
    static const float stand[4] = { 0.2f, 0.0f, -0.4f, 0.2f };
    /* q_lo .. t_hi, deg, policy convention (the knee never commanded straighter
       than -0.05 rad) */
    static const float lo_deg[4] = { -45.0f, -45.0f, -100.0f, -25.0f };
    static const float hi_deg[4] = { +45.0f, +45.0f, -2.8648f, +25.0f };
    /* manifest pd.kp / pd.kd */
    static const float kp[4] = { 150.0f, 60.0f, 150.0f, 60.0f };
    static const float kd[4] = { 12.0f, 4.0f, 12.0f, 2.0f };

    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        int c = j % 4;
        const joint_limit_t *L = &g_policy_joint_limit[j];

        float want = sign[j] * stand[c] * r2t;
        CHECK(fabsf(g_policy_stand_turns[j] - want) < 1e-6f,
              "joint %d: standing pose %+.5f turns, the manifest's is %+.5f",
              j, (double)g_policy_stand_turns[j], (double)want);

        /* every target the policy can send, with a degree to spare */
        float a = sign[j] * lo_deg[c] * d2t, b = sign[j] * hi_deg[c] * d2t;
        float lo = (a < b) ? a : b, hi = (a < b) ? b : a;
        CHECK(L->min_turns <= lo - d2t && L->max_turns >= hi + d2t,
              "joint %d: policy envelope %+.4f .. %+.4f turns does not cover "
              "the policy's range %+.4f .. %+.4f with a degree to spare - the "
              "board would refuse a working policy and fault",
              j, (double)L->min_turns, (double)L->max_turns, (double)lo, (double)hi);

        /* the standing pose, and zero (BACK TO STANDING ramps there) */
        CHECK(L->min_turns < g_policy_stand_turns[j] && g_policy_stand_turns[j] < L->max_turns,
              "joint %d: the standing pose is outside policy mode's own envelope", j);
        CHECK(L->min_turns < 0.0f && 0.0f < L->max_turns,
              "joint %d: zero is outside the policy envelope - BACK TO STANDING "
              "would be refused in policy mode", j);

        /* and not a barn door: inside a third of a turn either way */
        CHECK(L->max_turns < 0.34f && L->min_turns > -0.34f,
              "joint %d: policy envelope %+.4f .. %+.4f is wider than any joint here",
              j, (double)L->min_turns, (double)L->max_turns);

        /* gains: pos = KP / KD, vel = KD 2pi / M, M = gear x encoder ratio */
        float M = g_joint_gear[j] * g_joint_enc_ratio[j];
        float pos = kp[c] / kd[c], vel = kd[c] * 6.28318530718f / M;
        /* Both ankles buzzed on the trained KD (2026-12-15: left at 25 Hz,
           right at 130 Hz once unloaded) and run vel_gain 0.037 -
           robot_config.c says why. Every other joint is the manifest's; a
           failure here is a gain that changed by accident. */
        if (j == NEXUS_J_L_ANKLE_PITCH || j == NEXUS_J_R_ANKLE_PITCH)
        {
            vel = 0.037f;
        }
        CHECK(fabsf(g_policy_gains[j].pos_gain - pos) < 1e-4f * pos,
              "joint %d: policy pos_gain %.5f, KP/KD is %.5f",
              j, (double)g_policy_gains[j].pos_gain, (double)pos);
        CHECK(fabsf(g_policy_gains[j].vel_gain - vel) < 1e-4f * vel,
              "joint %d: policy vel_gain %.6f, KD 2pi/M is %.6f",
              j, (double)g_policy_gains[j].vel_gain, (double)vel);
        CHECK(g_policy_gains[j].vel_int_gain == 0.0f,
              "joint %d: policy mode has an integrator; training had none", j);
    }

    /* The sole is flat standing: hip + knee + ankle = 0 on each leg. */
    for (int leg = 0; leg < 2; leg++)
    {
        int b = leg * 4;
        float sum = g_policy_stand_turns[b + 0] + g_policy_stand_turns[b + 2] +
                    g_policy_stand_turns[b + 3];
        CHECK(fabsf(sum) < 1e-6f, "leg %d: standing pose tilts the sole by %.2f deg",
              leg, (double)(sum * 360.0f));
    }
    CHECK(ROBOT_POLICY_CYCLE_S == 1.0f, "policy clock %.3f s; the manifest's is 1.0 s",
          (double)ROBOT_POLICY_CYCLE_S);
}

int main(void)
{
    printf("robot_config.c host tests\n-------------------------\n");

    test_always_within_pi();
    test_continuous_across_the_zero();
    test_zero_reads_zero();
    test_half_turn_is_pi();
    test_out_of_range_index();
    test_calibration_flag_matches_the_data();
    test_the_envelope_admits_everything_the_policy_may_ask();
    test_the_gearing_and_spring_tables_agree_with_each_other();
    test_the_imu_mounting_is_one_rotation_written_twice();
    test_policy_mode_matches_its_manifest();

    printf("-------------------------\n%s (%d failure%s)\n",
           s_fail ? "FAILED" : "PASSED", s_fail, s_fail == 1 ? "" : "s");

    return s_fail ? 1 : 0;
}
