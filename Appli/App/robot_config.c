#include "robot_config.h"

#include <math.h>

/*
 * Which telemetry index feeds each FK slot. The indices are the NEXUS_J_*
 * joint map in link_proto.h - node 1 hip_pitch, node 2 hip_roll, node 3 knee,
 * node 4 ankle, left leg on bus 0 and right on bus 1. Node 5 on each bus would
 * be a waist joint; this build has none.
 *
 * Every sign here is +1, and that is NOT "not measured": the drives' own
 * directions are corrected once, at the CAN boundary, by g_joint_dir below,
 * so act->pos is already in the URDF's convention by the time it gets here.
 * A -1 here would undo that correction for the estimator alone.
 *
 * Offsets are 0 because the drives are zeroed in the URDF's zero pose. Hip
 * pitch, hip roll and knee are non-backdrivable (47:1, 26:1, 47:1) with the
 * encoder on the output, so that zero survives a power cycle. The ankle is
 * 15:1 and backdrivable, so its zero is NOT yet trustworthy - still open.
 */
const joint_src_t g_leg_joints[2][ROBOT_LEG_MOTORS] = {
    /* --- left leg, bus 0 --- */
    {
        /* hip_pitch   */ { NEXUS_J_L_HIP_PITCH,   1.0f, 0.0f },   /* node 1 */
        /* hip_roll    */ { NEXUS_J_L_HIP_ROLL,    1.0f, 0.0f },   /* node 2 */
        /* knee_pitch  */ { NEXUS_J_L_KNEE_PITCH,  1.0f, 0.0f },   /* node 3 */
        /* ankle_pitch */ { NEXUS_J_L_ANKLE_PITCH, 1.0f, 0.0f },   /* node 4 */
    },
    /* --- right leg, bus 1 --- */
    {
        /* hip_pitch   */ { NEXUS_J_R_HIP_PITCH,   1.0f, 0.0f },   /* node 1 */
        /* hip_roll    */ { NEXUS_J_R_HIP_ROLL,    1.0f, 0.0f },   /* node 2 */
        /* knee_pitch  */ { NEXUS_J_R_KNEE_PITCH,  1.0f, 0.0f },   /* node 3 */
        /* ankle_pitch */ { NEXUS_J_R_ANKLE_PITCH, 1.0f, 0.0f },   /* node 4 */
    },
};

/*
 * Starting gains, per joint, in the NEXUS_J_* order. Hip pitch and knee carry
 * the bench leg's tuned numbers; hip roll has never been tuned and starts
 * where hip pitch did.
 *
 * GEAR RATIOS, confirmed on the assembled robot 2026-10-31:
 *
 *     hip pitch, knee pitch   47:1   encoder on the load (output)
 *     hip roll                26:1   encoder on the load (confirmed 2026-11-22)
 *     ankle pitch             15:1   load side on the RIGHT, MOTOR (commutation) on the
 *                                LEFT - see g_joint_enc_ratio (2026-11-22)
 *
 * The ankle read 9:1 here and in docs/ODRIVE_COMMANDS.md until that date, from
 * the first bench leg. It is 15:1. Anything scaled by the old 9 travels 9/15 =
 * 0.6 of what it was asked for, which looks exactly like a gain that needs
 * turning up. The other live copy of this number is s_cmd_scale[] in
 * test_leg_can.c, which still reads 9.0f.
 *
 * WHICH SHAFT EACH NUMBER REFERS TO is the open question, and it decides
 * whether these gains are right or out by a factor of the ratio squared:
 *
 *   - the ODrive's position and velocity are turns of whatever shaft THAT
 *     drive's encoder sits on, which is not the same shaft on every joint;
 *   - its torque is always MOTOR torque;
 *   - so pos_gain = KP/KD whichever shaft it is - a ratio of encoder units, so
 *     the gearbox cancels - while vel_gain is KD*2pi/N on a load-side encoder
 *     and KD*2pi/N^2 on a motor-side one.
 *
 * Note that robot_config.h above states every drive reports output-shaft
 * position with the ratio already applied, which contradicts the MOTOR entry
 * for the ankle. The drives themselves are the authority; settle it before
 * typing a tuned table in. Hang a known mass on a known lever arm and compare
 * the drive's reported torque with m*g*r.
 */
/*
 * THE POLICY'S GAINS, 2026-11-22.
 *
 * z1_softland_tol05 was trained with every joint as a pure PD on the gearbox
 * output, no integrator (zeus_env.py, manifest KP/KD):
 *
 *     hip pitch, knee   KP 150 Nm/rad   KD 12  Nm s/rad
 *     hip roll          KP  60          KD  4
 *     ankle             KP  30          KD  1.2
 *
 * The ODrive's cascade (pos_gain into vel_gain, torque in MOTOR Nm) is that
 * PD exactly when, ignoring the integrator,
 *
 *     KP = M vel_gain pos_gain / 2pi      KD = M vel_gain / 2pi
 *
 * with M the gear ratio N for a load-side encoder and N^2 for a motor-side
 * one (the left ankle, g_joint_enc_ratio). So pos_gain = KP/KD and
 * vel_gain = KD 2pi / M, and vel_integrator_gain = 0 because training had
 * none. The bench values these replace (30 / 10 / 50 on hips and knees,
 * 17 / 0.3 / 1.5 on ankles) were 6-15x stiffer than anything the policy saw.
 *
 * Assumes each drive's torque is what it is told (torque constant right).
 * Check by hanging a known mass on a known lever and comparing the drive's
 * torque estimate with m g r.
 *
 * KNOWN RISK: with no integrator, friction leaves a steady error of
 * friction / KP - about 2 deg per Nm on an ankle. The builder has seen the
 * hip rolls and ankles stall without one on the bench. First run in the air;
 * if tracking error on those joints sits above a couple of degrees, give
 * THOSE joints a small integrator rather than stiffening everything.
 */
const drive_gains_t g_drive_gains[NEXUS_NUM_JOINTS] = {
    /*                   pos_gain  vel_gain   vel_int     KP / KD out   */
    /* L hip_pitch   */ { 12.5f,  1.60420f,   0.0f },  /* 150 / 12, N 47     */
    /* L hip_roll    */ { 15.0f,  0.96664f,   0.0f },  /*  60 / 4,  N 26     */
    /* L knee_pitch  */ { 12.5f,  1.60420f,   0.0f },  /* 150 / 12, N 47     */
    /* L ankle_pitch */ { 25.0f,  0.032591f,  0.0f },  /*  30 / 1.2, N^2 231.34 (15.21) */
    /* R hip_pitch   */ { 12.5f,  1.60420f,   0.0f },  /* 150 / 12, N 47     */
    /* R hip_roll    */ { 15.0f,  0.037179f,  0.0f },  /*  60 / 4,  N^2 676 - MOTOR encoder since 12-14 */
    /* R knee_pitch  */ { 12.5f,  1.60420f,   0.0f },  /* 150 / 12, N 47     */
    /* R ankle_pitch */ { 25.0f,  0.032591f,  0.0f },  /*  30 / 1.2, N^2 231.34 (15.21) */
};

/*
 * Friction feed-forward (robot_config.h). From the first ground walk,
 * 2026-11-23 (zeus_20261123_234848.flt, 998.8-1002.8 s), a least-squares fit
 * of drive torque x gear against sign(velocity) while moving:
 *
 *                 measured Coulomb    used    ~fraction
 *   hip pitch     15.5 L / 15.7 R      9.0      58%
 *   knee          10.9 L /  4.2 R      4.0      37% of L - R fit is load-confounded
 *   hip roll       2.2 L /  4.1 R      1.5      68% of L
 *   ankle          0.8 / -0.3          0        within noise
 *
 * Under on purpose (app.c). If hips still stall short with this, raise hip
 * pitch in steps of 2 Nm and watch for a joint that moves on its own.
 */
/*
 * OFF since 2026-11-25 - back to the first ground walk's configuration. The
 * robot walked 4 s on 2026-11-23 without it, and not past 1-3 s since several
 * changes went in together; they come back one at a time, each tested on its
 * own. The values to restore are 9 / 1.5 / 4 / 0 (hip pitch, hip roll, knee,
 * ankle), per the table above.
 */
const float g_friction_ff_nm[NEXUS_NUM_JOINTS] = {
    /* L hip_pitch */ 0.0f, /* L hip_roll */ 0.0f, /* L knee */ 0.0f, /* L ankle */ 0.0f,
    /* R hip_pitch */ 0.0f, /* R hip_roll */ 0.0f, /* R knee */ 0.0f, /* R ankle */ 0.0f,
};

const uint8_t g_leg_springs[2][2] = {
    { NEXUS_ENC_L_HIP_PITCH, NEXUS_ENC_L_KNEE_PITCH },
    { NEXUS_ENC_R_HIP_PITCH, NEXUS_ENC_R_KNEE_PITCH },
};

/*
 * Gear ratio per joint. 47:1 hip pitch and knee, 26:1 hip roll, 15.21:1 ankle
 * (15 until 2026-12-14, when the builder gave the exact ratio) -
 * confirmed on the assembled robot, and the same values the policy trained
 * against (zeus_model.py: N_SEA, N_ROLL, N_ANK = 47, 26, 15).
 *
 * The ankle read 9:1 in this repo until 2026-10-31, from the first bench leg.
 * test_leg_can.c's s_cmd_scale[] is the other live copy of this number.
 */
/*
 * Drive direction against the URDF, measured 2026-11-21 by hand on the
 * assembled robot. See robot_config.h for the convention.
 *
 *   left  hip pitch  count rises as the leg swings back       +1
 *   left  hip roll   count rises as the foot moves outward    +1 (= robot left)
 *   left  knee       count rises as the shin swings back      +1
 *   right hip pitch  count rises as the leg swings FORWARD    -1
 *   right hip roll   count rises as the foot moves inward     +1 (= robot left)
 *   right knee       count rises as the shin swings back      +1
 *   left  ankle      count rises as the toes go down          +1
 *   right ankle      count rises as the toes go UP            -1  (2026-11-26)
 *
 * The right ankle was +1 until 2026-11-26. That was measured on its LOAD-side
 * encoder; the drive moved to its commutation encoder the same day and the
 * direction was never re-measured, as this comment warned. It counts the
 * other way through the box. On the robot, both feet flat, ankles backdriven
 * by hand - where both ankles must turn the same way:
 *   - rocked fore and aft: left -13.5, right +13.8 deg at the same instant;
 *   - tipped FORWARD and held: left -28.8 (toes up against the shin, which
 *     leaning forward on planted feet must give; toes-down is + in the URDF),
 *     right +28.5.
 * So every walk from 2026-11-22 to 2026-11-26 drove the right ankle as the
 * mirror of what the policy asked - toes up for down - and its reading was
 * mirrored to match, so nothing on the Pi could tell.
 */
const float g_joint_dir[NEXUS_NUM_JOINTS] = {
    /* L hip_pitch   */ +1.0f,
    /* L hip_roll    */ +1.0f,
    /* L knee_pitch  */ +1.0f,
    /* L ankle_pitch */ +1.0f,
    /* R hip_pitch   */ -1.0f,
    /* R hip_roll    */ +1.0f,
    /* R knee_pitch  */ +1.0f,
    /* R ankle_pitch */ -1.0f,   /* was +1 until 2026-11-26, see above */
};

/* Encoder turns per output turn - see robot_config.h. Left ankle only. */
const float g_joint_enc_ratio[NEXUS_NUM_JOINTS] = {
    /* L hip_pitch   */  1.0f,
    /* L hip_roll    */  1.0f,
    /* L knee_pitch  */  1.0f,
    /* L ankle_pitch */ 15.21f,  /* commutation encoder; 15.21:1 since 2026-12-14 (was 15) */
    /* R hip_pitch   */  1.0f,
    /* R hip_roll    */ 26.0f,   /* onboard (motor) encoder since 2026-12-14: its load
                                    encoder reads raw 0 (dead), and the builder will not
                                    strip the robot for it. ODrive offset -0.310328,
                                    approx_init_pos 0: it must power up within +/-6.9
                                    deg (half a motor turn) of zero, or it reads 13.85
                                    deg off - the link node checks its last angle. */
    /* R knee_pitch  */  1.0f,
    /* R ankle_pitch */ 15.21f,  /* commutation encoder (since 2026-11-22); 15.21:1 since 12-14 */
};

const float g_joint_gear[NEXUS_NUM_JOINTS] = {
    /* L hip_pitch   */ 47.0f,
    /* L hip_roll    */ 26.0f,
    /* L knee_pitch  */ 47.0f,
    /* L ankle_pitch */ 15.21f,  /* the builder's ratio, 2026-12-14 (was 15) */
    /* R hip_pitch   */ 47.0f,
    /* R hip_roll    */ 26.0f,
    /* R knee_pitch  */ 47.0f,
    /* R ankle_pitch */ 15.21f,
};

/*
 * Which joints have a spring between the motor and the limb. Only these get
 * their target pre-deflected, and only these have an AS5047P - which is why
 * NEXUS_NUM_ENCODERS is 4 and not 8.
 */
const uint8_t g_joint_is_sea[NEXUS_NUM_JOINTS] = {
    /* L hip_pitch   */ 1u,
    /* L hip_roll    */ 0u,
    /* L knee_pitch  */ 1u,
    /* L ankle_pitch */ 0u,
    /* R hip_pitch   */ 1u,
    /* R hip_roll    */ 0u,
    /* R knee_pitch  */ 1u,
    /* R ankle_pitch */ 0u,
};

/*
 * Per-joint command envelope. See robot_config.h for how these were derived
 * and what still has to be measured.
 *
 * The STORED GAIT's envelope. Sized for the retired policy z1_softland_tol05
 * (its stride, v = 0.30 m/s, plus its full residual) and kept: the hard-coded
 * gait (2026-12-05 workbook) stays at least 6.5 deg inside it on every joint,
 * hip roll the closest, and test_robot_config checks that. Policy mode has its
 * own, g_policy_joint_limit, at the end of this file.
 */
const joint_limit_t g_joint_limit[NEXUS_NUM_JOINTS] = {
    /* L hip_pitch   */ { -0.1107f, +0.1077f },   /* -39.8 .. +38.8 deg */
    /* L hip_roll    */ { -0.0457f, +0.0334f },   /* -16.4 .. +12.0 deg */
    /* L knee_pitch  */ { -0.1009f, +0.1475f },   /* -36.3 .. +53.1 deg */
    /* L ankle_pitch */ { -0.1094f, +0.0424f },   /* -39.4 .. +15.3 deg */
    /* R hip_pitch   */ { -0.1107f, +0.1077f },   /* -39.8 .. +38.8 deg */
    /* R hip_roll    */ { -0.0334f, +0.0457f },   /* -12.0 .. +16.4 deg */
    /* R knee_pitch  */ { -0.1009f, +0.1475f },   /* -36.3 .. +53.1 deg */
    /* R ankle_pitch */ { -0.1094f, +0.0424f },   /* -39.4 .. +15.3 deg */
};

/*
 * Spring zeros, measured 2026-11-22: robot in the URDF zero pose on its
 * supports, legs unloaded, ROBOT mode. The median of ~10 000 reads per sensor,
 * and the same value to the count in every run that day (ENC_SCAN at 1 MHz,
 * SENSORS, and ROBOT before and after glitch rejection), so these are the
 * springs' rest positions rather than one lucky sample.
 *
 * LEFT KNEE RE-ZEROED 2026-12-06: 9411 -> 6675. Every read sat 60.1 deg from
 * 9411 - twenty times the spring's travel, so the sensor or its magnet moved
 * in the rework, not the spring - and ROBOT mode rejected each one as out of
 * range: enc_valid bit 1 clear, the deflection stuck at exactly 0.00. 6675 is
 * the SENSORS-mode reading that day with the drives unpowered, the legs
 * unloaded (6674-6675 over 50 reads a second for 11 s). The other three read
 * within 7 counts (0.15 deg) of their 11-22 zeros and were left alone.
 *
 * ALL FOUR RE-ZEROED 2026-12-14, the builder saying every spring was at rest.
 * The right hip had gone the left knee's way: it read 4909-4915, 62 deg from
 * 7730, so ROBOT mode rejected every reading (enc_valid bit 2 clear, 0% in
 * the GUI) while the sensor itself was fine - steady to 6 counts, no MAGL.
 * The rework moved its sensor or magnet, not its spring. The other three had
 * drifted 8-21 counts (0.2-0.5 deg) and were re-zeroed with it. Each value is
 * the median of 18 one-second SENSORS-mode readings that day.
 *
 * RIGHT KNEE RE-ZEROED 2026-12-16: 6025 -> 11493. The builder rebuilt the
 * right knee actuator (its gearbox slipped in the 12-15 walk) and the magnet
 * came back 5467 counts (120 deg) from the old zero, so ROBOT mode rejected
 * every reading: spring_angle[3] exactly 0.0 and enc_valid = 7 (bit 3 clear).
 * SENSORS mode showed the chip fine: 50/50 good, AGC 131, raw 11492-11496
 * over 17 one-second readings with the leg unloaded. 11493 is their median.
 *
 * SIGNS, measured 2026-11-23 by hand: drives idle, so the non-backdrivable
 * gearboxes hold the motor side and a push on the foot winds only the spring.
 * Each foot pushed backward (positive hip pitch in the URDF: the leg swings
 * back) and each knee bent (positive knee), then the reverse, ~3 s each.
 * Resting noise 0.002 deg; the pushes read 0.05-0.18 deg.
 *
 *   L hip   +0.046 then -0.085   L knee  +0.107 then -0.127    -> +1
 *   R hip   -0.064 then +0.181   R knee  -0.107 then +0.127    -> -1
 *
 * The right leg is the left one mirrored, and so are its spring magnets: the
 * raw count runs the other way. Cross-check in the same recording: bending
 * the right knee also moved the right hip spring negative, straightening it
 * positive - consistent only with both right signs inverted.
 */
const spring_enc_cal_t g_spring_enc[NEXUS_NUM_ENCODERS] = {
    /* L hip   (PF1)  */ { 13565u, 1.0f },   /* was 13586; 2026-12-14 */
    /* L knee  (PD15) */ {  9389u, 1.0f },   /* was 6665 - 60 deg off after the gearbox swap; 2026-12-19 */
    /* R hip   (PD14) */ {  4912u, -1.0f },  /* was 7730 - 62 deg off; 2026-12-14 */
    /* R knee  (PF5)  */ { 11493u, -1.0f },  /* was 6025 - 120 deg off after the rebuild; 2026-12-16 */
};

#define ENC_COUNTS       16384u          /* AS5047P is 14-bit over a full turn */
#define ENC_MASK         (ENC_COUNTS - 1u)
#define ENC_TO_RAD       (6.28318531f / (float)ENC_COUNTS)
#define TWO_PI           6.28318531f
#define PI_F             3.14159265f

float robot_spring_deflection(uint8_t enc_index, uint16_t raw_counts)
{
    if (enc_index >= NEXUS_NUM_ENCODERS)
    {
        return 0.0f;
    }

    /*
     * Subtract the zero in COUNTS, not in radians. Counts are integers and
     * wrap exactly at 16384; doing it in radians first would leave the
     * subtraction to float arithmetic that has already rounded.
     */
    uint16_t rel = (uint16_t)((raw_counts - g_spring_enc[enc_index].zero_counts)
                              & ENC_MASK);

    float a = (float)rel * ENC_TO_RAD;

    /* Fold 0..2pi onto -pi..+pi so a deflection either side of rest is
       continuous through zero instead of jumping a full turn. */
    if (a > PI_F)
    {
        a -= TWO_PI;
    }

    return a * g_spring_enc[enc_index].sign;
}

/*
 * IMU mounting, measured 2026-11-21: chip X left, chip Y back, chip Z up.
 * See robot_config.h.
 *
 *   robot X = -chip Y      robot Y = chip X      robot Z = chip Z
 */
/*
 * The 90 degree yaw (robot_config.h), then a LEVEL correction: the board sits
 * 8.81 deg rolled on the torso. Measured 2026-11-24 from the accelerometer on
 * six separate occasions with every joint within 1 deg of zero, both foot
 * switches pressed and the robot still (zeus_20261124_200738.flt): gravity
 * read (0.022, -1.487, 9.598) m/s^2, i.e. roll -8.7 to -9.0 every time, pitch
 * scattered about 0 (mean -0.13, not corrected). The builder confirmed the
 * robot stands straight there. Uncorrected, the tilt guard started every run
 * 9 deg into its 20, and the policy - tested in sim to +-3 deg of IMU mount
 * error - would have been told it was falling sideways.
 *
 *     R = Rx(-8.805 deg) * Rz(+90 deg)
 *
 * RE-LEVELLED 2026-11-26: standing straight at the zero pose, both feet down,
 * gravity through that table read (0.419, -1.376, 9.876) - another 7.93 deg
 * of roll. The board has moved on its mount (several falls in between): it
 * is LOOSE, and must be fixed rigidly and re-levelled; a tilt reading that
 * drifts is a policy steering on a lie. Roll only, as before; pitch read
 * -2.4, consistent with the ankles at +2.5 deg.
 *
 *     R = Rx(-7.932 deg) * Rx(-8.805 deg) * Rz(+90 deg)
 *
 * MEASURED IN FULL 2026-11-26 (night), replacing the roll-only corrections
 * above. Two positions, ankles backdriven, both feet flat:
 *   1. standing straight, every joint within 0.6 deg of zero, still:
 *        chip gravity (-2.467, -0.921, 9.545) m/s^2            -> robot +Z
 *   2. the whole robot tipped FORWARD on its feet and held (left ankle -28.8):
 *        chip gravity (-2.114, 3.401, 8.797) m/s^2            -> 25.96 deg
 *   With no ankle roll a robot on flat feet can only pitch, so (2) fixes
 *   forward exactly. Z from (1); X from the part of (2) at right angles to
 *   it (nose down: world up leans to the robot's back); Y = Z x X.
 * Chip X -> robot (-0.012, 0.968, -0.249), chip Y -> (-0.995, -0.036,
 * -0.093): X left, Y back, as the board's markings say, tilted about 15 deg - 6.2 deg from
 * the roll-only table, mostly the pitch that table never corrected. The
 * board did NOT move that evening: straight read the same at 23:01 and 23:08
 * to 0.03 deg.
 *
 * MEASURING IT AGAIN: imu_accel in the state packet is ALREADY rotated by
 * this table (imu_bno085.c, to_body). Undo it - chip = R^T * imu_accel -
 * before building a new one. Treating it as chip data on 2026-11-26 produced
 * a "21.5 deg" tilt that was this table applied twice.
 *
 * RE-MOUNTED AND MEASURED 2026-11-28 - this table replaces the temporary
 * 2026-11-27 offset. The board was re-fixed rigidly (the cause of three days
 * of drifting level) and turned: chip X now points to the robot's RIGHT,
 * Y FORWARD, Z up. The previous table would have read a forward lean as
 * BACKWARD (-15.7 deg for this +15.9) - the policy would have pushed the
 * wrong way from the first step. Two positions, ankles backdriven, both
 * feet down, each held still (gyro < 2 deg/s); chip gravity = the packet's
 * imu_accel with the flashed table undone:
 *   1. standing straight:       (-0.555, -0.028, 9.768) m/s^2  -> robot +Z
 *   2. tipped FORWARD, held:    (-0.701, -2.724, 9.431) m/s^2  -> 15.93 deg
 *      both ankles -19.4 / -18.2 deg (toes up against the shin, together);
 *      the legs put the torso at +17.2 deg on both sides, 1.3 deg more than
 *      the IMU - the feet settling into the mat.
 * Chip X -> robot (0.061, -0.997, -0.057), Y -> (0.998, 0.061, -0.003),
 * Z -> (0.006, -0.056, 0.998): within 5 deg of right / forward / up.
 *
 * LEVELLED 20261128_191817 against a level on the torso at 0 (zeus imu-level,
 * tools/imu_level.py): the old table read that as pitch -4.39, roll +2.36
 * deg; turned by the smallest rotation that reads it level. Chip gravity
 * then: (-0.9075, 0.7447, 9.7106) m/s^2.
 *
 * LEVELLED 20261214_1305 against a level on the torso reading pitch -1.0,
 * roll +1.0 deg (zeus imu-level, tools/imu_level.py): the old table read that as
 * pitch +5.48, roll +19.70 deg; turned by the smallest rotation that reads it
 * as the level did. Chip gravity
 * then: (-4.4278, -0.0375, 9.3835) m/s^2.
 *
 * LEVELLED 2026-12-16 14:22 IST (zeus_20261216_141248.flt 566-598 s) against a level on the torso reading pitch +0.0,
 * roll +0.0 deg (zeus imu-level, tools/imu_level.py): the old table read that as
 * pitch -1.46, roll -4.63 deg; turned by the smallest rotation that reads it
 * as the level did. Chip gravity
 * then: (-3.3853, 0.0029, 9.4983) m/s^2.
 *
 * LEVELLED 20261221_113346 against a level on the torso reading pitch +0.0,
 * roll +0.0 deg (zeus imu-level, tools/imu_level.py): the old table read that as
 * pitch +1.48, roll -1.69 deg; turned by the smallest rotation that reads it
 * as the level did. Chip gravity
 * then: (-3.0860, -0.2676, 9.5042) m/s^2.
 */
const float g_imu_mount_R[9] = {
    +0.0315523f, +0.9987654f, +0.0383706f,
    -0.9506307f, +0.0418449f, -0.3074906f,
    -0.3087166f, -0.0267744f, +0.9507771f,
};

/* R_chip_body = R^T as (w, x, y, z). test_robot_config.c checks it against
   the matrix. */
const float g_imu_mount_q[4] = { +0.7113674f, -0.0986537f, -0.1219789f, +0.6850877f };

/* ===================================================================== */
/*  Policy mode - see robot_config.h. Every number from the policy's     */
/*  manifest.json (lower_ankle_v1), through the sign map there:          */
/*  board = -policy on every pitch joint and the left hip roll,          */
/*  board = +policy on the right hip roll.                               */
/* ===================================================================== */

/*
 * stand_qpos: hip pitch +0.2, hip roll 0, knee -0.4, ankle +0.2 rad (policy
 * convention) -> -0.2 / 0 / +0.4 / -0.2 here. Hip + knee + ankle = 0 keeps the
 * sole flat: thigh 11.5 deg forward, knee 22.9 deg bent, toes 11.5 deg up.
 */
#define PS_HIP   (-0.2f / 6.28318530718f)
#define PS_KNEE  (+0.4f / 6.28318530718f)
#define PS_ANK   (-0.2f / 6.28318530718f)

const float g_policy_stand_turns[NEXUS_NUM_JOINTS] = {
    /* L hip_pitch   */ PS_HIP,
    /* L hip_roll    */ 0.0f,
    /* L knee_pitch  */ PS_KNEE,
    /* L ankle_pitch */ PS_ANK,
    /* R hip_pitch   */ PS_HIP,
    /* R hip_roll    */ 0.0f,
    /* R knee_pitch  */ PS_KNEE,
    /* R ankle_pitch */ PS_ANK,
};

/*
 * The policy's target range (action_to_target: q_lo .. t_hi, from its MuJoCo
 * model's joint ranges), mapped here, plus 2 degrees:
 *
 *   hip pitch  +-45      -> -47 .. +47
 *   hip roll   +-45      -> -47 .. +47
 *   knee       -100 .. -2.9 (bent .. nearly straight)  -> +2.9 .. +100 here,
 *              widened to -5 .. +102: BACK TO STANDING ramps every joint to
 *              zero, the straight leg, and arming starts from wherever the legs
 *              are; -5 is the model's own hyperextension stop
 *   ankle      +-25      -> -27 .. +27
 *
 * The builder's call, 2026-12-10: the policy's full trained range ("Policy's
 * full range"), on the understanding that the joints' mechanical stops are at
 * least that wide. Measured in its simulator over twelve 15 s walks it used
 * all of it: knee to 92 deg, hip pitch to 45, hip roll to 32, ankle to 25.
 * The stored gait's envelope, g_joint_limit, is far tighter (knee 53, hip roll
 * 12-16) and would have refused it within the first steps.
 */
#define DEG_T(d)  ((d) / 360.0f)

/*
 * 2026-12-14: the robot sank into a crouch - knees 77 and 60 deg, ankles -52
 * and -50 - and every BACK TO STANDING stopped at once. From idle the arm
 * starts at the nearest point INSIDE the envelope, and the stored gait's
 * knee range ends at 53 deg: the knee was told 51 while it sat at 77, could
 * not jump there under the robot's weight, and the Pi's jam watch stopped it
 * - correctly - every time. A return moves toward zero only, so it works in
 * this envelope instead: wider than any joint here can go, so it starts
 * where the leg IS. Still bounded, so garbage is still refused.
 */
const joint_limit_t g_recover_joint_limit[NEXUS_NUM_JOINTS] = {
    /* L hip_pitch   */ { DEG_T(-60.0f), DEG_T(+60.0f) },
    /* L hip_roll    */ { DEG_T(-30.0f), DEG_T(+30.0f) },
    /* L knee_pitch  */ { DEG_T(-15.0f), DEG_T(+120.0f) },
    /* L ankle_pitch */ { DEG_T(-65.0f), DEG_T(+45.0f) },
    /* R hip_pitch   */ { DEG_T(-60.0f), DEG_T(+60.0f) },
    /* R hip_roll    */ { DEG_T(-30.0f), DEG_T(+30.0f) },
    /* R knee_pitch  */ { DEG_T(-15.0f), DEG_T(+120.0f) },
    /* R ankle_pitch */ { DEG_T(-65.0f), DEG_T(+45.0f) },
};

const joint_limit_t g_policy_joint_limit[NEXUS_NUM_JOINTS] = {
    /* L hip_pitch   */ { DEG_T(-47.0f), DEG_T(+47.0f) },
    /* L hip_roll    */ { DEG_T(-47.0f), DEG_T(+47.0f) },
    /* L knee_pitch  */ { DEG_T(-5.0f),  DEG_T(+102.0f) },
    /* L ankle_pitch */ { DEG_T(-27.0f), DEG_T(+27.0f) },
    /* R hip_pitch   */ { DEG_T(-47.0f), DEG_T(+47.0f) },
    /* R hip_roll    */ { DEG_T(-47.0f), DEG_T(+47.0f) },
    /* R knee_pitch  */ { DEG_T(-5.0f),  DEG_T(+102.0f) },
    /* R ankle_pitch */ { DEG_T(-27.0f), DEG_T(+27.0f) },
};

/*
 * The manifest's PD, KP / KD per joint: hip pitch and knee 150 / 12, hip roll
 * 60 / 4, ankle 60 / 2 - converted exactly as g_drive_gains is (above):
 * pos_gain = KP / KD, vel_gain = KD 2pi / M, M the gear ratio for a load-side
 * encoder and its square for the ankles' motor-side one. No integrator:
 * training had none.
 *
 * LEFT ANKLE, 2026-12-15: in the policy hold it buzzed - a 25 Hz limit cycle,
 * 2.4 deg peak to peak, ~128 deg/s, torque swinging +/-0.2 Nm - while the right
 * ankle on the same gains sat still (1.2 deg/s), and both were quiet in BACK TO
 * STANDING on g_drive_gains (vel 0.0326). The left ankle's drive train has
 * more give, and the trained KD 2 (vel 0.0543) drives it into oscillation.
 * Its vel_gain is 0.037 (KD 1.36; pos_gain kept, so KP 41 against the
 * trained 60).
 *
 * RIGHT ANKLE, same day, an hour later: it buzzed too, differently - 125-130 Hz,
 * 90-170 deg/s RMS, torque swinging +/-0.3 Nm - and only once it had settled
 * onto its target with the torque near zero (t 21-46 s of a 37 s hold; the
 * first 12 s, preloaded at -0.1 Nm, it sat at 1.3-1.9 deg/s). At zero load the
 * gear sits in its lash and the motor sees only its own inertia, so the same
 * vel_gain is a much faster loop. The left ankle on 0.037 sat at 0.8-1.0 deg/s
 * through the same hold at the same near-zero torque, so both ankles now run
 * 0.037.
 *
 * Only the ankle differs from g_drive_gains: 60 / 2 against z1's 30 / 1.2.
 * Training raised it (zeus_pure_env.py: at 30 the ankles were barely stiffer
 * than gravity's pull, and the robot leaned 17 deg in 3 s at zero action).
 */
const drive_gains_t g_policy_gains[NEXUS_NUM_JOINTS] = {
    /*                   pos_gain  vel_gain    vel_int     KP / KD out   */
    /* L hip_pitch   */ { 12.5f,  1.60422f,    0.0f },  /* 150 / 12, N 47     */
    /* L hip_roll    */ { 15.0f,  0.966644f,   0.0f },  /*  60 / 4,  N 26     */
    /* L knee_pitch  */ { 12.5f,  1.60422f,    0.0f },  /* 150 / 12, N 47     */
    /* L ankle_pitch */ { 30.0f,  0.0370000f,  0.0f },  /*  KD 1.36 (trained 2 -> 0.0543190), see above */
    /* R hip_pitch   */ { 12.5f,  1.60422f,    0.0f },  /* 150 / 12, N 47     */
    /* R hip_roll    */ { 15.0f,  0.0371786f,  0.0f },  /*  60 / 4,  N^2 676 (motor encoder) */
    /* R knee_pitch  */ { 12.5f,  1.60422f,    0.0f },  /* 150 / 12, N 47     */
    /* R ankle_pitch */ { 30.0f,  0.0370000f,  0.0f },  /*  KD 1.36 (trained 2 -> 0.0543190), see above */
};
