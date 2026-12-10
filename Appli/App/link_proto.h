#ifndef LINK_PROTO_H
#define LINK_PROTO_H

/*
 * Wire format for the STM32 <-> Raspberry Pi USB CDC link.
 *
 * The STM32 owns all real-time sensing and state estimation; the Pi receives
 * the finished state and runs only the RL policy.
 *
 * THE PYTHON SIDE OF THIS FILE IS pi/nexus_proto.py IN THIS REPO. The two are
 * checked against each other by tools/check_proto.py, which compares every
 * field offset and the total size. Change one, change the other, run the check.
 *
 * Layout rule: every 4-byte field sits at a 4-byte-aligned offset. The struct
 * is packed, so without that rule the compiler emits byte-by-byte access for
 * every misaligned float on the M7, and numpy cannot view the buffer directly
 * on the Pi.
 *
 * ---------------------------------------------------------------------------
 * v3 introduces the POLICY BLOCK: one contiguous run of float32 holding exactly
 * what the RL observation needs, in the order the policy expects, so the Pi can
 * slice it in place rather than reassembling it field by field.
 *
 * Everything in that block is a RAW PHYSICAL QUANTITY IN SI UNITS. The STM32
 * applies no policy scaling - no target-height subtraction, no clipping, no
 * sin/cos, no normalisation. All of that belongs on the Pi, so the observation
 * transform can change without reflashing the robot.
 * ---------------------------------------------------------------------------
 */

#include <stdint.h>

#define NEXUS_SYNC              0xA5A5u
/*
 * v13: NEXUS_CMD_POLICY and NEXUS_STREAM_POLICY - the board arms into POLICY
 * MODE for the pure-RL policy lower_ankle_v1, or into the stored gait as
 * before. Same bytes; but a v12 board ignores POLICY and would add the
 * policy's targets to the hard-coded gait, outside its envelope, so the
 * number moves.
 *
 * v12: NEXUS_CMD_RETURN and NEXUS_STREAM_RETURN - back to standing from the
 * start pose. Same bytes again; a v11 board would ignore RETURN and stay bent
 * at the start pose, which is why the number moves.
 *
 * v11: soft start. Same bytes as v9 - every field, offset and size unchanged -
 * but two command flags and four stream flags now MEAN something, and the
 * meaning is a safety one: a v9 board ignores NEXUS_CMD_HOLD and arms straight
 * into the gait, the 20-35 degree jump the hold exists to prevent. So the
 * version moves and a mismatched pair refuses to talk. Not 10: v10 was the
 * ten-joint protocol of another robot, and reusing the number would let a
 * stray v10 Pi look like the right one.
 *
 * v9: one foot switch per foot, not two.
 */
#define NEXUS_PROTO_VERSION     13u

#define NEXUS_MSG_STATE         0x01u
#define NEXUS_MSG_COMMAND       0x02u
#define NEXUS_MSG_GAINS         0x03u   /* Pi -> board, rare: drive gains     */

#define NEXUS_NUM_JOINTS        8       /* see the joint map below            */
#define NEXUS_NUM_ENCODERS      4       /* AS5047P, after-spring (SEA) joints */
#define NEXUS_NUM_CONTACTS      2       /* mechanical foot switches, one a foot */

/*
 * THE JOINT MAP - the one definition of which index is which joint.
 *
 * Every per-joint array in both packets uses it: joint_pos, joint_vel,
 * ref_angle, act_torque, act_error, act_state, act_flags, and the command's
 * residual. The packet carries no names, so a reader that labels these by any
 * other table is labelling them wrong.
 *
 *     index = bus * 4 + (node - 1)      bus 0 = FDCAN1, bus 1 = FDCAN2
 *
 *   idx  bus  node   joint
 *    0    0    1     left_hip_pitch
 *    1    0    2     left_hip_roll
 *    2    0    3     left_knee_pitch
 *    3    0    4     left_ankle_pitch
 *    4    1    1     right_hip_pitch
 *    5    1    2     right_hip_roll
 *    6    1    3     right_knee_pitch
 *    7    1    4     right_ankle_pitch
 *
 * ---------------------------------------------------------------------------
 * TWO LEGS, NO WAIST.
 *
 * The robot had ten actuators: these eight plus waist roll (bus 0 node 5) and
 * waist pitch (bus 1 node 5). Node 5 on each bus is neither commanded nor
 * expected.
 *
 * The waist is gone from the MODEL too, not just undriven. It used to be
 * bolted at its zero pose while the estimator still carried both waist joints
 * in its chain - the IMU sat above them, so they were part of the path from
 * the IMU to each leg, held at zero with a small variance. The current CAD
 * bolts both hips straight to the torso, so there is no joint between the IMU
 * and the legs at all: ZEUS_KIN_NQ is 6 per leg, not 8.
 *
 * Putting the waist back now needs a CAD export that has the joints in it,
 * then zeus_model.yaml, then ZEUS_KIN_Q_* and gen_kinematics.py - as well as
 * NEXUS_NUM_JOINTS 10, ODRV_NODES_PER_BUS 5, the map above back to bus * 5,
 * the two NEXUS_J_WAIST_* indices, the waist entries in robot_config.c, and a
 * version bump. The tag `waist-10-actuators` marks the last commit with ten.
 * ---------------------------------------------------------------------------
 *
 * Confirmed against the wiring. The Pi side names them in the same order in
 * nexus_proto.py JOINT_NAMES; change one, change the other.
 */
#define NEXUS_J_L_HIP_PITCH     0
#define NEXUS_J_L_HIP_ROLL      1
#define NEXUS_J_L_KNEE_PITCH    2
#define NEXUS_J_L_ANKLE_PITCH   3
#define NEXUS_J_R_HIP_PITCH     4
#define NEXUS_J_R_HIP_ROLL      5
#define NEXUS_J_R_KNEE_PITCH    6
#define NEXUS_J_R_ANKLE_PITCH   7

/*
 * Foot switch order, used by contact[] in the policy block and by the
 * `contacts` bitmask. ONE switch per foot, at the centre of the sole.
 *
 * There were two per foot, at the toe and the heel, which let the board say
 * which part of the sole was loaded. It cannot any more: a foot is either
 * taking weight or it is not. The switch sits at the middle of the sole so
 * that single answer is not biased towards the part of the stride when the
 * toe or the heel happens to be down - see zeus_kinematics.h.
 */
#define NEXUS_CONTACT_LEFT      0
#define NEXUS_CONTACT_RIGHT     1

/*
 * Spring encoder order, used by spring_angle[] and the `enc_valid` bitmask
 * (bit i = index i). Four AS5047P share one SPI bus with a chip select each;
 * enc_as5047p.h has the wiring.
 */
#define NEXUS_ENC_L_HIP_PITCH   0
#define NEXUS_ENC_L_KNEE_PITCH  1
#define NEXUS_ENC_R_HIP_PITCH   2
#define NEXUS_ENC_R_KNEE_PITCH  3

/*
 * Bitmask positions in `contacts`, same order.
 *
 * There used to be four switch bits plus two derived "this foot is down" bits,
 * which the board worked out by OR-ing each foot's pair. With one switch per
 * foot the switch IS the foot, so the derived bits would be copies and are
 * gone. Bits 2..7 are unused and sent as zero.
 */
#define NEXUS_CONTACT_L_BIT       (1u << 0)
#define NEXUS_CONTACT_R_BIT       (1u << 1)

/* fused_valid values. */
#define NEXUS_FUSION_INVALID    0u      /* estimator not running              */
#define NEXUS_FUSION_CONVERGING 1u      /* running, covariance still large    */
#define NEXUS_FUSION_OK         2u      /* converged, safe to use             */

/* act_flags bits, per joint. */
#define NEXUS_ACT_TELEM_FRESH   (1u << 0)
#define NEXUS_ACT_HB_FRESH      (1u << 1)

/* cmd flags bits. */
#define NEXUS_CMD_ENABLE        (1u << 0)

/*
 * HOLD (v11): arm into a hold, not into the gait. With ENABLE, the board
 * freezes the gait clock at SOFT_START_PHASE, ramps every joint from where it
 * stands to that phase's pose over SOFT_START_RAMP_S, and holds it there until
 * a command arrives with HOLD clear - then the stride starts from that phase.
 * See soft_start.h. Without HOLD an arm still ramps, into the running gait.
 * Ignored once the gait is running: to stop, clear ENABLE.
 */
#define NEXUS_CMD_HOLD          (1u << 1)

/*
 * ZERO_ANKLES (v11): Set_Absolute_Position(0) on both ankle drives, once per
 * rising edge of this bit, and ONLY while the board is not armed. The ankle
 * drives come back from every reboot with no valid position (the left reads
 * its motor encoder through 15:1; neither keeps a saved offset across a
 * reboot), so their zero is set at the start of each session, with the feet
 * flat. The board cannot see the feet; whoever sets this bit is asserting it.
 */
#define NEXUS_CMD_ZERO_ANKLES   (1u << 2)

/*
 * RETURN (v12): back to standing. During a held arm (the ramp to the start
 * pose, or the HOLD there), ramp over SOFT_START_RAMP_S to ZERO on every
 * joint - the calibrated standing pose - and hold it, so ENABLE off afterwards
 * idles the drives from a straight stand, not from a 35 degree knee bend. Ignored once the gait is running: a walking robot is stopped with
 * ENABLE off. Final until disarm. See soft_start.h.
 */
#define NEXUS_CMD_RETURN        (1u << 3)

/*
 * POLICY (v13): arm into POLICY MODE, for the pure-RL policy (lower_ankle_v1,
 * which outputs ABSOLUTE joint targets). Read on every command while the board
 * is not armed, and latched at the arm; flipping it while armed changes
 * nothing - stop, then arm again. In policy mode:
 *   - the reference is a fixed pose, the policy's standing pose
 *     (g_policy_stand_turns), with no velocity or torque feed-forward - the
 *     policy was trained on a plain PD, tau = KP (q* - q) - KD dq;
 *   - the stride clock runs at ROBOT_POLICY_CYCLE_S (1.0 s, the policy's own),
 *     held at phase ROBOT_POLICY_HOLD_PHASE through the soft start;
 *   - the drives get g_policy_gains, the policy's trained PD, not the pushed or
 *     default gains, which stay the stored gait's;
 *   - the envelope is g_policy_joint_limit, the policy's whole trained range.
 * So the residual a policy sends is its target minus the standing pose, and the
 * drives track the target itself. Clear (and at every boot): the stored gait,
 * exactly as in v12.
 */
#define NEXUS_CMD_POLICY        (1u << 4)

/* safety_state values - see safety.h. */
#define NEXUS_SAFETY_BOOT       0u
#define NEXUS_SAFETY_IDLE       1u
#define NEXUS_SAFETY_ARMED      2u
#define NEXUS_SAFETY_FAULT      3u

/* fk_valid bits, matching foot_z's order. */
#define NEXUS_FK_RIGHT_VALID    (1u << 0)
#define NEXUS_FK_LEFT_VALID     (1u << 1)

/*
 * stream_flags - which optional parts of the packet are actually being
 * produced.
 *
 * GAIT_LIVE: ref_angle and phase carry the reference the STM32 is playing.
 * Robot mode sets it on every packet. It exists so a reader never has to infer
 * a live gait from phase moving, which cannot tell a gait parked at phase 0
 * from one that is not running.
 */
#define NEXUS_STREAM_GAIT_LIVE  (1u << 0)   /* ref_angle and phase are real */

/*
 * LEG_TEST: this packet comes from the single-leg bench test (NEXUS_MODE_LEG_CAN,
 * leg_stream.c), not the robot loop. Only the joints that test drives are real -
 * joint_pos, joint_vel, ref_angle (the target it sent) and act_* at their
 * joint-map indices. The estimator, IMU, spring encoders and foot switches are
 * not running: quaternions read identity, foot_z NaN, fused_valid INVALID.
 * Commands sent back are ignored.
 */
#define NEXUS_STREAM_LEG_TEST   (1u << 1)

/*
 * Soft start (v11), see soft_start.h. RAMP: the board is blending from the
 * arming pose to the start pose or the running gait. HOLD: it is standing at
 * the start pose with the gait clock frozen at SOFT_START_PHASE, waiting for a
 * command with NEXUS_CMD_HOLD clear. While either is set, phase does not move
 * and ref_angle is the reference AT that phase - what the drives will be told
 * once released - while act_target is what they are being told now.
 */
#define NEXUS_STREAM_RAMP       (1u << 2)
#define NEXUS_STREAM_HOLD       (1u << 3)

/* ZERO_ANKLES has been carried out at least once since this board booted. */
#define NEXUS_STREAM_ANKLES_ZEROED (1u << 4)

/*
 * An ENABLE command was refused this tick because a joint's measured position
 * is missing (NaN, or stale) - there is no pose to ramp from. Not a fault and
 * not a rejection: the board simply stays IDLE until every joint reports.
 */
#define NEXUS_STREAM_ARM_BLOCKED (1u << 5)

/*
 * RETURN (v12): the board is going back to, or holding, the pose it measured
 * at arming. With RAMP: on the way. Without: there, waiting for ENABLE off.
 */
#define NEXUS_STREAM_RETURN     (1u << 6)

/*
 * POLICY (v13): ref_angle and phase are policy mode's - the standing pose and
 * the 1.0 s clock - not the stored gait's. Set while the board is armed in
 * policy mode, or arming into it. See NEXUS_CMD_POLICY.
 */
#define NEXUS_STREAM_POLICY     (1u << 7)

typedef struct __attribute__((packed))
{
    /* ---- header ------------------------------------------------ 0 */
    uint16_t sync;                           /*     0 */
    uint8_t  msg_id;                         /*     2 */
    uint8_t  version;                        /*     3 */
    uint32_t seq;                            /*     4 increments every 1 kHz tick */
    uint32_t timestamp_us;                   /*     8 free-running 1 MHz counter  */

    /* ====================== POLICY BLOCK ======================== 12
     *
     * 46 contiguous float32. Slice this straight into the observation.
     * SI units, raw. See pi/nexus_proto.py: NexusState.policy_block().
     */
    float pelvis_z;                          /*   12 m, height above stance ground
                                                    from the estimator          */
    float quat[4];                           /*   16 w,x,y,z body->world, fused.
                                                    Observation uses x and y,
                                                    i.e. quat[1] and quat[2].   */
    float gyro[3];                           /*   32 rad/s, BODY frame           */
    float vel_hdg[3];                        /*   44 m/s, HEADING frame:
                                                    [0] lateral
                                                    [1] forward
                                                    [2] vertical                */
    float joint_pos[NEXUS_NUM_JOINTS];       /*   56 rad, OUTPUT side            */
    float joint_vel[NEXUS_NUM_JOINTS];       /*   88 rad/s, OUTPUT side          */
    float spring_angle[NEXUS_NUM_ENCODERS];  /* 120 rad, SPRING DEFLECTION -
                                                    what the after-spring
                                                    encoders actually measure,
                                                    not an absolute joint angle */
    float ref_angle[NEXUS_NUM_JOINTS];       /* 136 rad, OUTPUT side: the stored
                                                    gait at `phase`, the value
                                                    residual[] is added to.     */
    float contact[NEXUS_NUM_CONTACTS];       /* 168 0.0 / 1.0, debounced, in
                                                    NEXUS_CONTACT_* order:
                                                    [0] left, [1] right         */
    float foot_z[2];                         /* 176 m, world. [0] right,
                                                    [1] left. Forward kinematics
                                                    through the fused pose. The
                                                    world's ground DRIFTS: only
                                                    differences are exact - use
                                                    foot_z - min(foot_z)
                                                    (fusion.c fusion_fill_state) */
    float phase;                             /* 184 0..1 gait clock. 0 = start
                                                    of stance, 1 = end of the
                                                    full leg trajectory.        */
    /* ==================== end policy block ====================== 188 */

    /* ---- IMU, raw from the BNO085 ----------------------------- 188 */
    float    imu_quat[4];                    /* 188 w,x,y,z, sensor's own 9-axis
                                                    fusion. Independent of the
                                                    estimator's quat[] above.   */
    float    imu_accel[3];                   /* 204 m/s^2, specific force,
                                                    INCLUDES gravity            */
    float    imu_gyro[3];                    /* 216 rad/s, raw                  */
    uint32_t imu_seq;                        /* 228 lets the Pi spot staleness  */

    /* ---- actuator diagnostics --------------------------------- 232 */
    float    act_torque[NEXUS_NUM_JOINTS];   /* 232 Nm, estimate                */
    uint32_t act_error[NEXUS_NUM_JOINTS];    /* 264 raw ODrive axis_error       */

    /*
     * WHAT THE DRIVE WAS TOLD, this tick, rad on the output side - the
     * interpolated target act_odrive actually put on the wire, after the
     * reference, the policy's residual, the safety envelope and the slew
     * limit have all had their say.
     *
     * ref_angle + residual is what the Pi ASKED for; this is what the joint
     * was ACTUALLY commanded, and it is the only honest thing to plot a
     * measured joint_pos against when tuning a drive's gains. NaN while
     * nothing is being driven, so a plot shows a gap rather than a flat line
     * that looks like a held command.
     */
    float    act_target[NEXUS_NUM_JOINTS];   /* 296 rad, OUTPUT side, or NaN    */

    /* ---- estimator internals ---------------------------------- 328 */
    float    fused_pos[3];                   /* 328 m, world. [2] duplicates
                                                    pelvis_z; [0] and [1] drift
                                                    and are for logging only.   */
    float    fused_vel[3];                   /* 340 m/s, WORLD frame, before the
                                                    heading rotation            */
    float    fused_gyro_bias[3];             /* 352 rad/s, estimated            */
    float    fused_accel_bias[3];            /* 364 m/s^2, estimated            */

    /* ---- diagnostics ------------------------------------------ 376 *
     *
     * These used to go out only on the serial console, in a line that cost
     * ~9.5 ms of a 1 ms control loop every two seconds - a diagnostic that
     * caused nine of the missed ticks it was reporting. The Pi is already
     * reading this packet at 1 kHz, so they belong here, where they can be
     * plotted against everything else that happened at the same moment.
     */
    uint32_t overruns;                       /* 376 ticks missed, cumulative    */
    uint32_t usb_dropped;                    /* 380 state packets skipped       */
    uint16_t can_dropped[2];                 /* 384 TX frames dropped, per bus  */
    uint16_t loop_us_max;                    /* 388 worst cycle since last sent */
    uint16_t enc_stalls;                     /* 390 SPI transfers abandoned     */
    uint8_t  can_bus_off[2];                 /* 392 bus-off events, saturating  */
    uint8_t  stream_flags;                   /* 394 NEXUS_STREAM_*              */
    uint8_t  reserved0;                      /* 395 keeps the next field even   */

    /* ---- 2-byte fields ---------------------------------------- 396 */
    uint16_t contact_ticks[2];               /* 396 ticks each foot held state  */

    /* ---- 1-byte fields ---------------------------------------- 400 */
    uint8_t  act_state[NEXUS_NUM_JOINTS];    /* 400 raw ODrive axis_state       */
    uint8_t  act_flags[NEXUS_NUM_JOINTS];    /* 408 per-joint freshness         */
    uint8_t  enc_valid;                      /* 416 bit per encoder             */
    uint8_t  contacts;                       /* 417 one bit per foot switch     */
    uint8_t  fused_valid;                    /* 418 NEXUS_FUSION_*              */
    uint8_t  health;                         /* 419 health.h bitmask            */

    /*
     * Which foot_z entries are real measurements: bit 0 = foot_z[0] (right),
     * bit 1 = foot_z[1] (left). An invalid entry is sent as NaN as well, so a
     * reader can use either signal - but never treat a foot_z as a height
     * without checking one of them. It used to be sent as 0.0, which reads as
     * "exactly on the ground".
     */
    uint8_t  fk_valid;                       /* 420 bit per foot                */

    /* NEXUS_SAFETY_* - whether the board is allowed to be driving, and why
       not. Lets the Pi see a fault it caused, and see that a stand-down or a
       re-arm handshake was actually acted on. */
    uint8_t  safety_state;                   /* 421                             */

    /*
     * The seq of the last gains message this board APPLIED (low byte). The Pi
     * sends gains, watches this change, and knows they landed. It does not
     * change when a gains message is refused - which is what happens if the
     * robot is armed, since retuning a drive mid-stride is not something to
     * allow by accident.
     */
    uint8_t  gains_seq;                      /* 422                             */
    uint8_t  reserved1;                      /* 423 keeps the crc even          */

    uint16_t crc;                            /* 424 CRC16-CCITT over 0..423     */
} nexus_state_t;                             /* 426 total                       */

typedef struct __attribute__((packed))
{
    uint16_t sync;                           /*  0 */
    uint8_t  msg_id;                         /*  2 */
    uint8_t  version;                        /*  3 */
    uint32_t seq;                            /*  4 */
    /*
     * A RESIDUAL, not a target. Output-shaft turns, added to the reference
     * the STM32 is already playing:
     *
     *     drive_target[j] = ref_angle[j] + residual[j]
     *
     * Send zeros and the robot walks the stored gait unaided. The policy's job
     * is only the correction on top.
     *
     * The drives only move while commands keep arriving. A Pi that stops
     * sending does NOT fall back to the stored gait: the last accepted target
     * is held, and after 200 ms without a valid command the link fault takes
     * the actuators away (safety.c) until the Pi sends ENABLE off, then on.
     *
     * The reference this is added to comes back in the state packet as
     * ref_angle[] (radians) with phase, so the policy can see exactly what it
     * is correcting and when in the stride it is.
     *
     * Bounded by SAFETY_MAX_RESIDUAL_TURNS on its own account, and the sum is
     * bounded again by the joint envelope and the slew limit. A residual is a
     * nudge; anything large enough to be a trajectory of its own is refused.
     *
     * This field was target_pos[] in v5, same offset and size but an absolute
     * command. The version bump is the guard: link_usb.c rejects any frame
     * whose version is not NEXUS_PROTO_VERSION, so a v5 Pi cannot have its
     * absolute angles silently added to the gait.
     */
    float    residual[NEXUS_NUM_JOINTS];     /*  8 turns, added to ref_angle    */
    uint16_t flags;                          /* 40 */
    uint16_t crc;                            /* 42 */
} nexus_cmd_t;                               /* 44 total                        */

/*
 * DRIVE GAINS, Pi -> board. Sent rarely, by hand or by a tuning script; the
 * board applies them to every drive over CAN and re-applies them on every arm,
 * so a drive that reboots comes back with the gains that were being tuned
 * rather than whatever is in its own memory.
 *
 * Refused unless the robot is disarmed - see gains_seq above. The defaults
 * live in robot_config.h, so a board with no Pi attached still arms with known
 * gains.
 *
 * The ODrive's own loops: pos_gain is (turn/s)/turn, vel_gain is Nm/(turn/s),
 * vel_integrator_gain is Nm/turn. A negative value means "leave this drive's
 * saved value alone", the same convention the bench leg test uses.
 */
typedef struct __attribute__((packed))
{
    uint16_t sync;                           /*   0 */
    uint8_t  msg_id;                         /*   2 NEXUS_MSG_GAINS */
    uint8_t  version;                        /*   3 */
    uint32_t seq;                            /*   4 echoed in state as gains_seq */
    float    pos_gain[NEXUS_NUM_JOINTS];     /*   8 */
    float    vel_gain[NEXUS_NUM_JOINTS];     /*  40 */
    float    vel_int_gain[NEXUS_NUM_JOINTS]; /*  72 */
    uint16_t crc;                            /* 104 CRC16-CCITT over 0..103     */
} nexus_gains_t;                             /* 106 total                       */

/* The longest message the board can receive, for the reader's buffer. */
#define NEXUS_RX_MAX  (sizeof(nexus_gains_t) > sizeof(nexus_cmd_t) \
                       ? sizeof(nexus_gains_t) : sizeof(nexus_cmd_t))

/*
 * Work out the check number for a message.
 *
 * This condenses a whole message down to one short number. The sender
 * calculates it and sends it along; the receiver calculates it again from
 * what arrived. If the two disagree, something was damaged on the way and the
 * message is thrown away.
 *
 * Both the board and the Pi run the identical calculation, which is what lets
 * either side spot a corrupted message. It says nothing about whether the
 * contents were sensible - only that they arrived as they were sent.
 */
uint16_t nexus_crc16(const uint8_t *data, uint32_t len);

#endif /* LINK_PROTO_H */
