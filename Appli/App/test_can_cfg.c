/*
 * Read and set ODrive CAN telemetry rates over the bus, without arming anything.
 *
 * WHY A MODE OF ITS OWN. test_can_scan is receive-only and that is its whole
 * value - it cannot disturb the robot. This one transmits, so it says so in its
 * name and lives in its own file. It sends exactly three kinds of frame:
 * Get_Version, and SDO read and write. It NEVER sends Set_Axis_State (0x007),
 * Set_Input_Pos, or anything else that could move a joint, and there is no
 * code path here that could.
 *
 * WHY NOT flat_endpoints.json. Writing a parameter over CANSimple needs its
 * endpoint id, those ids move with every firmware revision, and a stale one
 * "lands on whatever parameter now occupies that slot and silently corrupts
 * it" (docs/ODRIVE_COMMANDS.md). The json for these drives is not in the tree,
 * so guessing is the one thing not on the table.
 *
 * It does not have to be guessed. The rates are OBSERVABLE: test_can_scan
 * already counted, per drive, how many heartbeats and encoder frames arrive per
 * second, so the period each drive is configured for is known before a single
 * byte is written. Reading a candidate endpoint and comparing it against that
 * measurement identifies the parameter positively - and reads cannot corrupt
 * anything, so a wrong guess costs nothing but a line of output.
 *
 * As measured on 2026-11-10:
 *
 *   bus 0 nodes 1-4, bus 1 node 2   heartbeat 10 ms, encoder  1 ms
 *   bus 1 nodes 3-4                 heartbeat 100 ms, encoder 10 ms
 *
 * So the endpoint that reads 10 on one and 100 on the other is
 * heartbeat_msg_rate_ms, and the one that reads 1 against 10 is
 * encoder_msg_rate_ms. Two drives disagreeing is what makes this work; if every
 * drive were already identical the sweep could not tell the parameters apart,
 * and the json would be the only way.
 *
 * CANCFG_WRITE stays 0 until a sweep has named the endpoints. Nothing is
 * written while it is 0.
 */

#include "test_can_cfg.h"
#include "main.h"
#include "robot_config.h"   /* g_drive_gains, for the jog */
#include <stdio.h>
#include <string.h>
#include <math.h>

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;

#define CANCFG_HEARTBEAT     0x001u
#define CANCFG_GET_VERSION   0x000u
#define CANCFG_RX_SDO        0x004u
#define CANCFG_TX_SDO        0x005u
#define SDO_OP_READ          0x00u
#define SDO_OP_WRITE         0x01u

/* The firmware the endpoint ids in the tree were taken from. */
#define EXPECT_HW_LINE   5u
#define EXPECT_HW_VER    2u
#define EXPECT_FW_MAJOR  0u
#define EXPECT_FW_MINOR  6u
#define EXPECT_FW_REV    12u

/*
 * The sweep range. axis0.config.can.input_vel_scale is endpoint 292 per
 * docs/ODRIVE_COMMANDS.md, and load_encoder / commutation_encoder are 294 and
 * 295, so the axis0.config.can subtree sits around there. This brackets it
 * generously - reads are free.
 */
#define SWEEP_FIRST   280u
#define SWEEP_LAST    320u

/*
 * 1 = write the rates. The endpoints below were identified by the sweep, not
 * guessed, and each is confirmed against something measured:
 *
 *   ep 282  node_id                reads back the node we queried, which
 *                                  proves we are in the right drive's subtree
 *   ep 284  heartbeat_msg_rate_ms  read 10 on a drive measured at 10 ms and
 *                                  100 on one measured at 100 ms
 *   ep 285  encoder_msg_rate_ms    read 1 against 10, likewise
 *   ep 290  torque_msg_rate_ms     read 10 where the frame count showed a
 *                                  third stream at 100 Hz, and 0 where the
 *                                  count showed none
 */
#define CANCFG_WRITE  1

/*
 * 1 = READ-ONLY CONFIG DUMP, then stop. Runs instead of everything below -
 * no sweep, no write, no zero, no save. Prints, for every drive, the settings
 * that decide whether a closed-loop axis actually pushes: control and input
 * mode, gains, velocity / current / torque limits, the encoders it uses.
 *
 * Why: 2026-11-22 four drives (right hip pitch and roll, both ankles) sat in
 * CLOSED_LOOP_CONTROL with no errors and 20-30 degrees of position error and
 * reported ~0 torque, while the other four tracked. The robot firmware never
 * sends mode or limits - they come from each drive's saved config - so the
 * difference has to be there.
 *
 * Endpoint ids from odrivetool's cached schema for this firmware (0.6.12),
 * ~/.cache/odrivetool/device_json/1f844edc.json, which agrees with every id
 * this file had already confirmed on the robot: node_id 282, heartbeat 284,
 * encoder 285, save_configuration 718. Reads cannot change anything.
 */
#define CANCFG_DUMP   1

/*
 * 1 = after the dump, put every drive in POSITION_CONTROL (3) with
 * PASSTHROUGH input (1), read back, and save - then read the modes again on
 * the other side of the reboot, which can only have come from flash.
 *
 * The dump on 2026-11-23 found right hip pitch, right hip roll and both
 * ankles in VELOCITY_CONTROL + VEL_RAMP: a velocity-mode drive ignores the
 * position in Set_Input_Pos, so those four sat in closed loop holding no
 * position at all - the hips did not move, the backdrivable ankles sagged
 * under load. Left hip roll and both knees were in POS_FILTER, which smooths
 * every target through a 20 Hz second-order filter the policy never saw. Only
 * the left hip pitch matched what act_odrive.c assumes. Nothing else is
 * changed here - not gains, not limits.
 */
#define CANCFG_FIX_MODES 0     /* done 2026-11-23, all 8 saved - see the dump */

/*
 * 1 = set both ANKLE drives' vel_limit (endpoint 396, motor turns/s) to
 * ANKLE_VEL_LIMIT, read back, save, and read again after the reboot.
 *
 * Why (first walk, 2026-11-24): the left ankle ran 25-31 deg off its target
 * while its drive put out only ~4.5 Nm at the joint, nowhere near its current
 * limit. The ankles' position is the MOTOR encoder through 15:1, so the
 * position loop asks for pos_gain (25) x error x 15 motor turns/s - past ~10
 * deg of error that is over the 10 turn/s vel_limit, the request is clipped,
 * and the correcting torque stops growing at ~5 Nm. The trained PD (30 Nm/rad)
 * would give ~15 Nm there. The other joints measure on the output shaft and
 * never reach the limit. vel_limit_tolerance (1.2) still trips an overspeed
 * error at 48 turn/s.
 */
#define CANCFG_FIX_ANKLE_VEL 0   /* done 2026-11-24, both ankles 40 turn/s, saved */

/*
 * 1 = set spi_encoder0.config.max_error_rate (endpoint 673) on EVERY drive to
 * ENC_MAX_ERROR_RATE, read back, then save all eight. Asked for 2026-11-25:
 * the left knee's output encoder takes interference (316,511 failed reads in
 * one power-on) and the defaults were mixed - 0.005 / 0.2 / 0.3 / 0.9 - so a
 * burst of bad reads on a 0.005 drive declared its encoder lost (error 0x8,
 * MISSING_ESTIMATE). The ankles use the onboard encoder; the value is written
 * there too, harmlessly, so every drive reads the same. After the save the
 * drives go quiet until motor power is cycled.
 */
/*
 * 1 = set bus_voltage_msg_rate_ms (endpoint 289) to BUS_MSG_MS on every drive,
 * read back, then save all eight (2026-11-26). Off by default in the drives,
 * so a supply sag under load was invisible in every recording. 10 ms is about
 * 5% more traffic per bus. After the save the drives go quiet until motor
 * power is cycled.
 */
#define CANCFG_FIX_BUS_MSG 0   /* done 2026-11-26: all 8 drives 10 ms, read back, saved */
#define EP_BUS_MSG_MS      289u
#define BUS_MSG_MS         10u

#define CANCFG_FIX_ERROR_RATE 0   /* done 2026-11-25: all 8 drives 0.700 read back, saved */
#define EP_SPI0_MAX_ERROR_RATE 673u
#define ENC_MAX_ERROR_RATE     0.7f

/*
 * 1 = the RIGHT HIP PITCH only (bus 1, node 1): print its spi_encoder0
 * max_error_rate and n_errors, and if the rate is not already RHP_ERROR_RATE,
 * write it, read it back and save. Asked for 2026-12-21: after the 12-20
 * re-zero that drive stopped reporting a position (NaN on the Pi) and the
 * builder sees its encoder erroring. A bigger tolerance only lets a noisy
 * encoder keep its estimate; it does not make the reads any better.
 * After the save the drive goes quiet until motor power is cycled.
 */
#define CANCFG_RHP_ERROR_RATE 0   /* run 2026-12-21 01:05: 0.700 -> 0.900, read back, saved. Its encoder is NOT answering: raw frozen at 0, n_errors 1.86M in 7.5 min (every read) */
#define RHP_ERROR_RATE        0.9f
#define EP_VEL_LIMIT     396u
#define ANKLE_VEL_LIMIT  40.0f
#define EP_CONTROL_MODE  389u
#define EP_INPUT_MODE    390u
#define WANT_CONTROL     3u     /* POSITION_CONTROL */
#define WANT_INPUT       1u     /* PASSTHROUGH      */

/*
 * 1 = ZERO THE HIP ROLLS where they stand (node 2, on the buses in
 * HR_BUS_MASK), and save. Asked for 2026-12-05: both hip rolls read off zero with the robot held
 * in the zero pose. Hip roll reads a LOAD-side absolute SPI encoder
 * (load_encoder 5 = spi_encoder0, robot_config.c "confirmed 2026-11-22"), one
 * turn of it is one turn of the output, and the joint travels +/-16 deg - so,
 * unlike the ankles, a zero set here survives a power cycle (docs/ZEROING.md).
 *
 * Per drive, refusing rather than guessing at every step:
 *   1. print what the zero is made of: spi_encoder0.raw (0..1 of an output
 *      turn) read 20 times, its status and error count, and the
 *      pos_vel_mapper's config.offset, offset_valid, working_offset and scale,
 *      plus pos_estimate. A raw spread over 0.5 deg is a noisy encoder, and a
 *      zero taken from it would be wrong by the noise: nothing is written.
 *   2. load_encoder must be 5, and the axis IDLE - save_configuration refuses
 *      a running axis, and silently on this protocol.
 *   3. Set_Absolute_Position(0): the drive's own set_abs_pos, which computes
 *      the pos_vel_mapper offset from the raw reading. pos_estimate must then
 *      read within 0.2 deg of zero. config.offset is what save_configuration
 *      persists; if the drive put the new offset only in working_offset, it is
 *      copied into config.offset with offset_valid, and read back.
 *   4. save, wait for the reboot, read pos_estimate and config.offset again.
 *      Only a value read after the restart came from flash.
 *
 * Also printed: how far the joint can be from zero at power-up before the
 * raw reading wraps 1 -> 0. Past that the drive boots a full output turn
 * off, so it must be comfortably more than the joint's 16 deg of travel.
 *
 * It moves nothing. The robot must be HELD in the zero pose while this runs:
 * whatever pose it is in becomes zero.
 */
/*
 * RUN 2026-12-05:
 *   L hip_roll  raw 0.6615, 0.18 deg of jitter, read -3.08 deg -> zeroed,
 *               SAVED, +0.009 deg from flash after its reboot (+0.029 after a
 *               second one).
 *   R hip_roll  raw exactly 0.000000 on all 20 reads: its load encoder is NOT
 *               ANSWERING (an all-zero frame passes the AS5047P parity check,
 *               so the drive flags nothing), and its "+11.52 deg" was the
 *               stored offset alone. That run's spread check passed it - no
 *               change looks like no noise - so its offset went -0.968 -> 0
 *               and a save was sent, after which the drive did not come back
 *               to the bus. The stage now refuses a raw reading that never
 *               changes. Its zero is meaningless until the encoder answers;
 *               then set HR_BUS_MASK to the right leg only and run this again.
 */
#define CANCFG_ZERO_HIP_ROLLS 0

/*
 * 1 = BOTH KNEES (node 3): print why each last disarmed, then
 * spi_encoder0.config.max_error_rate -> 0.7 and input_mode -> PASSTHROUGH (1),
 * read back, save, and read back again after the reboot.
 *
 * 2026-12-05, every GAIT WALK stopped 2.3-2.5 s in: the right knee flipped
 * CLOSED_LOOP <-> IDLE every 100-200 ms, never moved, and the jam watch
 * stopped the run. Its drive had max_error_rate 0.005 again (the other six
 * 0.7, set 2026-11-25) - the setting under which a burst of bad SPI reads
 * declares the encoder lost and disarms. Both knees had also gone back to
 * input_mode 3 (POS_FILTER, 20 Hz) from the PASSTHROUGH fixed on 11-23: the
 * knee drives' saved config had been replaced since. Gains need nothing
 * here - the board sends its own on every arm.
 */
#define CANCFG_FIX_KNEES     0   /* run 2026-12-05 03:0x: both written, saved */

/*
 * 1 = JOG ONE DRIVE to an angle and HOLD it there - the one stage here that
 * ARMS. Asked for 2026-12-14: the right hip roll's ODrive offset had been set
 * at the wrong pose, so it reads zero where it is not; the builder wants it
 * moved to -10 deg (its own frame - the board's too, dir +1, ratio 1) to
 * check whether THAT is the true zero, before re-marking zero by hand.
 *
 * Nothing is saved. The ramp is a 3 s smoothstep (peak about 5 deg/s) on
 * PASSTHROUGH, with the board's own gains for the joint (g_drive_gains, not
 * saved), plus JOG_VEL_INT_GAIN. The target is absolute, so a board reset
 * re-ramps to the same place. It refuses to start outside JOG_START_MIN/MAX,
 * and unless its output encoder is live
 * (a frozen raw reading, the 2026-12-05 fault, makes closed loop blind). The
 * drive is sent IDLE and the stage stops commanding if the joint lags the
 * command by more than JOG_ABORT_ERR_DEG or leaves closed loop.
 *
 * It then holds the target indefinitely, printing once a second. To let go:
 * power the drive down, or reflash (the ROBOT firmware idles every drive).
 */
#define CANCFG_JOG           0   /* run 2026-12-14 evening: R hip roll +9.62 -> +12.46, released */
#define JOG_BUS              1u       /* right leg                                   */
#define JOG_NODE             2u       /* hip ROLL again (12-14 evening)             */
#define JOG_JOINT            5        /* NEXUS_J_R_HIP_ROLL, for its gains           */
/* Drive turns per joint turn: 26 since the right hip roll reads its MOTOR
   encoder (2026-12-14). Every angle below is the JOINT's, in the board's frame;
   the drive is commanded in motor turns. Its g_joint_dir is +1. */
#define JOG_RATIO            26.0f
/* The raw reading the frozen-encoder check samples: onboard_encoder0.raw (625)
   for a motor-encoder joint - its spi_encoder0 (665) is the dead one. */
#define JOG_RAW_EP           625u
/* After the hold settles, let go (IDLE) instead of holding for ever: the joint
   is not backdrivable, so it stays where it was put. */
#define JOG_RELEASE          1
#define JOG_TARGET_DEG       (+12.62f)  /* 12-14 evening: where it read after power-up, before an
                                          accept + BACK TO STANDING took it to 0 - the builder: put
                                          it back. (Earlier: -10 wrong way, +15, +20, +22 old frame.) */
#define JOG_START_MIN_DEG    (+6.0f)   /* it reads +9.62 now                        */
#define JOG_START_MAX_DEG    (+15.0f)  /* ... or the target, after a reset            */
#define JOG_RAMP_MS          6000u
/* A small integrator for this move only: P alone stopped 1.5 deg short of -10
   (0.06 Nm motor-side against friction and the leg). Not saved. */
#define JOG_VEL_INT_GAIN     0.077f   /* the 2.0 of a load-side joint, /26 for motor turns */

/*
 * 1 = once the jog has held its target for JOG_SETTLE_MS, MARK THAT POSE AS
 * ZERO on the drive and save (builder, 2026-12-14: +22 deg in the old frame
 * is the true zero). By the builder's recipe: spi_encoder0.raw averaged while
 * the joint is still held, pos_vel_mapper.config.offset = -raw (position = raw
 * + offset, as the left hip roll's zero of 2026-12-05 showed), offset_valid,
 * approx_init_pos = 0 with its valid flag (the boot pose picks the turn), and
 * controller.config.absolute_setpoints - then save_configuration. The
 * convention is CHECKED first: raw + the old offset must give the position
 * the drive reports now, or nothing is written. The axis goes IDLE before the
 * write: a closed loop whose position jumps 22 deg would chase the jump.
 */
#define JOG_MARK_ZERO        0   /* NOT this time: only move it back */

/*
 * 1 = MARK ZERO WHERE IT STANDS on drive JOG_BUS/JOG_NODE, no jog, nothing
 * armed: the same write and save as JOG_MARK_ZERO. 2026-12-14, the right hip
 * pitch: the builder says it is at zero and it reads -24 deg on the board
 * (+24 on the drive - its g_joint_dir is -1; zero is zero in both).
 */
/*
 * 1 = PRINT the encoder / velocity setup of the right hip roll (bus 1 node 2)
 * and, for comparison, the right ankle (bus 1 node 4), which already runs on
 * its commutation encoder. Read only. 2026-12-14: moving the right hip roll
 * off its dead load encoder onto the motor's onboard encoder.
 */
#define CANCFG_RHR_READ      0

/*
 * 1 = SWITCH the right hip roll onto its motor's onboard encoder, and zero it
 * where it stands. Asked for 2026-12-14: its load-side SPI encoder reads
 * exactly 0 (not answering) and the builder will not strip the robot to fix
 * it. Never moves the joint; refuses unless the axis is IDLE.
 *
 *   A (load_encoder still 5): load_encoder -> 13 (onboard, the commutation
 *     encoder already), commutation_vel_scale 1/(7 x 26) -> 1/7 - position is
 *     now MOTOR turns, and commutation velocity is electrical turns, 7 pole
 *     pairs; 1 would read 7x the speed and damp 7x - use_commutation_vel kept
 *     on, vel_limit x26 (it is in position units, so the same joint speed).
 *     Save.
 *   B (load_encoder 13): Set_Absolute_Position(0) here, config.offset = the
 *     working offset, offset_valid, approx_init_pos 0 + valid (at power-up the
 *     drive picks the motor turn nearest zero - so the joint must be within
 *     half a motor turn, +/-6.9 deg, of zero then), absolute_setpoints, and
 *     use_commutation_vel OFF with its scale back to 1 (the builder: velocity
 *     from the same motor encoder, as the right ankle runs). Save.
 *     Already reading zero with every flag set: nothing written.
 *
 * Safe to re-run after a drive that drops off the bus on its save is
 * power-cycled: each phase checks before it writes. The board then reads it
 * through g_joint_enc_ratio 26 (robot_config.c).
 */
#define CANCFG_RHR_SWITCH    0   /* run 2026-12-14 evening: re-zeroed at +13.02 of the morning zero, offset -0.250581, verified from flash */
/*
 * 1 = TELL the right hip roll drive where it really is, for this power-up
 * only (nothing saved). 2026-12-14: it was left at -7.249 deg (the Pi's joint
 * memory), past the +/-6.9 deg margin, and powered up one motor turn off at
 * +6.596. Acts only if the drive reads that one-turn signature to within
 * 0.4 deg - anything else means something else happened. Set_Absolute_Position
 * moves the working offset only; the saved offset stays the true zero.
 */
#define CANCFG_RHR_SESSION   0   /* run 2026-12-14: +6.625 -> -7.248 deg, session only */
#define RHR_TRUE_DEG         (-7.249f)
#define RHR_WRONG_DEG        (-7.249f + 360.0f / 26.0f)
#define CANCFG_MARK_ONLY     0   /* run 2026-12-14: R hip pitch, offset -0.756 -> +0.173624 */
#define JOG_SETTLE_MS        3000u
#define EP_PVM_APPROX_VALID  460u
#define EP_PVM_APPROX_POS    461u
#define EP_ABS_SETPOINTS     402u
#define EP_PVM_POS_ABS       451u
#define JOG_ABORT_ERR_DEG    4.0f
#define KN_NODE              3u
#define EP_DISARM_REASON     227u
#define EP_ACTIVE_ERRORS     226u
#define HR_BUS_MASK          0x2u   /* bit 0 = bus 0 (left), bit 1 = bus 1 (right) */
#define HR_NODE              2u
#define EP_CURRENT_STATE     232u
#define EP_POS_ESTIMATE      234u
#define EP_LOAD_ENCODER      294u
#define EP_PVM_WORKING_OFF   453u
#define EP_PVM_SCALE         457u
#define EP_PVM_OFFSET_VALID  458u
#define EP_PVM_OFFSET        459u
#define EP_SPI0_STATUS       664u
#define EP_SPI0_RAW          665u
#define EP_SPI0_N_ERRORS     668u
#define HR_RAW_SAMPLES       20u
#define HR_RAW_SPREAD_MAX    (0.5f / 360.0f)
#define HR_ZERO_TOL          (0.2f / 360.0f)

/*
 * Right hip roll (bus 1 node 2) only: its current limits were 5 A soft /
 * 16.5 A hard against the left hip roll's 14.8 / 29.24 on the same motor
 * (torque constant 0.0827 on both) - a third of the torque, by oversight.
 * Matched to the left, as the builder asked on 2026-11-23. Hard first, so the
 * soft limit is never written above it.
 */
#define EP_CURRENT_SOFT  325u
#define EP_CURRENT_HARD  326u
#define RHR_BUS          1u
#define RHR_NODE         2u
#define RHR_SOFT_A       14.8f
#define RHR_HARD_A       29.24f

/*
 * 1 = also call save_configuration, so the rates survive a power cycle.
 *
 * This REBOOTS every drive it touches. Each one drops off the bus for a
 * second or two and comes back, so it is not something to run while someone
 * is tracing a drive that is already missing - hence a switch of its own
 * rather than part of the write above.
 *
 * The reboot is also the only honest proof of persistence. A read-back
 * straight after the save would just be reading RAM, which already held the
 * value before the save; a read-back AFTER the drive has restarted can only
 * have come from flash. So the save stage waits for the heartbeat to return
 * and reads the three rates again on the other side of the restart.
 */
#define CANCFG_SAVE   1

/*
 * Which drives the write / zero / save stages touch. 0xFF = every drive seen.
 *
 * Saving REBOOTS a drive, so a run meant for one drive must not bounce the
 * other seven. 2026-11-22: only the right ankle (bus 1, node 4) still had the
 * factory rates (100 ms / 10 ms) - its save never completed the first time -
 * and its zero was 6.5 degrees off the pose the robot was standing in.
 */
#define CANCFG_ONLY_BUS    1u
#define CANCFG_ONLY_NODE   4u

/*
 * 1 = Set_Absolute_Position(0) on the targeted drive BEFORE the save, so the
 * save persists the new offset with the rates. ONLY for a drive whose encoder
 * is absolute over the joint's travel - a load-side encoder - and ONLY with
 * the robot held in the URDF zero pose. It moves nothing: it redefines where
 * zero is. See docs/ZEROING.md.
 */
#define CANCFG_ZERO_TARGET 1
#define CANCFG_SET_ABS_POS 0x019u

static uint8_t targeted(uint8_t bus, uint8_t node)
{
    return ((CANCFG_ONLY_BUS == 0xFFu) || (bus == CANCFG_ONLY_BUS)) &&
           ((CANCFG_ONLY_NODE == 0xFFu) || (node == CANCFG_ONLY_NODE));
}

#define EP_NODE_ID         282u
#define EP_HEARTBEAT_MS    284u
#define EP_ENCODER_MS      285u
#define EP_TORQUE_MS       290u
#define EP_SAVE_CONFIG     718u

/* What we want, once the endpoints are known. */
#define WANT_ENCODER_MS    1u
#define WANT_HEARTBEAT_MS  10u
#define WANT_TORQUE_MS     10u

static volatile uint8_t  s_sdo_got;
static volatile uint16_t s_sdo_ep;
static volatile uint32_t s_sdo_val;
static volatile uint8_t  s_ver_got;
static volatile uint8_t  s_ver[8];
static volatile uint32_t s_hb_seen[2];
static volatile uint32_t s_count[2][8][3];   /* [bus][node][0=hb 1=enc 2=torque] */
static volatile float    s_pos[2][8];        /* last Get_Encoder_Estimates position, turns */
static volatile uint8_t  s_axis_state[2][8]; /* from the heartbeat */
static volatile uint32_t s_axis_err[2][8];
static volatile float    s_tq_est[2][8];     /* Get_Torques torque_estimate */

static void start_bus(FDCAN_HandleTypeDef *h)
{
    FDCAN_FilterTypeDef f = {0};

    f.IdType       = FDCAN_STANDARD_ID;
    f.FilterIndex  = 0u;
    f.FilterType   = FDCAN_FILTER_RANGE;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID1    = 0x000u;
    f.FilterID2    = 0x7FFu;
    (void)HAL_FDCAN_ConfigFilter(h, &f);
    (void)HAL_FDCAN_ConfigGlobalFilter(h, FDCAN_REJECT, FDCAN_REJECT,
                                       FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
    (void)HAL_FDCAN_Start(h);
    (void)HAL_FDCAN_ActivateNotification(h, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0u);
}

/*
 * CLASSIC frames, not FD.
 *
 * A drive that is not configured for CAN-FD sees an FD frame as malformed and
 * flags an error - which is what happened when a probe frame went out as
 * FD+BRS and the drives changed colour. Every drive accepts classic frames
 * whatever its own FD setting is, so a query cannot repeat that.
 */
static void tx_classic(FDCAN_HandleTypeDef *h, uint32_t node, uint32_t cmd,
                       const uint8_t *data, uint32_t len)
{
    FDCAN_TxHeaderTypeDef tx = {0};
    uint8_t buf[8] = {0};

    if (len > 8u) { len = 8u; }
    if (data != 0) { memcpy(buf, data, len); }

    tx.Identifier          = (node << 5) | cmd;
    tx.IdType              = FDCAN_STANDARD_ID;
    tx.TxFrameType         = FDCAN_DATA_FRAME;
    tx.DataLength          = len;
    tx.FDFormat            = FDCAN_CLASSIC_CAN;
    tx.BitRateSwitch       = FDCAN_BRS_OFF;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    (void)HAL_FDCAN_AddMessageToTxFifoQ(h, &tx, buf);
}

void cancfg_on_rx(void *hfdcan)
{
    FDCAN_HandleTypeDef *h = (FDCAN_HandleTypeDef *)hfdcan;
    uint8_t bus = (h->Instance == FDCAN2) ? 1u : 0u;
    FDCAN_RxHeaderTypeDef hdr;
    uint8_t d[64];

    while (HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0) > 0u)
    {
        if (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &hdr, d) != HAL_OK) { return; }
        if (hdr.IdType != FDCAN_STANDARD_ID) { continue; }

        uint32_t cmd = hdr.Identifier & 0x1Fu;

        uint32_t n = (hdr.Identifier >> 5) & 0x1Fu;

        if (cmd == CANCFG_HEARTBEAT)
        {
            s_hb_seen[bus] |= 1u << n;
            if (n < 8u)
            {
                s_count[bus][n][0]++;
                s_axis_err[bus][n] = (uint32_t)d[0] | ((uint32_t)d[1] << 8)
                                   | ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
                s_axis_state[bus][n] = d[4];
            }
        }
        else if (cmd == 0x009u && n < 8u)
        {
            float pos;
            memcpy(&pos, d, sizeof(pos));
            s_pos[bus][n] = pos;
            s_count[bus][n][1]++;
        }
        else if (cmd == 0x01Cu && n < 8u)
        {
            float t;
            memcpy(&t, &d[4], sizeof(t));
            s_tq_est[bus][n] = t;
            s_count[bus][n][2]++;
        }
        else if (cmd == CANCFG_TX_SDO)
        {
            s_sdo_ep  = (uint16_t)((uint16_t)d[1] | ((uint16_t)d[2] << 8));
            s_sdo_val = (uint32_t)d[4] | ((uint32_t)d[5] << 8)
                      | ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24);
            s_sdo_got = 1u;
        }
        else if (cmd == CANCFG_GET_VERSION)
        {
            memcpy((void *)s_ver, d, 8u);
            s_ver_got = 1u;
        }
    }
}

/*
 * Pump the receive path for a fixed time, unconditionally.
 *
 * Needed because wait_flag() returns the instant its flag is set, and the
 * first version of the frame-count proof waited on s_ver_got - which the
 * version check had already set. The window was zero milliseconds, every
 * counter read 0, and it looked exactly like seven drives having gone silent
 * right after being written to. A measurement that cannot distinguish "no
 * frames" from "no time" is worse than none.
 */
static void pump_for(uint32_t ms)
{
    for (uint32_t i = 0u; i < ms; i++)
    {
        cancfg_on_rx(&hfdcan1);
        cancfg_on_rx(&hfdcan2);
        HAL_Delay(1);
    }
}

static uint8_t wait_flag(volatile uint8_t *flag, uint32_t ms)
{
    for (uint32_t i = 0u; i < ms; i++)
    {
        cancfg_on_rx(&hfdcan1);
        cancfg_on_rx(&hfdcan2);
        if (*flag) { return 1u; }
        HAL_Delay(1);
    }
    return 0u;
}

static uint8_t sdo_read_u32(FDCAN_HandleTypeDef *h, uint8_t node,
                            uint16_t ep, uint32_t *out)
{
    uint8_t d[8] = {0};

    d[0] = SDO_OP_READ;
    d[1] = (uint8_t)(ep & 0xFFu);
    d[2] = (uint8_t)(ep >> 8);

    s_sdo_got = 0u;
    tx_classic(h, node, CANCFG_RX_SDO, d, 8u);
    if (!wait_flag(&s_sdo_got, 50u)) { return 0u; }
    if (s_sdo_ep != ep) { return 0u; }
    *out = s_sdo_val;
    return 1u;
}

static uint8_t sdo_write_u32(FDCAN_HandleTypeDef *h, uint8_t node,
                             uint16_t ep, uint32_t v)
{
    uint8_t d[8] = {0};

    d[0] = SDO_OP_WRITE;
    d[1] = (uint8_t)(ep & 0xFFu);
    d[2] = (uint8_t)(ep >> 8);
    d[4] = (uint8_t)(v & 0xFFu);
    d[5] = (uint8_t)((v >> 8) & 0xFFu);
    d[6] = (uint8_t)((v >> 16) & 0xFFu);
    d[7] = (uint8_t)((v >> 24) & 0xFFu);

    tx_classic(h, node, CANCFG_RX_SDO, d, 8u);
    HAL_Delay(5);
    return 1u;
}

/*
 * Set one rate and prove it landed. A write is fire-and-forget on this
 * protocol, so the read-back is the only evidence - and reading back the
 * value we just sent is also what would catch a wrong endpoint id, because
 * the parameter that actually occupies that slot would not hold it.
 */
static uint8_t set_rate(FDCAN_HandleTypeDef *h, uint8_t node, uint16_t ep,
                        uint32_t want, const char *what)
{
    uint32_t before = 0u, after = 0u;
    uint8_t had = sdo_read_u32(h, node, ep, &before);

    if (!had)
    {
        printf("      %-22s ep %u: no reply to the read - not written\r\n",
               what, (unsigned)ep);
        return 0u;
    }
    if (before == want)
    {
        printf("      %-22s %lu ms already\r\n", what, (unsigned long)before);
        return 1u;
    }

    (void)sdo_write_u32(h, node, ep, want);
    if (!sdo_read_u32(h, node, ep, &after))
    {
        printf("      %-22s wrote %lu but the read-back failed\r\n",
               what, (unsigned long)want);
        return 0u;
    }
    printf("      %-22s %lu -> %lu ms  %s\r\n", what,
           (unsigned long)before, (unsigned long)after,
           (after == want) ? "ok" : "*** DID NOT TAKE ***");
    return (after == want) ? 1u : 0u;
}

#if CANCFG_WRITE && CANCFG_SAVE
/*
 * Save one drive's configuration and prove it stuck.
 *
 * save_configuration is a FUNCTION endpoint, not a parameter: the call is an
 * SDO write to its id and the payload is ignored. There is nothing to read
 * back from it, and the drive reboots rather than replying, so the only
 * sequence that means anything is: watch the heartbeat stop, watch it come
 * back, then re-read the parameters. Anything that reads 1/10/10 after the
 * drive has restarted was loaded from flash, because RAM did not survive.
 *
 * A drive refuses to save unless its axis is idle. Nothing here has ever
 * armed one, so that holds - but it is the reason a failure here would show
 * up as "rates did not persist" rather than as an error: the refusal is
 * silent on this protocol.
 */
static uint8_t save_node(FDCAN_HandleTypeDef *h, uint8_t bus, uint8_t node)
{
    uint8_t  d[8] = {0};
    uint32_t id = 0xFFFFFFFFu, enc = 0u, hb = 0u, tq = 0u;

    if (!sdo_read_u32(h, node, EP_NODE_ID, &id) || id != node)
    {
        printf("    bus %u node %u: node_id reads %lu - NOT SAVED\r\n",
               (unsigned)bus, (unsigned)node, (unsigned long)id);
        return 0u;
    }

    d[0] = SDO_OP_WRITE;
    d[1] = (uint8_t)(EP_SAVE_CONFIG & 0xFFu);
    d[2] = (uint8_t)(EP_SAVE_CONFIG >> 8);

    s_hb_seen[bus] &= ~(1u << node);
    tx_classic(h, node, CANCFG_RX_SDO, d, 8u);
    printf("    bus %u node %u: saving", (unsigned)bus, (unsigned)node);

    /* Give it a moment to actually go down, so that seeing the heartbeat is
       evidence of a restart and not of a save that never happened. */
    pump_for(200u);
    s_hb_seen[bus] &= ~(1u << node);

    /*
     * 30 s, because 10 s was not enough and that mattered. The first run of
     * this reported "DID NOT COME BACK" for every drive it reached, which
     * reads like seven bricked drives; a read-only scan afterwards found them
     * all idle, error-free and sending at the new rates. They were simply
     * still erasing and rebooting. An erase-and-reboot is one of the few
     * things on this robot that genuinely takes tens of seconds, and a
     * diagnostic that cries brick on a drive that is merely busy is worse
     * than one that says nothing.
     */
    uint32_t waited = 0u;
    while ((s_hb_seen[bus] & (1u << node)) == 0u && waited < 30000u)
    {
        pump_for(100u);
        waited += 100u;
    }
    if ((s_hb_seen[bus] & (1u << node)) == 0u)
    {
        printf(" - no heartbeat yet after %lu ms. It is probably still\r\n"
               "      rebooting; re-run CAN_SCAN in a minute before assuming\r\n"
               "      anything is wrong with it.\r\n", (unsigned long)waited);
        return 0u;
    }
    printf(" - back after %lu ms", (unsigned long)waited);

    /* Let the CAN stack settle before asking it questions. */
    pump_for(500u);

    uint8_t ok = sdo_read_u32(h, node, EP_ENCODER_MS,   &enc)
              && sdo_read_u32(h, node, EP_HEARTBEAT_MS, &hb)
              && sdo_read_u32(h, node, EP_TORQUE_MS,    &tq);
    if (!ok)
    {
        printf(", but it will not answer an SDO read\r\n");
        return 0u;
    }

    uint8_t good = (enc == WANT_ENCODER_MS) && (hb == WANT_HEARTBEAT_MS)
                && (tq == WANT_TORQUE_MS);
    printf(", from flash: enc=%lu hb=%lu torque=%lu  %s\r\n",
           (unsigned long)enc, (unsigned long)hb, (unsigned long)tq,
           good ? "PERSISTED" : "*** NOT WHAT WE WROTE ***");
    printf("      position after the reboot: %+.5f turns (%+.2f deg)\r\n",
           (double)s_pos[bus][node], (double)(s_pos[bus][node] * 360.0f));
    return good;
}
#endif

static uint8_t check_version(FDCAN_HandleTypeDef *h, uint8_t node)
{
    s_ver_got = 0u;
    tx_classic(h, node, CANCFG_GET_VERSION, 0, 0u);
    if (!wait_flag(&s_ver_got, 250u))
    {
        printf("    node %u: no Get_Version reply\r\n", (unsigned)node);
        return 0u;
    }
    unsigned line = s_ver[1], hw = s_ver[2], var = s_ver[3];
    unsigned maj = s_ver[4], min = s_ver[5], rev = s_ver[6];
    uint8_t ok = (line == EXPECT_HW_LINE) && (hw == EXPECT_HW_VER)
              && (maj == EXPECT_FW_MAJOR) && (min == EXPECT_FW_MINOR)
              && (rev == EXPECT_FW_REV);
    printf("    node %u: hw %u.%u.%u  fw %u.%u.%u  %s\r\n",
           (unsigned)node, line, hw, var, maj, min, rev,
           ok ? "matches the tree's endpoint ids"
              : "*** DIFFERENT FIRMWARE - endpoint ids in this repo do not apply ***");
    return ok;
}

void cancfg_init(void)
{
    memset((void *)s_hb_seen, 0, sizeof(s_hb_seen));
    start_bus(&hfdcan1);
    start_bus(&hfdcan2);
    printf("CAN CONFIG mode: Get_Version and SDO only. "
           "No axis state is ever commanded.\r\n");
#if CANCFG_WRITE
    printf("*** WRITES ENABLED ***\r\n");
#else
    printf("Writes are DISABLED (CANCFG_WRITE 0): this run only reads.\r\n");
#endif
}

#if CANCFG_DUMP
typedef enum { T_U8, T_U32, T_F32, T_BOOL } ep_type_t;
typedef struct { uint16_t ep; ep_type_t t; const char *name; } ep_desc_t;

static const ep_desc_t s_dump[] = {
    {  43u, T_U32,  "system_stats.uptime (ms since boot)" },
    { 232u, T_U8,   "current_state (8=closed loop)" },
    { 226u, T_U32,  "active_errors" },
    { 227u, T_U32,  "disarm_reason" },
    /* 2026-12-06: after the right leg was taken apart, its knee dropped to
       IDLE every 50-100 ms with no active error and its hip roll's encoder
       read 0. Why a drive last disarmed, in full, and how its output
       encoder is wired. */
    { 228u, T_U32,  "detailed_disarm_reason" },
    { 540u, T_U8,   "procedure_result" },
    { 230u, T_U32,  "last_drv_fault" },
    { 254u, T_BOOL, "enable_watchdog" },
    { 253u, T_F32,  "watchdog_timeout [s]" },
    { 670u, T_U8,   "spi_encoder0.config.ncs_gpio" },
    { 674u, T_U32,  "spi_encoder0.config.baudrate" },
    { 665u, T_F32,  "spi_encoder0.raw" },
    { 389u, T_U8,   "control_mode (3=position)" },
    { 390u, T_U8,   "input_mode (1=passthrough)" },
    { 391u, T_F32,  "pos_gain" },
    { 392u, T_F32,  "vel_gain" },
    { 393u, T_F32,  "vel_integrator_gain" },
    { 396u, T_F32,  "vel_limit [turn/s]" },
    { 383u, T_BOOL, "enable_vel_limit" },
    { 397u, T_F32,  "vel_limit_tolerance" },
    { 409u, T_F32,  "input_filter_bandwidth" },
    { 408u, T_F32,  "inertia" },
    { 402u, T_BOOL, "absolute_setpoints" },
    { 400u, T_BOOL, "circular_setpoints" },
    { 325u, T_F32,  "motor.current_soft_max [A]" },
    { 326u, T_F32,  "motor.current_hard_max [A]" },
    { 312u, T_F32,  "motor.torque_constant [Nm/A]" },
    { 304u, T_F32,  "torque_soft_min [Nm]" },
    { 305u, T_F32,  "torque_soft_max [Nm]" },
    { 294u, T_U8,   "load_encoder" },
    { 295u, T_U8,   "commutation_encoder" },
    { 234u, T_F32,  "pos_estimate [turn]" },
    /* Encoder inputs (2026-11-25: the left knee's position reads glitched by
       interference; which input each drive uses and how many bad reads it
       will tolerate). load_encoder: 5/6/7 = spi_encoder0/1/2, 10-12 = rs485,
       13 = onboard. */
    { 289u, T_U32,  "can.bus_voltage_msg_rate_ms" },
    {   1u, T_F32,  "vbus_voltage [V]" },
    {   2u, T_F32,  "ibus [A]" },
    { 671u, T_U8,   "spi_encoder0.config.mode" },
    { 673u, T_F32,  "spi_encoder0.config.max_error_rate" },
    { 668u, T_U32,  "spi_encoder0.n_errors" },
    { 664u, T_U8,   "spi_encoder0.status" },
    { 687u, T_U8,   "spi_encoder1.config.mode" },
    { 689u, T_F32,  "spi_encoder1.config.max_error_rate" },
    { 684u, T_U32,  "spi_encoder1.n_errors" },
    { 632u, T_U8,   "rs485_encoder_group0.config.mode" },
    { 633u, T_F32,  "rs485_encoder_group0.config.max_error_rate" },
};

static const char *const s_joint[2][4] = {
    { "L hip_pitch", "L hip_roll", "L knee", "L ankle" },
    { "R hip_pitch", "R hip_roll", "R knee", "R ankle" },
};

static void dump_all(void)
{
    printf("\r\n=== READ-ONLY drive config dump (CANCFG_DUMP) - nothing is written ===\r\n");
    for (uint8_t bus = 0u; bus < 2u; bus++)
    {
        FDCAN_HandleTypeDef *h = (bus == 0u) ? &hfdcan1 : &hfdcan2;

        for (uint8_t node = 1u; node <= 4u; node++)
        {
            uint32_t id = 0xFFFFFFFFu;

            printf("\r\n-- bus %u node %u  %s --\r\n", (unsigned)bus, (unsigned)node,
                   s_joint[bus][node - 1u]);
            if ((s_hb_seen[bus] & (1u << node)) == 0u)
            {
                printf("   no heartbeat - skipped\r\n");
                continue;
            }
            if (!sdo_read_u32(h, node, EP_NODE_ID, &id) || id != node)
            {
                printf("   node_id reads %lu - wrong subtree, skipped\r\n", (unsigned long)id);
                continue;
            }
            for (unsigned i = 0u; i < sizeof(s_dump) / sizeof(s_dump[0]); i++)
            {
                uint32_t v = 0u;

                if (!sdo_read_u32(h, node, s_dump[i].ep, &v))
                {
                    printf("   %-34s (no reply)\r\n", s_dump[i].name);
                    continue;
                }
                switch (s_dump[i].t)
                {
                case T_F32:
                {
                    float f;
                    memcpy(&f, &v, sizeof(f));
                    printf("   %-34s %.6g\r\n", s_dump[i].name, (double)f);
                    break;
                }
                case T_U8:   printf("   %-34s %lu\r\n", s_dump[i].name, (unsigned long)(v & 0xFFu)); break;
                case T_BOOL: printf("   %-34s %s\r\n", s_dump[i].name, (v & 0xFFu) ? "true" : "false"); break;
                default:
                    if (s_dump[i].ep == 43u) { printf("   %-34s %lu  (%.1f min)\r\n", s_dump[i].name, (unsigned long)v, (double)v / 60000.0); }
                    else { printf("   %-34s 0x%08lX\r\n", s_dump[i].name, (unsigned long)v); }
                    break;
                }
                HAL_Delay(2);   /* the console is asynchronous; do not outrun it */
            }
        }
    }
    printf("\r\n=== dump done. Nothing was written. ===\r\n");
}
#endif

#if CANCFG_DUMP && CANCFG_FIX_MODES
static uint8_t read_modes(FDCAN_HandleTypeDef *h, uint8_t node, uint32_t *cm, uint32_t *im)
{
    return sdo_read_u32(h, node, EP_CONTROL_MODE, cm) && sdo_read_u32(h, node, EP_INPUT_MODE, im);
}

static uint32_t f2u(float f) { uint32_t u; memcpy(&u, &f, sizeof(u)); return u; }
static float    u2f(uint32_t u) { float f; memcpy(&f, &u, sizeof(f)); return f; }

/* 1 = the right hip roll's limits now read 14.8 / 29.24 A. */
static uint8_t fix_rhr_current(FDCAN_HandleTypeDef *h)
{
    uint32_t s0 = 0u, h0 = 0u, s1 = 0u, h1 = 0u;

    if (!sdo_read_u32(h, RHR_NODE, EP_CURRENT_SOFT, &s0) || !sdo_read_u32(h, RHR_NODE, EP_CURRENT_HARD, &h0))
    {
        printf("    R hip_roll current: cannot read - not written\r\n");
        return 0u;
    }
    (void)sdo_write_u32(h, RHR_NODE, EP_CURRENT_HARD, f2u(RHR_HARD_A));
    (void)sdo_write_u32(h, RHR_NODE, EP_CURRENT_SOFT, f2u(RHR_SOFT_A));
    uint8_t ok = sdo_read_u32(h, RHR_NODE, EP_CURRENT_SOFT, &s1) && sdo_read_u32(h, RHR_NODE, EP_CURRENT_HARD, &h1);
    ok = ok && (u2f(s1) == RHR_SOFT_A) && (u2f(h1) == RHR_HARD_A);
    printf("    R hip_roll current soft %.2f -> %.2f A, hard %.2f -> %.2f A %s\r\n",
           (double)u2f(s0), (double)u2f(s1), (double)u2f(h0), (double)u2f(h1),
           ok ? "read back ok" : "*** DID NOT TAKE ***");
    return ok;
}

static void fix_modes(void)
{
    printf("\r\n=== modes -> POSITION_CONTROL (3) + PASSTHROUGH (1). Nothing is armed. ===\r\n");
    for (uint8_t bus = 0u; bus < 2u; bus++)
    {
        FDCAN_HandleTypeDef *h = (bus == 0u) ? &hfdcan1 : &hfdcan2;

        for (uint8_t node = 1u; node <= 4u; node++)
        {
            uint32_t id = 0xFFFFFFFFu, cm = 0u, im = 0u;

            if ((s_hb_seen[bus] & (1u << node)) == 0u) { continue; }
            if (!sdo_read_u32(h, node, EP_NODE_ID, &id) || id != node || !read_modes(h, node, &cm, &im))
            {
                printf("    bus %u node %u: cannot read it - SKIPPED\r\n", (unsigned)bus, (unsigned)node);
                continue;
            }
            cm &= 0xFFu; im &= 0xFFu;
            uint8_t rhr = (bus == RHR_BUS) && (node == RHR_NODE);
            if (rhr && !fix_rhr_current(h))
            {
                printf("    bus %u node %u: current limits not confirmed - NOTHING saved on it\r\n",
                       (unsigned)bus, (unsigned)node);
                continue;
            }
            if (cm == WANT_CONTROL && im == WANT_INPUT && !rhr)
            {
                printf("    bus %u node %u: already 3/1\r\n", (unsigned)bus, (unsigned)node);
                continue;
            }
            /* Input mode first: never leave a drive in position control with
               a velocity-ramp input mode, even for a few milliseconds. */
            (void)sdo_write_u32(h, node, EP_INPUT_MODE, WANT_INPUT);
            (void)sdo_write_u32(h, node, EP_CONTROL_MODE, WANT_CONTROL);
            uint32_t cm2 = 0u, im2 = 0u;
            if (!read_modes(h, node, &cm2, &im2) || (cm2 & 0xFFu) != WANT_CONTROL || (im2 & 0xFFu) != WANT_INPUT)
            {
                printf("    bus %u node %u: %lu/%lu -> wrote, read back %lu/%lu - *** DID NOT TAKE, not saved ***\r\n",
                       (unsigned)bus, (unsigned)node, (unsigned long)cm, (unsigned long)im,
                       (unsigned long)(cm2 & 0xFFu), (unsigned long)(im2 & 0xFFu));
                continue;
            }
            printf("    bus %u node %u: %lu/%lu -> 3/1, read back ok\r\n",
                   (unsigned)bus, (unsigned)node, (unsigned long)cm, (unsigned long)im);
            if (save_node(h, bus, node))
            {
                uint32_t cm3 = 0u, im3 = 0u;
                uint8_t ok = read_modes(h, node, &cm3, &im3);
                printf("    bus %u node %u: after the reboot %lu/%lu %s\r\n", (unsigned)bus, (unsigned)node,
                       (unsigned long)(cm3 & 0xFFu), (unsigned long)(im3 & 0xFFu),
                       (ok && (cm3 & 0xFFu) == WANT_CONTROL && (im3 & 0xFFu) == WANT_INPUT)
                       ? "- SAVED" : "*** NOT PERSISTED ***");
                if (rhr)
                {
                    uint32_t s2 = 0u, h2 = 0u;
                    (void)sdo_read_u32(h, node, EP_CURRENT_SOFT, &s2);
                    (void)sdo_read_u32(h, node, EP_CURRENT_HARD, &h2);
                    printf("    R hip_roll after the reboot: current soft %.2f / hard %.2f A %s\r\n",
                           (double)u2f(s2), (double)u2f(h2),
                           (u2f(s2) == RHR_SOFT_A && u2f(h2) == RHR_HARD_A) ? "- SAVED" : "*** NOT PERSISTED ***");
                }
            }
        }
    }
    printf("\r\n=== modes done ===\r\n");
}
#endif

#if CANCFG_DUMP && CANCFG_ZERO_HIP_ROLLS
static float hr_f(uint32_t u) { float f; memcpy(&f, &u, sizeof(f)); return f; }
static uint32_t hr_u(float f) { uint32_t u; memcpy(&u, &f, sizeof(u)); return u; }

/* Read a float endpoint; NAN when the drive does not answer. */
static float hr_read_f(FDCAN_HandleTypeDef *h, uint16_t ep)
{
    uint32_t v = 0u;
    return sdo_read_u32(h, HR_NODE, ep, &v) ? hr_f(v) : __builtin_nanf("");
}

/* What makes up the zero, printed the same way before and after. */
static void hr_print(FDCAN_HandleTypeDef *h, const char *when)
{
    uint32_t valid = 0u;
    uint8_t  ok = sdo_read_u32(h, HR_NODE, EP_PVM_OFFSET_VALID, &valid);
    float off  = hr_read_f(h, EP_PVM_OFFSET);
    float work = hr_read_f(h, EP_PVM_WORKING_OFF);
    float pos  = hr_read_f(h, EP_POS_ESTIMATE);
    float raw  = hr_read_f(h, EP_SPI0_RAW);

    printf("      %-7s raw %.6f  config.offset %+.6f (valid %s)  working_offset %+.6f\r\n"
           "              pos_estimate %+.6f turns = %+.3f deg\r\n",
           when, (double)raw, (double)off, ok ? ((valid & 0xFFu) ? "yes" : "NO") : "?",
           (double)work, (double)pos, (double)(pos * 360.0f));
}

/* save_configuration, then wait for the reboot - see save_node() for why
   the heartbeat has to go away and come back before anything is believed. */
static uint8_t hr_save(FDCAN_HandleTypeDef *h, uint8_t bus)
{
    uint8_t d[8] = { 0 };
    d[0] = SDO_OP_WRITE;
    d[1] = (uint8_t)(EP_SAVE_CONFIG & 0xFFu);
    d[2] = (uint8_t)(EP_SAVE_CONFIG >> 8);
    tx_classic(h, HR_NODE, CANCFG_RX_SDO, d, 8u);
    printf("      saving");
    pump_for(200u);
    s_hb_seen[bus] &= ~(1u << HR_NODE);
    uint32_t waited = 0u;
    while ((s_hb_seen[bus] & (1u << HR_NODE)) == 0u && waited < 30000u)
    {
        pump_for(100u);
        waited += 100u;
    }
    if ((s_hb_seen[bus] & (1u << HR_NODE)) == 0u)
    {
        printf(" - no heartbeat after %lu ms. Probably still rebooting: re-run\r\n"
               "      this mode, robot still in the zero pose, before assuming anything.\r\n",
               (unsigned long)waited);
        return 0u;
    }
    printf(" - back after %lu ms\r\n", (unsigned long)waited);
    pump_for(500u);
    return 1u;
}

static void zero_hip_rolls(void)
{
    printf("\r\n=== ZERO HIP ROLLS where they stand (node %u, bus mask 0x%X). Nothing is armed. ===\r\n",
           (unsigned)HR_NODE, (unsigned)HR_BUS_MASK);
    for (uint8_t bus = 0u; bus < 2u; bus++)
    {
        FDCAN_HandleTypeDef *h = (bus == 0u) ? &hfdcan1 : &hfdcan2;
        const char *name = s_joint[bus][HR_NODE - 1u];
        if ((HR_BUS_MASK & (1u << bus)) == 0u) { continue; }
        uint32_t id = 0xFFFFFFFFu, load = 0u, state = 0u, st = 0u, nerr = 0u;

        printf("\r\n  -- %s (bus %u node %u) --\r\n", name, (unsigned)bus, (unsigned)HR_NODE);
        if ((s_hb_seen[bus] & (1u << HR_NODE)) == 0u
            || !sdo_read_u32(h, HR_NODE, EP_NODE_ID, &id) || id != HR_NODE)
        {
            printf("      not answering (node_id %lu) - SKIPPED\r\n", (unsigned long)id);
            continue;
        }

        /* 1. The raw encoder, twenty times. Spread is taken around the first
              reading with the 1 -> 0 wrap folded out, so a joint sitting on
              the wrap does not look like a full turn of noise. */
        float r0 = hr_read_f(h, EP_SPI0_RAW), lo = 0.0f, hi = 0.0f, sum = 0.0f;
        uint32_t got = 0u, same = 0u;
        for (uint32_t i = 0u; i < HR_RAW_SAMPLES; i++)
        {
            float r = hr_read_f(h, EP_SPI0_RAW);
            if (r != r) { continue; }
            same += (r == r0) ? 1u : 0u;
            float dlt = r - r0;
            dlt -= (float)(int)(dlt + ((dlt >= 0.0f) ? 0.5f : -0.5f));
            lo = (dlt < lo) ? dlt : lo;
            hi = (dlt > hi) ? dlt : hi;
            sum += dlt;
            got++;
            HAL_Delay(5);
        }
        (void)sdo_read_u32(h, HR_NODE, EP_SPI0_STATUS, &st);
        (void)sdo_read_u32(h, HR_NODE, EP_SPI0_N_ERRORS, &nerr);
        float raw_mean = r0 + ((got > 0u) ? sum / (float)got : 0.0f);
        printf("      spi_encoder0.raw  mean %.6f over %lu reads, spread %.3f deg, "
               "status %lu, n_errors %lu\r\n",
               (double)raw_mean, (unsigned long)got, (double)((hi - lo) * 360.0f),
               (unsigned long)(st & 0xFFu), (unsigned long)nerr);
        printf("      pos_vel_mapper.config.scale %.6f\r\n", (double)hr_read_f(h, EP_PVM_SCALE));
        hr_print(h, "before");

        if (r0 != r0 || got < HR_RAW_SAMPLES / 2u)
        {
            printf("      *** the raw encoder does not answer reliably - NOT ZEROED ***\r\n");
            continue;
        }
        if (same == got)
        {
            /* A live AS5047P on a 14-bit read jitters by a count or more over
               twenty reads. Not one change is a sensor that is not answering -
               all-zero frames pass its parity check, so the drive flags
               nothing. 2026-12-05: the right hip roll, raw exactly 0. */
            printf("      *** raw reads %.6f on all %lu reads, not one count of jitter: the\r\n"
                   "          encoder is not answering (unplugged, unpowered, MISO stuck).\r\n"
                   "          Its position is fiction - DO NOT ARM this joint. NOT ZEROED ***\r\n",
                   (double)r0, (unsigned long)got);
            continue;
        }
        if ((hi - lo) > HR_RAW_SPREAD_MAX)
        {
            printf("      *** raw spread over %.1f deg: a noisy encoder - NOT ZEROED ***\r\n",
                   (double)(HR_RAW_SPREAD_MAX * 360.0f));
            continue;
        }

        {
            float p0 = hr_read_f(h, EP_POS_ESTIMATE);
            if (p0 == p0 && fabsf(p0) < HR_ZERO_TOL)
            {
                printf("      already reads %+.3f deg - zero holds, nothing written\r\n",
                       (double)(p0 * 360.0f));
                continue;
            }
        }

        /* 2. Load-side encoder, axis idle. */
        if (!sdo_read_u32(h, HR_NODE, EP_LOAD_ENCODER, &load) || (load & 0xFFu) != 5u)
        {
            printf("      *** load_encoder is %lu, not 5 (spi_encoder0): this zero would not\r\n"
                   "          be the output shaft's - NOT ZEROED ***\r\n", (unsigned long)(load & 0xFFu));
            continue;
        }
        if (!sdo_read_u32(h, HR_NODE, EP_CURRENT_STATE, &state) || (state & 0xFFu) != 1u)
        {
            printf("      *** axis state %lu, not IDLE (1): the drive would refuse the save -\r\n"
                   "          power-cycle the drives so they boot idle, and re-run. NOT ZEROED ***\r\n",
                   (unsigned long)(state & 0xFFu));
            continue;
        }

        /* 3. The drive computes the offset itself. */
        uint8_t z[4];
        float zero = 0.0f;
        memcpy(z, &zero, sizeof(z));
        tx_classic(h, HR_NODE, CANCFG_SET_ABS_POS, z, 4u);
        pump_for(100u);

        float pos  = hr_read_f(h, EP_POS_ESTIMATE);
        float work = hr_read_f(h, EP_PVM_WORKING_OFF);
        float off  = hr_read_f(h, EP_PVM_OFFSET);
        if (pos != pos || fabsf(pos) > HR_ZERO_TOL)
        {
            printf("      *** Set_Absolute_Position(0) left pos_estimate at %+.4f deg - NOT SAVED ***\r\n",
                   (double)(pos * 360.0f));
            continue;
        }
        if (work == work && off == off && fabsf(work - off) > 1e-6f)
        {
            /* The drive moved only the working offset; put it where the save
               will find it. */
            (void)sdo_write_u32(h, HR_NODE, EP_PVM_OFFSET, hr_u(work));
            (void)sdo_write_u32(h, HR_NODE, EP_PVM_OFFSET_VALID, 1u);
            off = hr_read_f(h, EP_PVM_OFFSET);
            if (off != off || fabsf(off - work) > 1e-6f)
            {
                printf("      *** config.offset did not take the working offset - NOT SAVED ***\r\n");
                continue;
            }
            printf("      config.offset set to the working offset %+.6f\r\n", (double)work);
        }
        hr_print(h, "zeroed");

        /* Power-up margin: raw at zero, distance to the 0/1 wrap. */
        float to_wrap = (raw_mean < 0.5f) ? raw_mean : (1.0f - raw_mean);
        printf("      at zero the raw reading is %.1f deg from its wrap: the joint must be\r\n"
               "      within %.1f deg of zero at power-up %s\r\n",
               (double)(to_wrap * 360.0f), (double)(to_wrap * 360.0f),
               (to_wrap * 360.0f > 25.0f) ? "(ok: travel is 16 deg)"
                                          : "*** LESS THAN ~25 DEG - a boot past it reads a turn off ***");

        /* 4. Persist, then believe only what comes back from flash. */
        if (!hr_save(h, bus)) { continue; }
        float pos2 = hr_read_f(h, EP_POS_ESTIMATE);
        hr_print(h, "reboot");
        printf("      %s: %s\r\n", name,
               (pos2 == pos2 && fabsf(pos2) < HR_ZERO_TOL)
                   ? "ZERO SAVED - reads zero from flash after the reboot"
                   : "*** NOT ZERO AFTER THE REBOOT - the zero did not persist ***");
    }
    printf("\r\n=== hip roll zero done. Reflash the ROBOT firmware (build-robot) to walk. ===\r\n");
}
#endif

#if CANCFG_DUMP && CANCFG_FIX_KNEES
static void fix_knees(void)
{
    printf("\r\n=== KNEES: error rate -> 0.7, input_mode -> PASSTHROUGH, save. Nothing is armed. ===\r\n");
    for (uint8_t bus = 0u; bus < 2u; bus++)
    {
        FDCAN_HandleTypeDef *h = (bus == 0u) ? &hfdcan1 : &hfdcan2;
        const char *name = s_joint[bus][KN_NODE - 1u];
        uint32_t id = 0xFFFFFFFFu, dr = 0u, ae = 0u, im = 0u, st = 0u, er0 = 0u, er1 = 0u;
        float f07 = 0.7f, fr;
        uint32_t u07;
        memcpy(&u07, &f07, sizeof(u07));

        printf("\r\n  -- %s (bus %u node %u) --\r\n", name, (unsigned)bus, (unsigned)KN_NODE);
        if ((s_hb_seen[bus] & (1u << KN_NODE)) == 0u
            || !sdo_read_u32(h, KN_NODE, EP_NODE_ID, &id) || id != KN_NODE)
        {
            printf("      not answering - SKIPPED\r\n");
            continue;
        }
        (void)sdo_read_u32(h, KN_NODE, EP_DISARM_REASON, &dr);
        (void)sdo_read_u32(h, KN_NODE, EP_ACTIVE_ERRORS, &ae);
        (void)sdo_read_u32(h, KN_NODE, EP_INPUT_MODE, &im);
        (void)sdo_read_u32(h, KN_NODE, EP_SPI0_MAX_ERROR_RATE, &er0);
        (void)sdo_read_u32(h, KN_NODE, EP_SPI0_N_ERRORS, &st);
        memcpy(&fr, &er0, sizeof(fr));
        printf("      last disarm_reason 0x%08lX  active_errors 0x%08lX  spi n_errors %lu\r\n"
               "      before: max_error_rate %.3f  input_mode %lu\r\n",
               (unsigned long)dr, (unsigned long)ae, (unsigned long)st, (double)fr,
               (unsigned long)(im & 0xFFu));

        if (!sdo_read_u32(h, KN_NODE, EP_CURRENT_STATE, &st) || (st & 0xFFu) != 1u)
        {
            printf("      *** not IDLE (%lu): the save would be refused - NOT CHANGED ***\r\n",
                   (unsigned long)(st & 0xFFu));
            continue;
        }
        (void)sdo_write_u32(h, KN_NODE, EP_SPI0_MAX_ERROR_RATE, u07);
        (void)sdo_write_u32(h, KN_NODE, EP_INPUT_MODE, WANT_INPUT);
        if (!sdo_read_u32(h, KN_NODE, EP_SPI0_MAX_ERROR_RATE, &er1) || er1 != u07
            || !sdo_read_u32(h, KN_NODE, EP_INPUT_MODE, &im) || (im & 0xFFu) != WANT_INPUT)
        {
            printf("      *** the writes did not take - NOT SAVED ***\r\n");
            continue;
        }
        printf("      written: max_error_rate 0.700, input_mode 1 - read back ok\r\n");

        uint8_t d[8] = { 0 };
        d[0] = SDO_OP_WRITE;
        d[1] = (uint8_t)(EP_SAVE_CONFIG & 0xFFu);
        d[2] = (uint8_t)(EP_SAVE_CONFIG >> 8);
        tx_classic(h, KN_NODE, CANCFG_RX_SDO, d, 8u);
        printf("      saving");
        pump_for(200u);
        s_hb_seen[bus] &= ~(1u << KN_NODE);
        uint32_t waited = 0u;
        while ((s_hb_seen[bus] & (1u << KN_NODE)) == 0u && waited < 45000u)
        {
            pump_for(100u);
            waited += 100u;
        }
        if ((s_hb_seen[bus] & (1u << KN_NODE)) == 0u)
        {
            printf(" - no heartbeat after %lu ms: power-cycle the motors, then check\r\n",
                   (unsigned long)waited);
            continue;
        }
        pump_for(500u);
        er1 = 0u; im = 0u;
        uint8_t ok = sdo_read_u32(h, KN_NODE, EP_SPI0_MAX_ERROR_RATE, &er1)
                  && sdo_read_u32(h, KN_NODE, EP_INPUT_MODE, &im);
        printf(" - back after %lu ms: %s\r\n", (unsigned long)waited,
               (ok && er1 == u07 && (im & 0xFFu) == WANT_INPUT)
                   ? "SAVED - 0.7 and PASSTHROUGH read back from flash"
                   : "*** NOT WHAT WE WROTE after the reboot ***");
    }
    printf("\r\n=== knees done. Reflash the ROBOT firmware (build-robot). ===\r\n");
}
#endif


#if CANCFG_DUMP && (CANCFG_JOG || CANCFG_MARK_ONLY)
__attribute__((unused)) static void jog_send_f32(FDCAN_HandleTypeDef *h, uint32_t cmd, float a, float b, uint32_t len)
{
    uint8_t d[8] = {0};
    memcpy(&d[0], &a, 4);
    memcpy(&d[4], &b, 4);
    tx_classic(h, JOG_NODE, cmd, d, len);
}

static void jog_state(FDCAN_HandleTypeDef *h, uint32_t state)
{
    uint8_t d[4] = { (uint8_t)state, 0, 0, 0 };
    tx_classic(h, JOG_NODE, 0x007u, d, 4u);
}

__attribute__((unused)) static void jog_input_pos(FDCAN_HandleTypeDef *h, float turns)
{
    uint8_t d[8] = {0};             /* vel_ff and torque_ff zero */
    memcpy(&d[0], &turns, 4);
    tx_classic(h, JOG_NODE, 0x00Cu, d, 8u);
}

__attribute__((unused)) static void jog_abort(FDCAN_HandleTypeDef *h, const char *why)
{
    jog_state(h, 1u);               /* IDLE */
    pump_for(50u);
    jog_state(h, 1u);
    printf("\r\n  *** JOG ABORTED: %s. Drive sent IDLE - it is limp now. ***\r\n", why);
}


#if JOG_MARK_ZERO || CANCFG_MARK_ONLY
static float jog_read_f(FDCAN_HandleTypeDef *h, uint16_t ep)
{
    uint32_t v = 0u; float f;
    if (!sdo_read_u32(h, JOG_NODE, ep, &v)) { return NAN; }
    memcpy(&f, &v, sizeof(f));
    return f;
}

static uint32_t jog_read_u(FDCAN_HandleTypeDef *h, uint16_t ep)
{
    uint32_t v = 0xFFFFFFFFu;
    (void)sdo_read_u32(h, JOG_NODE, ep, &v);
    return v;
}

static float wrap_half(float t)    /* into [-0.5, 0.5) turns */
{
    t -= floorf(t + 0.5f);
    return t;
}

static void jog_print_cfg(FDCAN_HandleTypeDef *h, const char *when)
{
    printf("  [%s] pos_estimate %+.3f deg, pos_abs %+.3f deg, raw %.6f, offset %+.6f valid %lu, "
           "approx_init_pos %+.4f valid %lu, absolute_setpoints %lu, axis state %lu\r\n",
           when, (double)(jog_read_f(h, EP_POS_ESTIMATE) * 360.0f),
           (double)(jog_read_f(h, EP_PVM_POS_ABS) * 360.0f), (double)jog_read_f(h, EP_SPI0_RAW),
           (double)jog_read_f(h, EP_PVM_OFFSET), (unsigned long)(jog_read_u(h, EP_PVM_OFFSET_VALID) & 0xFFu),
           (double)jog_read_f(h, EP_PVM_APPROX_POS), (unsigned long)(jog_read_u(h, EP_PVM_APPROX_VALID) & 0xFFu),
           (unsigned long)(jog_read_u(h, EP_ABS_SETPOINTS) & 0xFFu),
           (unsigned long)(jog_read_u(h, EP_CURRENT_STATE) & 0xFFu));
}

static void jog_mark_zero(FDCAN_HandleTypeDef *h)
{
    printf("\r\n=== MARK ZERO here: offset = -raw, everything valid, save ===\r\n");
    jog_print_cfg(h, "before");

    /* Raw, averaged while still held - unwrapped around the first read. */
    float r0 = jog_read_f(h, EP_SPI0_RAW), sum = 0.0f, lo = 0.0f, hi = 0.0f;
    uint32_t got = 0u;
    for (int i = 0; i < 50; i++)
    {
        float r = jog_read_f(h, EP_SPI0_RAW);
        if (r != r) { continue; }
        float d = wrap_half(r - r0);
        sum += d; lo = (d < lo) ? d : lo; hi = (d > hi) ? d : hi; got++;
        HAL_Delay(4);
    }
    float raw = r0 + ((got > 0u) ? sum / (float)got : 0.0f);
    raw -= floorf(raw);
    float old_off = jog_read_f(h, EP_PVM_OFFSET);
    float pos_now = s_pos[JOG_BUS][JOG_NODE];
    float predict = wrap_half(raw + old_off);
    printf("  raw %.6f (%lu reads, spread %.3f deg), old offset %+.6f -> predicts %+.3f deg, drive says %+.3f deg\r\n",
           (double)raw, (unsigned long)got, (double)((hi - lo) * 360.0f), (double)old_off,
           (double)(predict * 360.0f), (double)(pos_now * 360.0f));

    if (got < 40u || (hi - lo) * 360.0f > 0.5f)
    {
        printf("  *** raw unreliable - NOTHING WRITTEN (still holding) ***\r\n");
        return;
    }
    if (!(old_off == old_off) || fabsf(wrap_half(predict - pos_now)) * 360.0f > 1.0f)
    {
        printf("  *** raw + offset does not give the drive's position: the convention is not\r\n"
               "      what this assumes - NOTHING WRITTEN (still holding) ***\r\n");
        return;
    }

    float new_off = wrap_half(-raw);
    printf("  new offset %+.6f (raw + offset = %+.4f deg here)\r\n",
           (double)new_off, (double)(wrap_half(raw + new_off) * 360.0f));

    /* IDLE before the frame moves under the closed loop. */
    jog_state(h, 1u);
    uint32_t t0 = HAL_GetTick();
    while ((jog_read_u(h, EP_CURRENT_STATE) & 0xFFu) != 1u)
    {
        if (HAL_GetTick() - t0 > 2000u)
        {
            printf("  *** axis did not go IDLE - NOTHING WRITTEN ***\r\n");
            return;
        }
        jog_state(h, 1u);
        pump_for(50u);
    }
    printf("  axis IDLE (limp)\r\n");

    uint32_t u;
    memcpy(&u, &new_off, sizeof(u));
    (void)sdo_write_u32(h, JOG_NODE, EP_PVM_OFFSET, u);
    (void)sdo_write_u32(h, JOG_NODE, EP_PVM_OFFSET_VALID, 1u);
    float zero = 0.0f;
    memcpy(&u, &zero, sizeof(u));
    (void)sdo_write_u32(h, JOG_NODE, EP_PVM_APPROX_POS, u);
    (void)sdo_write_u32(h, JOG_NODE, EP_PVM_APPROX_VALID, 1u);
    (void)sdo_write_u32(h, JOG_NODE, EP_ABS_SETPOINTS, 1u);
    pump_for(100u);
    jog_print_cfg(h, "written");

    float back = jog_read_f(h, EP_PVM_OFFSET);
    if (!(back == back) || fabsf(back - new_off) > 1e-5f
        || (jog_read_u(h, EP_PVM_OFFSET_VALID) & 0xFFu) != 1u
        || (jog_read_u(h, EP_PVM_APPROX_VALID) & 0xFFu) != 1u
        || (jog_read_u(h, EP_ABS_SETPOINTS) & 0xFFu) != 1u)
    {
        printf("  *** a value did not read back - NOT SAVED ***\r\n");
        return;
    }

    /* save_configuration: function call, reboots the drive. */
    uint8_t d[8] = { 0 };
    d[0] = SDO_OP_WRITE;
    d[1] = (uint8_t)(EP_SAVE_CONFIG & 0xFFu);
    d[2] = (uint8_t)(EP_SAVE_CONFIG >> 8);
    tx_classic(h, JOG_NODE, CANCFG_RX_SDO, d, 8u);
    printf("  saving");
    pump_for(300u);
    s_hb_seen[JOG_BUS] &= ~(1u << JOG_NODE);
    uint32_t waited = 0u;
    while ((s_hb_seen[JOG_BUS] & (1u << JOG_NODE)) == 0u && waited < 30000u)
    {
        pump_for(100u);
        waited += 100u;
    }
    if ((s_hb_seen[JOG_BUS] & (1u << JOG_NODE)) == 0u)
    {
        printf(" - no heartbeat after %lu ms\r\n", (unsigned long)waited);
        return;
    }
    printf(" - back after %lu ms\r\n", (unsigned long)waited);
    pump_for(1000u);
    jog_print_cfg(h, "after reboot, from flash");
    float p = jog_read_f(h, EP_POS_ESTIMATE) * 360.0f;
    printf("  %s\r\n", (p == p && fabsf(p) < 2.0f)
           ? "ZERO SAVED - reads within 2 deg of zero after the reboot (it is limp: any sag shows here)"
           : "*** NOT NEAR ZERO AFTER THE REBOOT - check before arming ***");
}
#endif

#if CANCFG_MARK_ONLY
static void mark_only(void)
{
    FDCAN_HandleTypeDef *h = (JOG_BUS == 0u) ? &hfdcan1 : &hfdcan2;
    uint32_t id = 0xFFFFFFFFu;

    printf("\r\n=== MARK ZERO WHERE IT STANDS: %s (bus %u node %u). Nothing moves. ===\r\n",
           s_joint[JOG_BUS][JOG_NODE - 1u], (unsigned)JOG_BUS, (unsigned)JOG_NODE);
    if ((s_hb_seen[JOG_BUS] & (1u << JOG_NODE)) == 0u
        || !sdo_read_u32(h, JOG_NODE, EP_NODE_ID, &id) || id != JOG_NODE)
    {
        printf("  not answering (node_id %lu) - nothing done\r\n", (unsigned long)id);
        return;
    }
    uint32_t load = jog_read_u(h, EP_LOAD_ENCODER) & 0xFFu;
    uint32_t st   = jog_read_u(h, EP_CURRENT_STATE) & 0xFFu;
    if (load != 5u)
    {
        printf("  load_encoder %lu, not 5 (spi_encoder0): offset = -raw would not be this\r\n"
               "  joint's zero - NOTHING WRITTEN\r\n", (unsigned long)load);
        return;
    }
    if (st != 1u)
    {
        printf("  axis state %lu, not IDLE - NOTHING WRITTEN (this stage never moves a drive)\r\n",
               (unsigned long)st);
        return;
    }
    pump_for(50u);
    jog_mark_zero(h);
}
#endif

#if CANCFG_JOG
static void jog(void)
{
    FDCAN_HandleTypeDef *h = (JOG_BUS == 0u) ? &hfdcan1 : &hfdcan2;
    const float target = JOG_TARGET_DEG / 360.0f * JOG_RATIO;   /* drive turns, dir +1 */
    uint32_t id = 0xFFFFFFFFu, load = 0u, raw0u = 0u;

    printf("\r\n=== JOG %s (bus %u node %u) to %+.1f deg and HOLD. THIS ARMS THE DRIVE. ===\r\n",
           s_joint[JOG_BUS][JOG_NODE - 1u], (unsigned)JOG_BUS, (unsigned)JOG_NODE,
           (double)JOG_TARGET_DEG);

    if ((s_hb_seen[JOG_BUS] & (1u << JOG_NODE)) == 0u
        || !sdo_read_u32(h, JOG_NODE, EP_NODE_ID, &id) || id != JOG_NODE)
    {
        printf("  not answering (node_id %lu) - nothing done\r\n", (unsigned long)id);
        return;
    }
    (void)sdo_read_u32(h, JOG_NODE, EP_LOAD_ENCODER, &load);

    /* A live encoder jitters; a frozen one returns the same bits every time. */
    uint32_t same = 0u, got = 0u;
    (void)sdo_read_u32(h, JOG_NODE, JOG_RAW_EP, &raw0u);
    for (int i = 0; i < 20; i++)
    {
        uint32_t v = 0u;
        if (!sdo_read_u32(h, JOG_NODE, JOG_RAW_EP, &v)) { continue; }
        got++;
        same += (v == raw0u) ? 1u : 0u;
        HAL_Delay(5);
    }
    pump_for(50u);
    float p0  = s_pos[JOG_BUS][JOG_NODE];
    float p0d = p0 * 360.0f / JOG_RATIO;
    printf("  load_encoder %lu, spi raw %lu reads, %lu identical; now %+.2f deg, axis state %u, error 0x%08lX\r\n",
           (unsigned long)load, (unsigned long)got, (unsigned long)same, (double)p0d,
           (unsigned)s_axis_state[JOG_BUS][JOG_NODE], (unsigned long)s_axis_err[JOG_BUS][JOG_NODE]);

    if (got == 0u || same == got)
    {
        printf("  output encoder not live (frozen or no reply) - REFUSED, closed loop would be blind\r\n");
        return;
    }
    if (!(p0 == p0) || (p0d < JOG_START_MIN_DEG) || (p0d > JOG_START_MAX_DEG))
    {
        printf("  starts at %+.2f deg: outside %+.0f..%+.0f - REFUSED\r\n",
               (double)p0d, (double)JOG_START_MIN_DEG, (double)JOG_START_MAX_DEG);
        return;
    }

    /* Position control on PASSTHROUGH, the board's gains, the target where it
       is NOW - then closed loop, so entering it moves nothing. */
    uint8_t cm[8] = { 3u, 0, 0, 0, 1u, 0, 0, 0 };   /* POSITION_CONTROL, PASSTHROUGH */
    tx_classic(h, JOG_NODE, 0x00Bu, cm, 8u);
    jog_send_f32(h, 0x01Au, g_drive_gains[JOG_JOINT].pos_gain, 0.0f, 4u);
    jog_send_f32(h, 0x01Bu, g_drive_gains[JOG_JOINT].vel_gain, JOG_VEL_INT_GAIN, 8u);
    jog_input_pos(h, p0);
    {
        uint8_t ce[1] = { 0u };                       /* Clear_Errors, no identify */
        tx_classic(h, JOG_NODE, 0x018u, ce, 1u);
    }
    pump_for(20u);
    jog_state(h, 8u);                                 /* CLOSED_LOOP_CONTROL */

    uint32_t t0 = HAL_GetTick();
    while (s_axis_state[JOG_BUS][JOG_NODE] != 8u)
    {
        if (HAL_GetTick() - t0 > 1500u)
        {
            printf("  axis state %u, error 0x%08lX\r\n", (unsigned)s_axis_state[JOG_BUS][JOG_NODE],
                   (unsigned long)s_axis_err[JOG_BUS][JOG_NODE]);
            jog_abort(h, "did not reach closed loop in 1.5 s");
            return;
        }
        jog_input_pos(h, p0);
        pump_for(10u);
    }
    printf("  closed loop at %+.2f deg; ramping to %+.1f over %.0f s\r\n",
           (double)(s_pos[JOG_BUS][JOG_NODE] * 360.0f / JOG_RATIO), (double)JOG_TARGET_DEG,
           (double)((float)JOG_RAMP_MS / 1000.0f));

    /* Ramp, then hold - checking tracking and state every 2 ms. */
    uint32_t start = HAL_GetTick(), last_print = start;
    for (;;)
    {
        uint32_t el = HAL_GetTick() - start;
#if JOG_RELEASE && !JOG_MARK_ZERO
        if (el >= JOG_RAMP_MS + JOG_SETTLE_MS)
        {
            jog_state(h, 1u);                    /* IDLE: let go, it stays put */
            pump_for(50u);
            jog_state(h, 1u);
            pump_for(300u);
            printf("  RELEASED (IDLE) at %+.2f deg - not backdrivable, it stays there\r\n",
                   (double)(s_pos[JOG_BUS][JOG_NODE] * 360.0f / JOG_RATIO));
            return;
        }
#endif
#if JOG_MARK_ZERO
        if (el >= JOG_RAMP_MS + JOG_SETTLE_MS)
        {
            jog_mark_zero(h);
            return;
        }
#endif
        float x   = (el >= JOG_RAMP_MS) ? 1.0f : (float)el / (float)JOG_RAMP_MS;
        float cmd = p0 + (target - p0) * (x * x * (3.0f - 2.0f * x));
        jog_input_pos(h, cmd);
        pump_for(2u);

        float pos = s_pos[JOG_BUS][JOG_NODE];
        float err = (pos - cmd) * 360.0f / JOG_RATIO;
        if (!(err == err) || fabsf(err) > JOG_ABORT_ERR_DEG)
        {
            printf("  at %+.2f deg, commanded %+.2f\r\n", (double)(pos * 360.0f / JOG_RATIO), (double)(cmd * 360.0f / JOG_RATIO));
            jog_abort(h, "joint lagging the command by more than 4 deg");
            return;
        }
        if (s_axis_state[JOG_BUS][JOG_NODE] != 8u)
        {
            printf("  axis state %u, error 0x%08lX\r\n", (unsigned)s_axis_state[JOG_BUS][JOG_NODE],
                   (unsigned long)s_axis_err[JOG_BUS][JOG_NODE]);
            jog_abort(h, "drive left closed loop");
            return;
        }
        if (HAL_GetTick() - last_print >= 1000u)
        {
            last_print = HAL_GetTick();
            printf("  %s  %+7.2f deg  (commanded %+7.2f, error %+5.2f)  torque est %+6.3f Nm\r\n",
                   (x < 1.0f) ? "RAMP" : "HOLD", (double)(pos * 360.0f / JOG_RATIO), (double)(cmd * 360.0f / JOG_RATIO),
                   (double)err, (double)s_tq_est[JOG_BUS][JOG_NODE]);
        }
    }
}
#endif
#endif


#if CANCFG_DUMP && CANCFG_RHR_READ
static void rhr_print_node(uint8_t node)
{
    FDCAN_HandleTypeDef *h = &hfdcan2;
    static const struct { uint16_t ep; const char *name; uint8_t is_f; } k[] = {
        { 294u, "config.load_encoder", 0u },
        { 295u, "config.commutation_encoder", 0u },
        { 232u, "current_state", 0u },
        { 227u, "disarm_reason", 0u },
        { 234u, "pos_estimate", 1u },
        { 235u, "vel_estimate", 1u },
        { 391u, "controller.config.pos_gain", 1u },
        { 392u, "controller.config.vel_gain", 1u },
        { 402u, "controller.config.absolute_setpoints", 0u },
        { 403u, "controller.config.use_commutation_vel", 0u },
        { 404u, "controller.config.use_load_encoder_for_commutation_vel", 0u },
        { 405u, "controller.config.commutation_vel_scale", 1u },
        { 451u, "pos_vel_mapper.pos_abs", 1u },
        { 453u, "pos_vel_mapper.working_offset", 1u },
        { 455u, "pos_vel_mapper.config.circular", 0u },
        { 457u, "pos_vel_mapper.config.scale", 1u },
        { 458u, "pos_vel_mapper.config.offset_valid", 0u },
        { 459u, "pos_vel_mapper.config.offset", 1u },
        { 460u, "pos_vel_mapper.config.approx_init_pos_valid", 0u },
        { 461u, "pos_vel_mapper.config.approx_init_pos", 1u },
        { 473u, "commutation_mapper.pos_abs", 1u },
        { 479u, "commutation_mapper.config.scale", 1u },
        { 481u, "commutation_mapper.config.offset", 1u },
        { 623u, "onboard_encoder0.status", 0u },
        { 625u, "onboard_encoder0.raw", 1u },
        { 665u, "spi_encoder0.raw", 1u },
        { 664u, "spi_encoder0.status", 0u },
    };
    printf("\r\n  -- %s (bus 1 node %u) --\r\n", s_joint[1][node - 1u], (unsigned)node);
    if ((s_hb_seen[1] & (1u << node)) == 0u) { printf("    not on the bus\r\n"); return; }
    for (unsigned i = 0u; i < sizeof(k) / sizeof(k[0]); i++)
    {
        uint32_t v = 0u;
        if (!sdo_read_u32(h, node, k[i].ep, &v)) { printf("    %-55s (no reply)\r\n", k[i].name); continue; }
        if (k[i].is_f) { float f; memcpy(&f, &v, 4); printf("    %-55s %+.6f\r\n", k[i].name, (double)f); }
        else           { printf("    %-55s %lu\r\n", k[i].name, (unsigned long)(v & 0xFFu)); }
        HAL_Delay(2);
    }
}

static void rhr_read(void)
{
    printf("\r\n=== RIGHT HIP ROLL encoder setup (read only), right ankle for comparison ===\r\n");
    rhr_print_node(2u);
    rhr_print_node(4u);
    printf("\r\n=== read done ===\r\n");
}
#endif


#if CANCFG_DUMP && CANCFG_RHR_SWITCH
static float rs_f(uint8_t node, uint16_t ep)
{
    uint32_t v = 0u; float f;
    if (!sdo_read_u32(&hfdcan2, node, ep, &v)) { return NAN; }
    memcpy(&f, &v, 4); return f;
}
static uint32_t rs_u(uint8_t node, uint16_t ep)
{
    uint32_t v = 0xFFFFFFFFu;
    if (!sdo_read_u32(&hfdcan2, node, ep, &v)) { return 0xFFFFFFFFu; }
    return v & 0xFFu;
}
static void rs_wf(uint8_t node, uint16_t ep, float f)
{
    uint32_t u; memcpy(&u, &f, 4); (void)sdo_write_u32(&hfdcan2, node, ep, u); HAL_Delay(5);
}
static void rs_wu(uint8_t node, uint16_t ep, uint32_t u)
{
    (void)sdo_write_u32(&hfdcan2, node, ep, u); HAL_Delay(5);
}
static uint8_t rs_save(uint8_t node)
{
    uint8_t d[8] = { 0 };
    d[0] = SDO_OP_WRITE;
    d[1] = (uint8_t)(EP_SAVE_CONFIG & 0xFFu);
    d[2] = (uint8_t)(EP_SAVE_CONFIG >> 8);
    tx_classic(&hfdcan2, node, CANCFG_RX_SDO, d, 8u);
    printf("  saving");
    pump_for(300u);
    s_hb_seen[1] &= ~(1u << node);
    uint32_t waited = 0u;
    while ((s_hb_seen[1] & (1u << node)) == 0u && waited < 20000u) { pump_for(100u); waited += 100u; }
    if ((s_hb_seen[1] & (1u << node)) == 0u)
    {
        printf(" - NO HEARTBEAT after %lu ms. Power-cycle the drives, then reset the board:\r\n"
               "  this stage picks up where it stopped.\r\n", (unsigned long)waited);
        return 0u;
    }
    printf(" - back after %lu ms\r\n", (unsigned long)waited);
    pump_for(1000u);
    return 1u;
}
static void rs_show(uint8_t n, const char *when)
{
    printf("  [%s] load_enc %lu, pos %+.5f motor turns (%+.3f deg joint), comm_vel %lu scale %+.6f, "
           "vel_limit %.3f, offset %+.6f valid %lu, approx %+.4f valid %lu, abs_setpoints %lu, state %lu\r\n",
           when, (unsigned long)rs_u(n, 294u), (double)rs_f(n, 234u), (double)(rs_f(n, 234u) * 360.0f / 26.0f),
           (unsigned long)rs_u(n, 403u), (double)rs_f(n, 405u), (double)rs_f(n, 396u),
           (double)rs_f(n, 459u), (unsigned long)rs_u(n, 458u), (double)rs_f(n, 461u),
           (unsigned long)rs_u(n, 460u), (unsigned long)rs_u(n, 402u), (unsigned long)rs_u(n, 232u));
}

static void rs_mapper(uint8_t n, const char *when)
{
    /* Is the onboard encoder absolute to the position mapper? If pos_rel at
       boot follows onboard raw, the drive knows its angle within a motor turn
       and approx_init_pos picks the turn; if pos_rel starts near 0, it counts
       from wherever it powered up. */
    printf("  [%s mapper] onboard raw %.6f, pos_rel %+.6f, working_offset %+.6f, pos_abs %+.6f, "
           "commutation pos_abs %.6f\r\n", when, (double)rs_f(n, 625u), (double)rs_f(n, 450u),
           (double)rs_f(n, 453u), (double)rs_f(n, 451u), (double)rs_f(n, 473u));
}

static void rhr_switch(void)
{
    const uint8_t n = 2u;
    uint32_t id = 0xFFFFFFFFu;

    printf("\r\n=== RIGHT HIP ROLL -> onboard (motor) encoder, zero where it stands. Nothing moves. ===\r\n");
    if ((s_hb_seen[1] & (1u << n)) == 0u || !sdo_read_u32(&hfdcan2, n, EP_NODE_ID, &id) || id != n)
    {
        printf("  not answering (node_id %lu) - nothing done\r\n", (unsigned long)id);
        return;
    }
    rs_show(n, "now");
    rs_mapper(n, "now");
    rs_mapper(4u, "R ankle, for comparison");
    printf("  encoder_bandwidth %.1f (right ankle, already on its onboard encoder: %.1f)\r\n",
           (double)rs_f(n, 296u), (double)rs_f(4u, 296u));
    if (rs_u(n, 232u) != 1u) { printf("  axis not IDLE - NOTHING WRITTEN\r\n"); return; }
    if (rs_u(n, 295u) != 13u || rs_u(n, 623u) != 0u)
    {
        printf("  commutation encoder %lu / onboard status %lu, expected 13 / 0 - NOTHING WRITTEN\r\n",
               (unsigned long)rs_u(n, 295u), (unsigned long)rs_u(n, 623u));
        return;
    }

    uint32_t load = rs_u(n, 294u);
    if (load == 5u)
    {
        float vl = rs_f(n, 396u);
        printf("\r\n  A: load_encoder 5 -> 13, commutation_vel_scale -> 1/7, use_commutation_vel on, "
               "vel_limit %.3f -> %.3f\r\n", (double)vl, (double)(vl * 26.0f));
        if (!(vl == vl) || vl <= 0.0f || vl > 50.0f)
        {
            printf("  vel_limit %.3f does not look like joint turns/s - NOTHING WRITTEN\r\n", (double)vl);
            return;
        }
        rs_wu(n, 294u, 13u);
        rs_wf(n, 405u, 1.0f / 7.0f);
        rs_wu(n, 403u, 1u);
        rs_wf(n, 396u, vl * 26.0f);
        pump_for(100u);
        rs_show(n, "A written");
        if (rs_u(n, 294u) != 13u || fabsf(rs_f(n, 405u) - 1.0f / 7.0f) > 1e-6f
            || fabsf(rs_f(n, 396u) - vl * 26.0f) > 1e-3f)
        {
            printf("  *** a value did not read back - NOT SAVED ***\r\n");
            return;
        }
        if (!rs_save(n)) { return; }
        rs_show(n, "A from flash");
        load = rs_u(n, 294u);
    }
    if (load != 13u)
    {
        printf("  load_encoder %lu after phase A - stopping\r\n", (unsigned long)load);
        return;
    }

    float pos = rs_f(n, 234u);
    if (pos == pos && fabsf(pos) < 0.005f && rs_u(n, 458u) == 1u && rs_u(n, 460u) == 1u
        && fabsf(rs_f(n, 461u)) < 1e-6f && rs_u(n, 402u) == 1u
        && rs_u(n, 403u) == 0u && fabsf(rs_f(n, 405u) - 1.0f) < 1e-6f)
    {
        printf("\r\n  B: already zero with every flag set - nothing written\r\n");
        rs_show(n, "done");
        return;
    }

    /*
     * offset = -raw, NOT Set_Absolute_Position. Measured 2026-12-14: at
     * power-up this drive sets working_offset = config.offset + onboard raw,
     * pos_rel starting at 0 - so position = raw + config.offset. The CAN
     * Set_Absolute_Position instead sets working_offset against pos_rel (0 at
     * boot), and copying THAT into config.offset saved -0.0002 where -0.3103
     * was needed: the joint read +4.3 deg from flash at its true zero.
     */
    printf("\r\n  B: zero here - offset = -raw\r\n");
    float r0 = rs_f(n, 625u), sum = 0.0f, lo = 0.0f, hi = 0.0f;
    uint32_t got = 0u;
    for (int i = 0; i < 50; i++)
    {
        float r = rs_f(n, 625u);
        if (r != r) { continue; }
        float dr = r - r0; dr -= floorf(dr + 0.5f);
        sum += dr; lo = (dr < lo) ? dr : lo; hi = (dr > hi) ? dr : hi; got++;
        HAL_Delay(4);
    }
    float raw = r0 + ((got > 0u) ? sum / (float)got : 0.0f);
    raw -= floorf(raw);
    float work = -raw; work -= floorf(work + 0.5f);       /* into [-0.5, 0.5) */
    printf("  onboard raw %.6f (%lu reads, spread %.4f motor turns) -> offset %+.6f\r\n",
           (double)raw, (unsigned long)got, (double)(hi - lo), (double)work);
    if (got < 40u || (hi - lo) > 0.002f)
    {
        printf("  *** raw unreliable - NOTHING WRITTEN ***\r\n");
        return;
    }
    rs_wf(n, 459u, work);
    rs_wu(n, 458u, 1u);
    rs_wf(n, 461u, 0.0f);
    rs_wu(n, 460u, 1u);
    rs_wu(n, 402u, 1u);
    rs_wu(n, 403u, 0u);                 /* use_commutation_vel OFF */
    rs_wf(n, 405u, 1.0f);               /* its scale back to 1      */
    pump_for(100u);
    rs_show(n, "B written");
    if (fabsf(rs_f(n, 459u) - work) > 1e-6f || rs_u(n, 458u) != 1u || rs_u(n, 460u) != 1u
        || rs_u(n, 403u) != 0u || fabsf(rs_f(n, 405u) - 1.0f) > 1e-6f)
    {
        printf("  *** a value did not read back - NOT SAVED ***\r\n");
        return;
    }
    if (!rs_save(n)) { return; }
    rs_show(n, "B from flash");
    pos = rs_f(n, 234u);
    printf("  %s\r\n", (pos == pos && fabsf(pos) < 0.01f)
           ? "RIGHT HIP ROLL ON ITS MOTOR ENCODER, ZERO SAVED - reads zero from flash"
           : "*** NOT ZERO AFTER THE REBOOT - check before arming ***");
}
#endif


#if CANCFG_DUMP && CANCFG_RHR_SESSION
static void rhr_session(void)
{
    const uint8_t n = 2u;
    uint32_t id = 0xFFFFFFFFu, st = 0u;
    printf("\r\n=== RIGHT HIP ROLL: set this session's position to %+.3f deg (not saved) ===\r\n",
           (double)RHR_TRUE_DEG);
    if ((s_hb_seen[1] & (1u << n)) == 0u || !sdo_read_u32(&hfdcan2, n, EP_NODE_ID, &id) || id != n)
    {
        printf("  not answering - nothing done\r\n");
        return;
    }
    (void)sdo_read_u32(&hfdcan2, n, EP_CURRENT_STATE, &st);
    pump_for(50u);
    float now_deg = s_pos[1][n] * 360.0f / 26.0f;
    printf("  drive reads %+.3f deg (joint), state %lu; expected the one-turn reading %+.3f\r\n",
           (double)now_deg, (unsigned long)(st & 0xFFu), (double)RHR_WRONG_DEG);
    if ((st & 0xFFu) != 1u) { printf("  not IDLE - nothing done\r\n"); return; }
    if (!(now_deg == now_deg) || fabsf(now_deg - RHR_WRONG_DEG) > 0.4f)
    {
        printf("  not the one-turn signature - NOTHING DONE\r\n");
        return;
    }
    float target = RHR_TRUE_DEG / 360.0f * 26.0f;          /* motor turns, dir +1 */
    uint8_t z[4]; memcpy(z, &target, 4);
    tx_classic(&hfdcan2, n, CANCFG_SET_ABS_POS, z, 4u);
    pump_for(300u);
    float after = s_pos[1][n] * 360.0f / 26.0f;
    printf("  Set_Absolute_Position(%+.5f motor turns) -> reads %+.3f deg  %s\r\n",
           (double)target, (double)after,
           (fabsf(after - RHR_TRUE_DEG) < 0.1f) ? "OK - BACK TO STANDING now goes to the true zero"
                                                : "*** DID NOT TAKE ***");
}
#endif

/*
 * 1 = RE-ZERO the right hip roll so that where it stands now reads
 * RHZ_TARGET_DEG, and SAVE. 2026-12-19: after the left knee rebuild it powered
 * up reading -6.35 deg while the Pi's joint memory had +2.21 deg - 8.56 deg
 * apart, not the 13.85 deg of a whole motor turn. The builder chose to trust
 * the last-seen angle: the joint is non-backdrivable and was not moved, so the
 * drive's zero is what shifted.
 *
 * Only config.offset changes (position = onboard raw + config.offset on this
 * drive - see rhr_switch); every other flag stays. Refuses unless IDLE and
 * reading RHZ_EXPECT_DEG to within 0.5 deg, i.e. the leg has not moved since
 * that reading. The new zero must stay within +/-6.9 deg of where the joint
 * powers up, or approx_init_pos picks the wrong motor turn - +2.21 is.
 */
#define CANCFG_RHR_REZERO    0   /* run 2026-12-19 twice: -6.348 -> +2.214 (offset +0.367779), then +0.828 -> -5.000 (offset -0.053148), both verified from flash */
#define RHZ_EXPECT_DEG       (+0.826f)   /* 2026-12-19 second run; first: -6.35 */
#define RHZ_TARGET_DEG       (-5.0f)     /* builder: foot 5 deg OUT, idle; first: +2.214 */
#if CANCFG_DUMP && CANCFG_RHR_REZERO
static float rz_f(uint8_t node, uint16_t ep)
{
    uint32_t v = 0u; float f;
    if (!sdo_read_u32(&hfdcan2, node, ep, &v)) { return NAN; }
    memcpy(&f, &v, 4); return f;
}
static void rhr_rezero(void)
{
    const uint8_t n = 2u;
    uint32_t id = 0xFFFFFFFFu, st = 0u;
    printf("\r\n=== RIGHT HIP ROLL: re-zero so here reads %+.3f deg, and save. Nothing moves. ===\r\n",
           (double)RHZ_TARGET_DEG);
    if ((s_hb_seen[1] & (1u << n)) == 0u || !sdo_read_u32(&hfdcan2, n, EP_NODE_ID, &id) || id != n)
    {
        printf("  not answering - nothing done\r\n");
        return;
    }
    (void)sdo_read_u32(&hfdcan2, n, EP_CURRENT_STATE, &st);
    float pos = rz_f(n, 234u), off = rz_f(n, 459u);
    float deg = pos * 360.0f / 26.0f;
    printf("  reads %+.5f motor turns = %+.3f deg joint, offset %+.6f, state %lu\r\n",
           (double)pos, (double)deg, (double)off, (unsigned long)(st & 0xFFu));
    if ((st & 0xFFu) != 1u) { printf("  not IDLE - NOTHING WRITTEN\r\n"); return; }
    if (!(deg == deg) || !(off == off))
    {
        printf("  unreadable - NOTHING WRITTEN\r\n");
        return;
    }
    if (fabsf(deg - RHZ_TARGET_DEG) < 0.1f)
    {
        printf("  already reads the target - nothing written\r\n");
        return;
    }
    if (fabsf(deg - RHZ_EXPECT_DEG) > 0.5f)
    {
        printf("  expected %+.2f deg - the joint moved or something else changed. NOTHING WRITTEN\r\n",
               (double)RHZ_EXPECT_DEG);
        return;
    }
    float add = (RHZ_TARGET_DEG - deg) / 360.0f * 26.0f;
    float nw = off + add;
    printf("  offset %+.6f -> %+.6f (%+.5f motor turns)\r\n", (double)off, (double)nw, (double)add);
    uint32_t u; memcpy(&u, &nw, 4);
    (void)sdo_write_u32(&hfdcan2, n, 459u, u);
    pump_for(100u);
    if (fabsf(rz_f(n, 459u) - nw) > 1e-6f)
    {
        printf("  *** offset did not read back - NOT SAVED ***\r\n");
        return;
    }
    uint8_t d[8] = { 0 };
    d[0] = SDO_OP_WRITE;
    d[1] = (uint8_t)(EP_SAVE_CONFIG & 0xFFu);
    d[2] = (uint8_t)(EP_SAVE_CONFIG >> 8);
    tx_classic(&hfdcan2, n, CANCFG_RX_SDO, d, 8u);
    printf("  saving");
    pump_for(300u);
    s_hb_seen[1] &= ~(1u << n);
    uint32_t waited = 0u;
    while ((s_hb_seen[1] & (1u << n)) == 0u && waited < 20000u) { pump_for(100u); waited += 100u; }
    if ((s_hb_seen[1] & (1u << n)) == 0u)
    {
        printf(" - NO HEARTBEAT after %lu ms. Power-cycle the motor power, then reset the board:\r\n"
               "  it then reads the target and this stage writes nothing.\r\n", (unsigned long)waited);
        return;
    }
    printf(" - back after %lu ms\r\n", (unsigned long)waited);
    pump_for(1000u);
    pos = rz_f(n, 234u);
    deg = pos * 360.0f / 26.0f;
    printf("  from flash: offset %+.6f, reads %+.3f deg  %s\r\n", (double)rz_f(n, 459u), (double)deg,
           (fabsf(deg - RHZ_TARGET_DEG) < 0.1f) ? "OK" : "*** NOT THE TARGET - check before arming ***");
}
#endif

void cancfg_run(void)
{
    /* Listen first: only talk to drives that are actually there. */
    printf("\r\nlistening 1 s for heartbeats...\r\n");
    pump_for(1000u);

    for (uint8_t bus = 0u; bus < 2u; bus++)
    {
        FDCAN_HandleTypeDef *h = (bus == 0u) ? &hfdcan1 : &hfdcan2;

        printf("\r\nbus %u: nodes seen 0x%02lX\r\n", (unsigned)bus,
               (unsigned long)s_hb_seen[bus]);

        for (uint8_t node = 1u; node <= 4u; node++)
        {
            if ((s_hb_seen[bus] & (1u << node)) == 0u) { continue; }
            (void)check_version(h, node);
        }
    }

#if CANCFG_DUMP
    dump_all();
    /* Every drive's output encoder, 20 raw reads: a live sensor jitters by a
       count or more; one that never changes is not answering (2026-12-06). */
    printf("\r\n=== spi_encoder0.raw x20 per drive (read only) ===\r\n");
    for (uint8_t bus = 0u; bus < 2u; bus++)
    {
        FDCAN_HandleTypeDef *h = (bus == 0u) ? &hfdcan1 : &hfdcan2;
        for (uint8_t node = 1u; node <= 4u; node++)
        {
            if ((s_hb_seen[bus] & (1u << node)) == 0u) { continue; }
            float lo = 9.0f, hi = -9.0f; uint32_t got = 0u, nerr0 = 0u, nerr1 = 0u;
            (void)sdo_read_u32(h, node, 668u, &nerr0);
            for (int i = 0; i < 20; i++)
            {
                uint32_t v = 0u; float f;
                if (!sdo_read_u32(h, node, 665u, &v)) { continue; }
                memcpy(&f, &v, sizeof(f));
                lo = (f < lo) ? f : lo; hi = (f > hi) ? f : hi; got++;
                HAL_Delay(5);
            }
            (void)sdo_read_u32(h, node, 668u, &nerr1);
            printf("  %-12s raw %.5f..%.5f (%.3f deg spread, %lu reads)  n_errors %lu -> %lu  %s\r\n",
                   s_joint[bus][node - 1u], (double)lo, (double)hi, (double)((hi - lo) * 360.0f),
                   (unsigned long)got, (unsigned long)nerr0, (unsigned long)nerr1,
                   (got == 0u) ? "NO REPLY" : (hi == lo) ? "*** FROZEN - not answering ***" :
                   (nerr1 != nerr0) ? "*** ERRORS WHILE READING ***" : "live");
            HAL_Delay(2);
        }
    }
#if CANCFG_FIX_ANKLE_VEL
    printf("\r\n=== ankle vel_limit -> %.0f turn/s. Nothing is armed. ===\r\n", (double)ANKLE_VEL_LIMIT);
    for (uint8_t bus = 0u; bus < 2u; bus++)
    {
        FDCAN_HandleTypeDef *h = (bus == 0u) ? &hfdcan1 : &hfdcan2;
        uint32_t id = 0xFFFFFFFFu, v0 = 0u, v1 = 0u, v2 = 0u;
        float f;

        if ((s_hb_seen[bus] & (1u << 4)) == 0u || !sdo_read_u32(h, 4u, EP_NODE_ID, &id) || id != 4u
            || !sdo_read_u32(h, 4u, EP_VEL_LIMIT, &v0))
        {
            printf("    bus %u ankle: cannot read it - SKIPPED\r\n", (unsigned)bus);
            continue;
        }
        f = ANKLE_VEL_LIMIT;
        uint32_t want;
        memcpy(&want, &f, sizeof(want));
        (void)sdo_write_u32(h, 4u, EP_VEL_LIMIT, want);
        if (!sdo_read_u32(h, 4u, EP_VEL_LIMIT, &v1) || v1 != want)
        {
            printf("    bus %u ankle: *** DID NOT TAKE, not saved ***\r\n", (unsigned)bus);
            continue;
        }
        float a, b, c;
        memcpy(&a, &v0, 4); memcpy(&b, &v1, 4);
        printf("    bus %u ankle: vel_limit %.1f -> %.1f, read back ok\r\n", (unsigned)bus, (double)a, (double)b);
        if (save_node(h, bus, 4u) && sdo_read_u32(h, 4u, EP_VEL_LIMIT, &v2))
        {
            memcpy(&c, &v2, 4);
            printf("    bus %u ankle: after the reboot %.1f %s\r\n", (unsigned)bus, (double)c,
                   (v2 == want) ? "- SAVED" : "*** NOT PERSISTED ***");
        }
    }
    printf("\r\n=== ankle vel_limit done ===\r\n");
#endif
#if CANCFG_FIX_BUS_MSG
    {
        printf("\r\n=== bus_voltage_msg_rate_ms -> %u on every drive. Nothing is armed. ===\r\n",
               (unsigned)BUS_MSG_MS);
        uint8_t okm[2] = { 0u, 0u };
        for (uint8_t bus = 0u; bus < 2u; bus++)
        {
            FDCAN_HandleTypeDef *h = (bus == 0u) ? &hfdcan1 : &hfdcan2;
            for (uint8_t node = 1u; node <= 4u; node++)
            {
                uint32_t id = 0xFFFFFFFFu, v0 = 0u, v1 = 0u;
                if ((s_hb_seen[bus] & (1u << node)) == 0u || !sdo_read_u32(h, node, EP_NODE_ID, &id)
                    || id != node || !sdo_read_u32(h, node, EP_BUS_MSG_MS, &v0))
                {
                    printf("    %s: cannot read it - SKIPPED\r\n", s_joint[bus][node - 1u]);
                    continue;
                }
                (void)sdo_write_u32(h, node, EP_BUS_MSG_MS, BUS_MSG_MS);
                if (!sdo_read_u32(h, node, EP_BUS_MSG_MS, &v1) || v1 != BUS_MSG_MS)
                {
                    printf("    %s: %lu -> *** DID NOT TAKE, not saved ***\r\n", s_joint[bus][node - 1u], (unsigned long)v0);
                    continue;
                }
                printf("    %s: bus_voltage_msg_rate_ms %lu -> %lu, read back ok\r\n", s_joint[bus][node - 1u],
                       (unsigned long)v0, (unsigned long)v1);
                okm[bus] |= (uint8_t)(1u << node);
            }
        }
        for (uint8_t bus = 0u; bus < 2u; bus++)
        {
            FDCAN_HandleTypeDef *h = (bus == 0u) ? &hfdcan1 : &hfdcan2;
            for (uint8_t node = 1u; node <= 4u; node++)
            {
                if ((okm[bus] & (1u << node)) == 0u) { continue; }
                uint8_t d[8] = { 0 };
                d[0] = SDO_OP_WRITE;
                d[1] = (uint8_t)(EP_SAVE_CONFIG & 0xFFu);
                d[2] = (uint8_t)(EP_SAVE_CONFIG >> 8);
                tx_classic(h, node, CANCFG_RX_SDO, d, 8u);
                printf("    %s: save sent\r\n", s_joint[bus][node - 1u]);
                pump_for(300u);
            }
        }
        printf("\r\n=== bus msg done: switch MOTOR POWER off and on ===\r\n");
    }
#endif
#if CANCFG_FIX_ERROR_RATE
    {
        printf("\r\n=== spi_encoder0 max_error_rate -> %.2f on every drive. Nothing is armed. ===\r\n",
               (double)ENC_MAX_ERROR_RATE);
        float f = ENC_MAX_ERROR_RATE;
        uint32_t want;
        memcpy(&want, &f, sizeof(want));
        uint8_t ok_mask[2] = { 0u, 0u };

        for (uint8_t bus = 0u; bus < 2u; bus++)
        {
            FDCAN_HandleTypeDef *h = (bus == 0u) ? &hfdcan1 : &hfdcan2;
            for (uint8_t node = 1u; node <= 4u; node++)
            {
                uint32_t id = 0xFFFFFFFFu, v0 = 0u, v1 = 0u;
                if ((s_hb_seen[bus] & (1u << node)) == 0u || !sdo_read_u32(h, node, EP_NODE_ID, &id)
                    || id != node || !sdo_read_u32(h, node, EP_SPI0_MAX_ERROR_RATE, &v0))
                {
                    printf("    %s: cannot read it - SKIPPED\r\n", s_joint[bus][node - 1u]);
                    continue;
                }
                (void)sdo_write_u32(h, node, EP_SPI0_MAX_ERROR_RATE, want);
                float a0, a1;
                memcpy(&a0, &v0, 4);
                if (!sdo_read_u32(h, node, EP_SPI0_MAX_ERROR_RATE, &v1) || v1 != want)
                {
                    printf("    %s: %.3f -> *** DID NOT TAKE, not saved ***\r\n", s_joint[bus][node - 1u], (double)a0);
                    continue;
                }
                memcpy(&a1, &v1, 4);
                printf("    %s: max_error_rate %.3f -> %.3f, read back ok\r\n", s_joint[bus][node - 1u], (double)a0, (double)a1);
                ok_mask[bus] |= (uint8_t)(1u << node);
            }
        }
        for (uint8_t bus = 0u; bus < 2u; bus++)
        {
            FDCAN_HandleTypeDef *h = (bus == 0u) ? &hfdcan1 : &hfdcan2;
            for (uint8_t node = 1u; node <= 4u; node++)
            {
                if ((ok_mask[bus] & (1u << node)) == 0u) { continue; }
                uint8_t d[8] = { 0 };
                d[0] = SDO_OP_WRITE;
                d[1] = (uint8_t)(EP_SAVE_CONFIG & 0xFFu);
                d[2] = (uint8_t)(EP_SAVE_CONFIG >> 8);
                tx_classic(h, node, CANCFG_RX_SDO, d, 8u);
                printf("    %s: save sent\r\n", s_joint[bus][node - 1u]);
                pump_for(300u);
            }
        }
        printf("\r\n=== error rate done: switch MOTOR POWER off and on, then run the dump to confirm ===\r\n");
    }
#endif
#if CANCFG_RHP_ERROR_RATE
    {
        const uint8_t bus = 1u, node = 1u;          /* right hip pitch */
        FDCAN_HandleTypeDef *h = &hfdcan2;
        float want_f = RHP_ERROR_RATE;
        uint32_t want, id = 0xFFFFFFFFu, v0 = 0u, v1 = 0u, nerr = 0u;
        memcpy(&want, &want_f, sizeof(want));
        printf("\r\n=== %s: spi_encoder0 max_error_rate -> %.2f. Nothing is armed. ===\r\n",
               s_joint[bus][node - 1u], (double)RHP_ERROR_RATE);
        if ((s_hb_seen[bus] & (1u << node)) == 0u || !sdo_read_u32(h, node, EP_NODE_ID, &id)
            || id != node || !sdo_read_u32(h, node, EP_SPI0_MAX_ERROR_RATE, &v0))
        {
            printf("    cannot read it (no heartbeat or no SDO reply) - nothing written\r\n");
        }
        else
        {
            float a0, a1;
            memcpy(&a0, &v0, 4);
            (void)sdo_read_u32(h, node, 668u, &nerr);
            printf("    now: max_error_rate %.3f, n_errors %lu since power-on\r\n",
                   (double)a0, (unsigned long)nerr);
            if (v0 == want)
            {
                printf("    already %.2f - nothing written, nothing saved\r\n", (double)RHP_ERROR_RATE);
            }
            else
            {
                (void)sdo_write_u32(h, node, EP_SPI0_MAX_ERROR_RATE, want);
                if (!sdo_read_u32(h, node, EP_SPI0_MAX_ERROR_RATE, &v1) || v1 != want)
                {
                    printf("    *** DID NOT TAKE - not saved ***\r\n");
                }
                else
                {
                    memcpy(&a1, &v1, 4);
                    printf("    %.3f -> %.3f, read back ok\r\n", (double)a0, (double)a1);
                    uint8_t d[8] = { 0 };
                    d[0] = SDO_OP_WRITE;
                    d[1] = (uint8_t)(EP_SAVE_CONFIG & 0xFFu);
                    d[2] = (uint8_t)(EP_SAVE_CONFIG >> 8);
                    tx_classic(h, node, CANCFG_RX_SDO, d, 8u);
                    pump_for(300u);
                    printf("    save sent - switch MOTOR POWER off and on\r\n");
                }
            }
        }
    }
#endif
#if CANCFG_FIX_MODES
    fix_modes();
#endif
#if CANCFG_ZERO_HIP_ROLLS
    zero_hip_rolls();
#endif
#if CANCFG_FIX_KNEES
    fix_knees();
#endif
#if CANCFG_JOG
    jog();
#endif
#if CANCFG_MARK_ONLY
    mark_only();
#endif
#if CANCFG_RHR_READ
    rhr_read();
#endif
#if CANCFG_RHR_SWITCH
    rhr_switch();
#endif
#if CANCFG_RHR_SESSION
    rhr_session();
#endif
#if CANCFG_RHR_REZERO
    rhr_rezero();
#endif
    printf("\r\n=== stages done ===\r\n");
    for (;;) { HAL_Delay(1000); }
#endif

    /*
     * Sweep the candidate range on the FIRST live node of each bus. Two drives
     * with different rates is what identifies the parameters, so both buses are
     * swept and the values printed side by side.
     */
    printf("\r\nendpoint sweep %u..%u, read as uint32\r\n",
           (unsigned)SWEEP_FIRST, (unsigned)SWEEP_LAST);
    printf("  looking for: heartbeat 10 vs 100, encoder 1 vs 10\r\n");
    printf("  %-6s %-14s %-14s\r\n", "ep", "bus0 node1", "bus1 node3");

    for (uint16_t ep = SWEEP_FIRST; ep <= SWEEP_LAST; ep++)
    {
        uint32_t a = 0u, b = 0u;
        uint8_t oka = sdo_read_u32(&hfdcan1, 1u, ep, &a);
        uint8_t okb = sdo_read_u32(&hfdcan2, 3u, ep, &b);

        if (!oka && !okb) { continue; }

        const char *hint = "";
        if (oka && okb)
        {
            if (a == 10u && b == 100u) { hint = "  <== heartbeat_msg_rate_ms?"; }
            else if (a == 1u && b == 10u) { hint = "  <== encoder_msg_rate_ms?"; }
        }
        printf("  %-6u ", (unsigned)ep);
        if (oka) { printf("%-14lu ", (unsigned long)a); } else { printf("%-14s ", "-"); }
        if (okb) { printf("%-14lu", (unsigned long)b); } else { printf("%-14s", "-"); }
        printf("%s\r\n", hint);
    }

    printf("\r\nsweep done.\r\n");

#if CANCFG_WRITE
    printf("\r\n=== target: bus %u node %u (0xFF = all) ===\r\n",
           (unsigned)CANCFG_ONLY_BUS, (unsigned)CANCFG_ONLY_NODE);
    printf("\r\n=== setting rates: encoder %u ms, heartbeat %u ms, torque %u ms ===\r\n",
           (unsigned)WANT_ENCODER_MS, (unsigned)WANT_HEARTBEAT_MS,
           (unsigned)WANT_TORQUE_MS);
    printf("No axis state is commanded. Nothing is armed.\r\n");

    for (uint8_t bus = 0u; bus < 2u; bus++)
    {
        FDCAN_HandleTypeDef *h = (bus == 0u) ? &hfdcan1 : &hfdcan2;

        for (uint8_t node = 1u; node <= 4u; node++)
        {
            if ((s_hb_seen[bus] & (1u << node)) == 0u) { continue; }
            if (!targeted(bus, node)) { continue; }

            /* Confirm we are addressing the drive we think we are before
               writing a single byte to it. */
            uint32_t id = 0xFFFFFFFFu;
            if (!sdo_read_u32(h, node, EP_NODE_ID, &id) || id != node)
            {
                printf("    bus %u node %u: node_id reads %lu - SKIPPED\r\n",
                       (unsigned)bus, (unsigned)node, (unsigned long)id);
                continue;
            }

            printf("    bus %u node %u:\r\n", (unsigned)bus, (unsigned)node);
            (void)set_rate(h, node, EP_ENCODER_MS,   WANT_ENCODER_MS,   "encoder_msg_rate_ms");
            (void)set_rate(h, node, EP_HEARTBEAT_MS, WANT_HEARTBEAT_MS, "heartbeat_msg_rate_ms");
            (void)set_rate(h, node, EP_TORQUE_MS,    WANT_TORQUE_MS,    "torque_msg_rate_ms");
        }
    }

    /*
     * The proof. Read-back says the parameter holds the value; only the frame
     * count says the drive is actually SENDING at that rate, which is the
     * thing being asked for and the one check a wrong endpoint cannot pass.
     */
    printf("\r\n=== counting frames for 2 s to prove the rates took ===\r\n");
    memset((void *)s_count, 0, sizeof(s_count));
    pump_for(2000u);

    printf("    want: hb 200, enc 2000, torque 200 over 2 s\r\n");
    for (uint8_t bus = 0u; bus < 2u; bus++)
    {
        for (uint8_t node = 1u; node <= 4u; node++)
        {
            if ((s_hb_seen[bus] & (1u << node)) == 0u) { continue; }
            printf("    bus %u node %u: hb=%-5lu enc=%-5lu torque=%-5lu\r\n",
                   (unsigned)bus, (unsigned)node,
                   (unsigned long)s_count[bus][node][0],
                   (unsigned long)s_count[bus][node][1],
                   (unsigned long)s_count[bus][node][2]);
        }
    }

#if !CANCFG_SAVE
    printf("\r\nNOT SAVED. These revert when a drive is power-cycled.\r\n");
    printf("Saving reboots each drive, which drops it off the bus for a moment -\r\n");
    printf("not something to do behind someone's back while they are working on it.\r\n");
#else
    printf("\r\n=== save_configuration: writing the rates to flash ===\r\n");
    printf("Each drive REBOOTS. Still no axis state commanded, still nothing armed.\r\n");

    for (uint8_t bus = 0u; bus < 2u; bus++)
    {
        FDCAN_HandleTypeDef *h = (bus == 0u) ? &hfdcan1 : &hfdcan2;

        for (uint8_t node = 1u; node <= 4u; node++)
        {
            if ((s_hb_seen[bus] & (1u << node)) == 0u) { continue; }
            if (!targeted(bus, node)) { continue; }
#if CANCFG_ZERO_TARGET
            {
                uint8_t z[4];
                float   zero = 0.0f;

                printf("    bus %u node %u: position before zeroing %+.5f turns (%+.2f deg)\r\n",
                       (unsigned)bus, (unsigned)node, (double)s_pos[bus][node],
                       (double)(s_pos[bus][node] * 360.0f));
                memcpy(z, &zero, sizeof(z));
                tx_classic(h, node, CANCFG_SET_ABS_POS, z, 4u);
                pump_for(300u);
                printf("    bus %u node %u: Set_Absolute_Position(0) -> now %+.5f turns\r\n",
                       (unsigned)bus, (unsigned)node, (double)s_pos[bus][node]);
            }
#endif
            (void)save_node(h, bus, node);
        }
    }
#endif
#endif

    for (;;) { HAL_Delay(1000); }
}
