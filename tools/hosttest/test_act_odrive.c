/*
 * Host test for act_odrive.c - the code that actually moves the robot.
 *
 * Everything else in the App layer decides what the legs should do. This is
 * the file that tells them, so a mistake here is a mistake that reaches the
 * motors: a joint commanded to jump to a new position instead of easing into
 * it, a speed hint that wraps from "fast forwards" to "fast backwards", a
 * stop request that is sent once and then forgotten, or a command quietly
 * dropped because a queue filled up and nobody noticed.
 *
 * None of that is visible by reading. It is visible here because the two CAN
 * wires are simulated (tools/hosttest/stub/fdcan.h), so a test can look at
 * every single message the firmware puts on the wire, and can make the wire
 * misbehave on demand - block it, refuse a message, report errors - without
 * owning a robot or a bench.
 *
 * Vocabulary, since the CAN wire has its own:
 *
 *   bus       one of the two wires. Joints 0-3 are on bus 0, joints 4-7 on
 *             bus 1.
 *   node      which motor on that wire, 1 to 4.
 *   frame     one message. Its address ("identifier") packs the node and the
 *             kind of message together: (node << 5) | command.
 *   turns     the unit ODrive counts position in. One turn is one revolution.
 *
 * A note on ORDER: the tests below run in the order main() lists them, and
 * the first one has to be first. It checks what happens BEFORE the motors
 * have been set up, and there is no way to un-set-up them afterwards.
 */

#include "act_odrive.h"
#include "fdcan.h"
#include "link_proto.h"
#include "robot_config.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

static int s_fail;

#define CHECK(cond, fmt, ...)                                            \
    do {                                                                 \
        if (!(cond)) {                                                   \
            s_fail++;                                                    \
            printf("  FAIL  " fmt "\n", ##__VA_ARGS__);                  \
        }                                                                \
    } while (0)

#define NEAR(a, b, tol)  (fabsf((a) - (b)) <= (tol))

/* The command numbers, spelled the same way the ODrive manual does. */
#define CMD_HEARTBEAT     0x001u
#define CMD_SET_STATE     0x007u
#define CMD_SET_POS_GAIN  0x01Au
#define CMD_SET_VEL_GAINS 0x01Bu
#define CMD_GET_ENCODER   0x009u
#define CMD_SET_INPUT_POS 0x00Cu
#define CMD_CLEAR_ERRORS  0x018u
#define CMD_GET_TORQUES   0x01Cu
#define CMD_SET_ABS_POS   0x019u
#define CMD_SET_CTRL_MODE 0x00Bu

#define NODES_PER_BUS  4

/* ---- reading and writing the eight bytes of a frame ------------------ */

static void put_f32(uint8_t *p, float v)
{
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    p[0] = (uint8_t)(bits & 0xFFu);
    p[1] = (uint8_t)((bits >> 8) & 0xFFu);
    p[2] = (uint8_t)((bits >> 16) & 0xFFu);
    p[3] = (uint8_t)((bits >> 24) & 0xFFu);
}

static float get_f32(const uint8_t *p)
{
    uint32_t bits = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                    ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    float v;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

static int16_t get_i16(const uint8_t *p)
{
    uint16_t bits = (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8));
    int16_t  v;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

/* ---- where a joint lives, and what its frames are addressed to ------- */

static uint8_t bus_of(int joint)
{
    return (uint8_t)(joint / NODES_PER_BUS);
}

static uint32_t id_of(int joint, uint32_t cmd)
{
    uint32_t node = (uint32_t)(joint % NODES_PER_BUS) + 1u;
    return (node << 5) | cmd;
}

/* ---- looking at what the firmware sent ------------------------------- */

static const host_can_frame_t *sent_to(int joint, uint32_t cmd)
{
    uint8_t  bus = bus_of(joint);
    uint32_t id  = id_of(joint, cmd);

    for (uint32_t i = 0; i < host_can_sent_count(bus); i++)
    {
        const host_can_frame_t *f = host_can_sent(bus, i);
        if (f->identifier == id)
        {
            return f;
        }
    }
    return NULL;
}

static uint32_t count_of_cmd(uint32_t cmd)
{
    uint32_t n = 0;

    for (uint8_t bus = 0; bus < 2u; bus++)
    {
        for (uint32_t i = 0; i < host_can_sent_count(bus); i++)
        {
            if ((host_can_sent(bus, i)->identifier & 0x1Fu) == cmd)
            {
                n++;
            }
        }
    }
    return n;
}

static uint32_t total_sent(void)
{
    return host_can_sent_count(0) + host_can_sent_count(1);
}

/* ---- pretending to be a motor drive ---------------------------------- */

static void drive_reports_position(int joint, float pos, float vel)
{
    uint8_t d[8];

    put_f32(&d[0], pos);
    put_f32(&d[4], vel);
    host_can_deliver(bus_of(joint), id_of(joint, CMD_GET_ENCODER), d);
    act_on_rx(bus_of(joint));
}

static void drive_reports_state(int joint, uint32_t error, uint8_t state)
{
    uint8_t d[8] = { 0 };

    d[0] = (uint8_t)(error & 0xFFu);
    d[1] = (uint8_t)((error >> 8) & 0xFFu);
    d[2] = (uint8_t)((error >> 16) & 0xFFu);
    d[3] = (uint8_t)((error >> 24) & 0xFFu);
    d[4] = state;
    host_can_deliver(bus_of(joint), id_of(joint, CMD_HEARTBEAT), d);
    act_on_rx(bus_of(joint));
}

static void all_drives_report_running(void)
{
    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        drive_reports_state(j, 0u, (uint8_t)ODRV_AXIS_STATE_CLOSED_LOOP_CONTROL);
    }
}

/* ---- setup shared by most tests -------------------------------------- */

static void fresh_board(void)
{
    host_can_reset();
    act_init();
    host_can_forget_sent();
}

static void set_all_targets(float v)
{
    float t[NEXUS_NUM_JOINTS];

    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        t[j] = v;
    }
    act_set_targets(t);
}

static void ticks(int n)
{
    for (int i = 0; i < n; i++)
    {
        act_tick_1khz();
    }
}

/*
 * One COMMAND tick - ODRV_CMD_DIVIDER board ticks, which is how often
 * Set_Input_Pos actually reaches a drive. The board loop runs at 1 kHz but
 * addresses the motors at 500 Hz, the rate the policy was trained at
 * (act_odrive.h says why), so a test that ticks once and looks for a frame
 * finds nothing on half the ticks.
 *
 * Use this wherever a test counts what went ON THE WIRE. Tests about elapsed
 * milliseconds - staleness ages, arming retries - want raw ticks().
 */
static void cmd_tick(void)   { ticks((int)ODRV_CMD_DIVIDER); }
static void cmd_ticks(int n) { ticks(n * (int)ODRV_CMD_DIVIDER); }

/* =====================================================================
 * MUST RUN FIRST - see the note at the top of the file.
 * ===================================================================== */

static void test_the_emergency_stop_is_safe_before_startup(void)
{
    printf("emergency stop before the motors are set up\n");

    host_can_reset();

    /*
     * A failure early in startup - a clock that would not configure, a board
     * check that failed - reaches the emergency handler while the CAN
     * hardware is still untouched. Talking to it then would turn a reported
     * problem into a crash inside the very code meant to handle it.
     */
    act_emergency_idle();

    CHECK(total_sent() == 0u,
          "it put %u frames on the wire before the hardware existed",
          total_sent());
}

static void test_startup_wakes_both_wires_and_commands_nothing(void)
{
    printf("starting up\n");

    host_can_reset();
    act_init();

    CHECK(host_can_start_count(0) == 1u && host_can_start_count(1) == 1u,
          "wires started %u and %u times, expected 1 each",
          host_can_start_count(0), host_can_start_count(1));

    /* Setting up the wires must not, by itself, ask a motor to do anything. */
    CHECK(total_sent() == 0u,
          "startup sent %u frames; it should send none", total_sent());

    CHECK(act_is_armed() == 0u, "it came up already switched on for movement");

    /* Nothing has been heard from any joint yet, and "unknown" has to read as
       old rather than as a fresh zero - the estimator trusts fresh readings. */
    act_telemetry_t t;
    act_get(&t);
    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        CHECK(t.pos_age[j] == 0xFFFFu,
              "joint %d's reading came up looking %u ticks old, expected the "
              "maximum", j, t.pos_age[j]);
    }
}

static void test_the_first_move_starts_from_where_the_leg_is(void)
{
    printf("the first move after a stop\n");

    fresh_board();

    /* Joint 0 is where it is; joint 1 has not reported at all. */
    drive_reports_position(0, 1.0f, 0.0f);

    set_all_targets(2.0f);
    cmd_tick();

    /*
     * Joint 0 knows where it is, so the first command of the move should be
     * HALF the way from THERE (1.0) to the target (2.0). Half, not a quarter:
     * the segment is still four board ticks long, but the drive is only
     * addressed on two of them, so the first frame it sees is the segment's
     * midpoint. Starting from the target instead would tell the drive "be
     * somewhere else, now", and it would go there as fast as it physically
     * can.
     */
    const host_can_frame_t *f0 = sent_to(0, CMD_SET_INPUT_POS);
    CHECK(f0 != NULL, "joint 0 was sent no position command at all");
    if (f0)
    {
        CHECK(NEAR(get_f32(f0->data), 1.5f, 1e-6f),
              "joint 0's first command was %.4f turns, expected 1.5 - half "
              "the way from where it is",
              (double)get_f32(f0->data));
    }

    /*
     * Joint 1 has never reported. There is nothing to start from, so it
     * starts from the target - which is the abrupt move again, but from the
     * best guess available rather than from a stale or zero reading.
     */
    const host_can_frame_t *f1 = sent_to(1, CMD_SET_INPUT_POS);
    CHECK(f1 != NULL, "joint 1 was sent no position command at all");
    if (f1)
    {
        CHECK(NEAR(get_f32(f1->data), 2.0f, 1e-6f),
              "joint 1, with no reading of its own, was commanded to %.4f; "
              "expected the target itself, 2.0",
              (double)get_f32(f1->data));
    }
}

static void test_an_old_or_nonsense_reading_is_not_used_as_a_start(void)
{
    printf("what counts as knowing where a leg is\n");

    /* Exactly at the limit still counts. */
    fresh_board();
    drive_reports_position(0, 1.0f, 0.0f);
    ticks((int)ACT_POS_STALE_TICKS);          /* reading is now 100 ticks old */
    host_can_forget_sent();
    set_all_targets(2.0f);
    cmd_tick();

    const host_can_frame_t *f = sent_to(0, CMD_SET_INPUT_POS);
    CHECK(f && NEAR(get_f32(f->data), 1.5f, 1e-6f),
          "a reading exactly %u ticks old was refused; it should still count",
          ACT_POS_STALE_TICKS);

    /* One tick older does not. */
    fresh_board();
    drive_reports_position(0, 1.0f, 0.0f);
    ticks((int)ACT_POS_STALE_TICKS + 1);
    host_can_forget_sent();
    set_all_targets(2.0f);
    cmd_tick();

    f = sent_to(0, CMD_SET_INPUT_POS);
    CHECK(f && NEAR(get_f32(f->data), 2.0f, 1e-6f),
          "a reading %u ticks old was still used as a starting point",
          ACT_POS_STALE_TICKS + 1u);

    /*
     * And a reading that is fresh but not a number. A drive with a broken
     * encoder can report one, and it would poison every position derived
     * from it - so it is refused the same way an old one is.
     */
    fresh_board();
    drive_reports_position(0, NAN, 0.0f);
    host_can_forget_sent();
    set_all_targets(2.0f);
    cmd_tick();

    f = sent_to(0, CMD_SET_INPUT_POS);
    CHECK(f != NULL, "joint 0 was sent no position command at all");
    if (f)
    {
        CHECK(isfinite(get_f32(f->data)),
              "a nonsense reading was used as a starting point and the "
              "command sent to the drive was nonsense too");
        CHECK(NEAR(get_f32(f->data), 2.0f, 1e-6f),
              "expected the target, 2.0; got %.4f",
              (double)get_f32(f->data));
    }
}

static void test_a_move_is_spread_over_four_ticks_and_then_stops(void)
{
    printf("easing into a new target\n");

    fresh_board();
    drive_reports_position(0, 0.0f, 0.0f);
    host_can_forget_sent();

    set_all_targets(1.0f);

    /*
     * Commands arrive from the Pi at 250 Hz and the segment is still spread
     * over the four board ticks that follow - but the motors are addressed at
     * 500 Hz, so the drive is told about the SECOND and FOURTH of those: the
     * midpoint, then the endpoint. Half, then there.
     *
     * It still lands exactly on 1.0, which is the property that matters: a
     * divider that did not divide CMD_SEGMENT_TICKS evenly would skip the
     * endpoint and leave every move slightly short, and act_odrive.c has a
     * static assert against precisely that.
     */
    const float expected[2] = { 0.5f, 1.0f };

    for (int i = 0; i < 2; i++)
    {
        host_can_forget_sent();
        cmd_tick();

        const host_can_frame_t *f = sent_to(0, CMD_SET_INPUT_POS);
        CHECK(f != NULL, "no command on command-tick %d", i + 1);
        if (f)
        {
            CHECK(NEAR(get_f32(f->data), expected[i], 1e-6f),
                  "tick %d commanded %.4f turns, expected %.4f",
                  i + 1, (double)get_f32(f->data), (double)expected[i]);
        }
    }

    /*
     * With no new command the leg holds where it got to. It does NOT keep
     * extrapolating past the target, which is what a ramp that ran off the
     * end of its segment would do.
     */
    for (int i = 0; i < 20; i++)
    {
        host_can_forget_sent();
        cmd_tick();

        const host_can_frame_t *f = sent_to(0, CMD_SET_INPUT_POS);
        CHECK(f && NEAR(get_f32(f->data), 1.0f, 1e-6f),
              "%d command-ticks after arriving, the leg was commanded to %.4f "
              "instead of holding at 1.0", i + 1,
              f ? (double)get_f32(f->data) : 0.0);
        CHECK(f && get_i16(&f->data[4]) == 0,
              "a leg that has arrived was still being told it is moving");
    }
}

static void test_a_fast_move_reports_a_capped_speed_not_a_reversed_one(void)
{
    printf("the speed hint on a large move\n");

    /*
     * Alongside each position the firmware sends a speed hint, packed by
     * ODrive into a small whole number of thousandths of a turn per second.
     * It cannot hold more than about 32.7 turns/s.
     *
     * A large move easily exceeds that, and simply casting the number into
     * the small field would not clamp it - it would WRAP, turning a fast
     * forward move into a fast backward one. The drive would then be told to
     * go the wrong way at speed while the position it is given says
     * otherwise. This is the check that the clamp exists.
     */
    fresh_board();
    drive_reports_position(0, 0.0f, 0.0f);
    host_can_forget_sent();

    set_all_targets(1.0f);          /* half a turn per command tick = 250 turns/s */
    cmd_tick();

    const host_can_frame_t *f = sent_to(0, CMD_SET_INPUT_POS);
    CHECK(f != NULL, "no command sent");
    if (f)
    {
        CHECK(get_i16(&f->data[4]) == 32767,
              "a fast forward move sent a speed hint of %d; expected the "
              "maximum, 32767", get_i16(&f->data[4]));
    }

    /* And the same in the other direction. */
    fresh_board();
    drive_reports_position(0, 0.0f, 0.0f);
    host_can_forget_sent();

    set_all_targets(-1.0f);
    cmd_tick();

    f = sent_to(0, CMD_SET_INPUT_POS);
    CHECK(f != NULL, "no command sent");
    if (f)
    {
        CHECK(get_i16(&f->data[4]) == -32768,
              "a fast backward move sent a speed hint of %d; expected the "
              "minimum, -32768", get_i16(&f->data[4]));
    }
}

static void test_stopping_goes_limp_and_stays_limp(void)
{
    printf("stopping\n");

    fresh_board();
    set_all_targets(1.0f);
    act_tick_1khz();
    CHECK(act_is_armed() != 0u, "it did not report itself as switched on");

    host_can_forget_sent();
    act_disarm();

    CHECK(act_is_armed() == 0u, "it still reports itself as switched on");

    /* Every one of the eight joints is asked to go limp. */
    CHECK(count_of_cmd(CMD_SET_STATE) == (uint32_t)NEXUS_NUM_JOINTS,
          "%u joints were told to stop, expected %d",
          count_of_cmd(CMD_SET_STATE), NEXUS_NUM_JOINTS);

    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        const host_can_frame_t *f = sent_to(j, CMD_SET_STATE);
        CHECK(f != NULL, "joint %d was not told to stop", j);
        if (f)
        {
            CHECK(f->data[0] == (uint8_t)ODRV_AXIS_STATE_IDLE,
                  "joint %d was told to go to state %u, expected %u (limp)",
                  j, f->data[0], ODRV_AXIS_STATE_IDLE);
        }
    }

    /* No position commands afterwards. This is the part that matters: the
       request to go limp is advice, but silence is what actually stops it. */
    host_can_forget_sent();
    ticks(99);
    CHECK(total_sent() == 0u,
          "after stopping, %u frames were still being sent", total_sent());

    /*
     * A single request can be lost, and a drive that reboots comes back in
     * whatever state it was configured for - so a standing stop is repeated,
     * slowly. Every 100 ticks, not every tick: a wire that is already in
     * trouble does not need eight more frames a millisecond.
     */
    act_tick_1khz();
    CHECK(count_of_cmd(CMD_SET_STATE) == (uint32_t)NEXUS_NUM_JOINTS,
          "the standing stop repeated %u requests on tick 100, expected %d",
          count_of_cmd(CMD_SET_STATE), NEXUS_NUM_JOINTS);
}

static void test_switching_on_clears_only_real_errors(void)
{
    printf("switching the motors on\n");

    fresh_board();

    /* Joint 3 has tripped. Joint 7 is already running. Everyone else is
       simply sitting there. */
    drive_reports_state(3, 0x20u, (uint8_t)ODRV_AXIS_STATE_IDLE);
    drive_reports_state(7, 0u, (uint8_t)ODRV_AXIS_STATE_CLOSED_LOOP_CONTROL);
    host_can_forget_sent();

    act_request_arm();

    /*
     * Only the joint that actually tripped is asked to forget its error. An
     * error that clears itself everywhere, every time, is an error nobody
     * ever investigates.
     */
    CHECK(count_of_cmd(CMD_CLEAR_ERRORS) == 1u,
          "%u joints were asked to clear errors, expected only the one that "
          "tripped", count_of_cmd(CMD_CLEAR_ERRORS));
    CHECK(sent_to(3, CMD_CLEAR_ERRORS) != NULL,
          "the joint that tripped was not asked to clear its error");

    /*
     * Joint 7 already reported itself running, so it is left alone.
     * Re-commanding it is not free, and it would fight a drive that is
     * halfway through starting.
     */
    CHECK(count_of_cmd(CMD_SET_STATE) == (uint32_t)(NEXUS_NUM_JOINTS - 1),
          "%u joints were told to start, expected %d - the one already "
          "running should have been skipped",
          count_of_cmd(CMD_SET_STATE), NEXUS_NUM_JOINTS - 1);
    CHECK(sent_to(7, CMD_SET_STATE) == NULL,
          "a joint that was already running was told to start again");

    const host_can_frame_t *f = sent_to(0, CMD_SET_STATE);
    CHECK(f != NULL, "joint 0 was not told to start");
    if (f)
    {
        CHECK(f->data[0] == (uint8_t)ODRV_AXIS_STATE_CLOSED_LOOP_CONTROL,
              "joint 0 was told to go to state %u, expected %u (running)",
              f->data[0], ODRV_AXIS_STATE_CLOSED_LOOP_CONTROL);
    }
}

static void test_it_keeps_asking_until_every_motor_confirms(void)
{
    printf("waiting for the motors to confirm\n");

    fresh_board();
    act_request_arm();

    CHECK(act_all_closed_loop() == 0u,
          "it reported every motor running before any had said so");
    CHECK(act_not_closed_loop_mask() == 0x0FFu,
          "the list of joints not yet running was 0x%03X, expected all eight "
          "(0x0FF)", act_not_closed_loop_mask());

    /* Nothing has confirmed, so the request is repeated - slowly. */
    host_can_forget_sent();
    ticks(99);
    CHECK(total_sent() == 0u,
          "the request was repeated too eagerly: %u frames in 99 ticks",
          total_sent());

    act_tick_1khz();
    CHECK(count_of_cmd(CMD_SET_STATE) == (uint32_t)NEXUS_NUM_JOINTS,
          "tick 100 repeated %u start requests, expected %d",
          count_of_cmd(CMD_SET_STATE), NEXUS_NUM_JOINTS);

    /* Now they all confirm. */
    all_drives_report_running();
    CHECK(act_all_closed_loop() == 1u,
          "every motor reported itself running but it still says otherwise");
    CHECK(act_not_closed_loop_mask() == 0u,
          "the list of joints not yet running was 0x%03X, expected empty",
          act_not_closed_loop_mask());

    act_tick_1khz();     /* this is the tick that notices and stops asking */

    /*
     * And it really has stopped. If a motor drops out later it is NOT quietly
     * put back - which is deliberate. A joint that fell out of control on its
     * own has a reason, and starting it again without anyone deciding to
     * would hide that reason. Recovering it takes a fresh, explicit request.
     */
    drive_reports_state(2, 0u, (uint8_t)ODRV_AXIS_STATE_IDLE);
    host_can_forget_sent();
    ticks(300);
    CHECK(total_sent() == 0u,
          "a motor that dropped out was restarted without anyone asking "
          "(%u frames)", total_sent());

    /* Asking explicitly does start it - and only it. */
    act_request_arm();
    CHECK(count_of_cmd(CMD_SET_STATE) == 1u,
          "a fresh request sent %u start requests, expected only the joint "
          "that had dropped out", count_of_cmd(CMD_SET_STATE));
    CHECK(sent_to(2, CMD_SET_STATE) != NULL,
          "the joint that dropped out was not the one restarted");
}

/*
 * BACK TO STANDING with only some drives alive (2026-12-13). The arm covers
 * the joints in the mask and nothing else: only they are asked into closed
 * loop and sent positions, and "all running" means all of THEM. Failing here
 * means either one live drive can never go home (waiting on dead ones), or a
 * drive outside the arm is driven to a target nobody computed for it.
 */
static void test_a_partial_arm_touches_only_its_joints(void)
{
    printf("a partial arm drives only the joints it covers\n");

    fresh_board();
    CHECK(act_active_mask() == 0xFFu, "a fresh board arms 0x%02X, expected all eight",
          act_active_mask());

    const uint8_t mask = (uint8_t)((1u << 0) | (1u << 6));   /* L hip pitch, R knee */
    act_set_active_mask(mask);
    act_request_arm();

    CHECK(count_of_cmd(CMD_SET_STATE) == 2u,
          "%u closed-loop requests for a two-joint arm", count_of_cmd(CMD_SET_STATE));
    CHECK(count_of_cmd(CMD_SET_CTRL_MODE) == 2u,
          "%u control-mode frames for a two-joint arm", count_of_cmd(CMD_SET_CTRL_MODE));
    CHECK(sent_to(0, CMD_SET_STATE) && sent_to(6, CMD_SET_STATE),
          "the two covered joints were not the ones asked into closed loop");

    /* Changing the mask mid-arm is ignored. */
    act_set_active_mask(0xFFu);
    CHECK(act_active_mask() == mask, "the mask changed mid-arm to 0x%02X", act_active_mask());

    /* Its two joints confirm; the six dead drives never say anything. */
    drive_reports_state(0, 0u, (uint8_t)ODRV_AXIS_STATE_CLOSED_LOOP_CONTROL);
    CHECK(act_all_closed_loop() == 0u, "ready with one of its two joints running");
    drive_reports_state(6, 0u, (uint8_t)ODRV_AXIS_STATE_CLOSED_LOOP_CONTROL);
    CHECK(act_all_closed_loop() == 1u,
          "both covered joints running, yet not ready - waiting on drives it does not cover");

    host_can_forget_sent();
    set_all_targets(0.0f);
    cmd_ticks(2);
    CHECK(count_of_cmd(CMD_SET_INPUT_POS) == 4u,
          "%u position frames over two command ticks, expected 2 joints x 2",
          count_of_cmd(CMD_SET_INPUT_POS));
    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        uint8_t in = (uint8_t)(((unsigned)mask >> (unsigned)j) & 1u);
        CHECK((sent_to(j, CMD_SET_INPUT_POS) != NULL) == (in != 0u),
              "joint %d %s a position", j, in ? "was not sent" : "outside the arm was sent");
    }

    /* Disarm still idles all eight, covered or not. */
    host_can_forget_sent();
    act_disarm();
    CHECK(count_of_cmd(CMD_SET_STATE) == (uint32_t)NEXUS_NUM_JOINTS,
          "disarm sent %u IDLE requests, expected all eight", count_of_cmd(CMD_SET_STATE));
}

/*
 * A covered drive that never reaches closed loop - reports a position but
 * cannot run - is dropped from the arm and told IDLE; the others carry on.
 */
static void test_dropping_a_drive_that_cannot_run(void)
{
    printf("a drive that cannot run is dropped from a partial arm\n");

    fresh_board();
    act_set_active_mask(0x03u);              /* L hip pitch, L hip roll */
    act_request_arm();
    drive_reports_state(0, 0u, (uint8_t)ODRV_AXIS_STATE_CLOSED_LOOP_CONTROL);

    host_can_forget_sent();
    CHECK(act_drop_not_closed_loop() == 1u, "dropping one of two left nothing");
    CHECK(act_active_mask() == 0x01u, "the arm covers 0x%02X after the drop, expected 0x01",
          act_active_mask());
    CHECK(act_all_closed_loop() == 1u, "the drive that is left is running, yet not ready");
    const host_can_frame_t *f = sent_to(1, CMD_SET_STATE);
    CHECK(f && f->data[0] == (uint8_t)ODRV_AXIS_STATE_IDLE,
          "the dropped drive was not told IDLE");

    /* Nothing running at all: nothing left to arm. */
    fresh_board();
    act_set_active_mask(0x01u);
    act_request_arm();
    CHECK(act_drop_not_closed_loop() == 0u, "dropped the only joint and still says one is left");
}

static void test_a_blocked_wire_loses_commands_and_says_so(void)
{
    printf("a wire that stops carrying anything\n");

    fresh_board();

    /*
     * The hardware itself holds only three messages at a time, so the
     * firmware keeps its own queue of thirty-one behind that and feeds them in
     * as room appears. Block the wire and both fill up: three in the
     * hardware, thirty-one waiting, and everything after that is lost.
     *
     * That is the right thing to do - waiting instead would stall the
     * heartbeat that keeps the whole robot alive - but it must be COUNTED,
     * because a number above zero here is the only sign that instructions are
     * not reaching the motors.
     */
    host_can_wire_blocked(0, 1);

    set_all_targets(1.0f);
    cmd_ticks(10);                   /* 10 command ticks x 4 joints = 40 commands */

    CHECK(act_tx_dropped(0) == 6u,
          "the blocked wire lost %u commands; expected 40 sent minus the 34 "
          "it can hold", act_tx_dropped(0));
    CHECK(act_tx_dropped(1) == 0u,
          "the healthy wire lost %u commands and should have lost none",
          act_tx_dropped(1));

    /* When the wire recovers, everything still queued goes out. Nothing that
       was accepted is quietly forgotten. */
    host_can_wire_blocked(0, 0);
    host_can_forget_sent();
    act_tx_pump();

    CHECK(host_can_sent_count(0) == 31u,
          "%u queued commands went out after the wire recovered, expected the "
          "31 that were waiting", host_can_sent_count(0));
    CHECK(act_tx_dropped(0) == 6u,
          "the lost-command count changed after recovery, to %u",
          act_tx_dropped(0));
}

static void test_a_refused_message_is_kept_not_thrown_away(void)
{
    printf("a message the hardware refuses\n");

    fresh_board();
    set_all_targets(1.0f);

    /* The hardware refuses the very first message of this tick. */
    host_can_refuse_tx(0, 1u);
    cmd_tick();

    /* It must still be there. Dropping it would leave one joint holding a
       position one command out of date, with nothing reporting anything. */
    act_tx_pump();

    CHECK(host_can_sent_count(0) == (uint32_t)NODES_PER_BUS,
          "%u of %d commands survived a refusal", host_can_sent_count(0),
          NODES_PER_BUS);
    CHECK(act_tx_dropped(0) == 0u,
          "a refused message was counted as lost (%u)", act_tx_dropped(0));

    /* And in the original order - joint 0 first. */
    const host_can_frame_t *first = host_can_sent(0, 0);
    CHECK(first && first->identifier == id_of(0, CMD_SET_INPUT_POS),
          "the commands came out in a different order after the refusal");
}

static void test_replies_land_on_the_right_joint(void)
{
    printf("reading replies from the motors\n");

    fresh_board();

    uint32_t before = act_rx_count(1);

    /* Joint 7 is the fourth motor on the second wire. */
    drive_reports_position(7, 7.5f, -1.25f);

    act_telemetry_t t;
    act_get(&t);

    /* Joint 7 is the right ankle, which reads its motor encoder through
       15:1, so the drive's 7.5 / -1.25 arrive as output turns. What this
       test is about is WHICH joint they land on; the scaling has its own. */
    const float r7 = g_joint_enc_ratio[7] * g_joint_dir[7];
    CHECK(NEAR(t.pos[7], 7.5f / r7, 1e-6f),
          "joint 7's position came back as %.4f, expected %.4f",
          (double)t.pos[7], (double)(7.5f / r7));
    CHECK(NEAR(t.vel[7], -1.25f / r7, 1e-6f),
          "joint 7's speed came back as %.4f, expected %.4f",
          (double)t.vel[7], (double)(-1.25f / r7));
    CHECK(t.pos_age[7] == 0u,
          "joint 7's brand new reading looked %u ticks old", t.pos_age[7]);
    CHECK(act_rx_count(1) == before + 1u,
          "the reply count for that wire went from %u to %u, expected one more",
          before, act_rx_count(1));

    /* No other joint moved. */
    CHECK(NEAR(t.pos[2], 0.0f, 1e-6f) && NEAR(t.pos[6], 0.0f, 1e-6f),
          "a reply for joint 7 changed another joint's reading");

    /*
     * A frame addressed to a motor that does not exist is ignored, and is not
     * counted either - counting it would let noise on the wire pass for a
     * healthy motor, and "replies are still arriving" is exactly what the
     * health check uses to decide a wire is alive.
     */
    before = act_rx_count(1);
    uint8_t d[8] = { 0 };

    host_can_deliver(1, (0u << 5) | CMD_GET_ENCODER, d);   /* node 0          */
    host_can_deliver(1, (5u << 5) | CMD_GET_ENCODER, d);   /* node 5: the
                                                              waist, not part
                                                              of this build   */
    host_can_deliver(1, (6u << 5) | CMD_GET_ENCODER, d);   /* node 6          */
    act_on_rx(1);

    CHECK(act_rx_count(1) == before,
          "%u frames from motors that do not exist were counted as real",
          act_rx_count(1) - before);

    /* A trip report, and the effort reading, which ODrive puts in the second
       half of the message - the first half is what it was ASKED for. */
    drive_reports_state(4, 0x11u, (uint8_t)ODRV_AXIS_STATE_IDLE);

    uint8_t tq[8];
    put_f32(&tq[0], 9.0f);      /* asked for */
    put_f32(&tq[4], 3.5f);      /* actually doing */
    host_can_deliver(bus_of(4), id_of(4, CMD_GET_TORQUES), tq);
    act_on_rx(bus_of(4));

    act_get(&t);
    CHECK(t.axis_error[4] == 0x11u,
          "joint 4's reported problem came back as 0x%X, expected 0x11",
          t.axis_error[4]);
    CHECK(t.axis_state[4] == (uint8_t)ODRV_AXIS_STATE_IDLE,
          "joint 4's reported state came back as %u", t.axis_state[4]);
    /* Joint 4 is the right hip pitch, whose drive counts backwards against
       the URDF, so what the drive calls +3.5 the robot calls -3.5. The
       direction itself is tested on its own below; here it is only the
       half-of-the-message question. */
    CHECK(NEAR(t.torque[4], 3.5f * g_joint_dir[4], 1e-6f),
          "joint 4's effort came back as %.4f, expected %.1f - the amount it "
          "is actually applying, not the amount asked for",
          (double)t.torque[4], (double)(3.5f * g_joint_dir[4]));
}

static void test_a_reversed_drive_is_reversed_both_ways(void)
{
    printf("a drive that counts backwards is corrected going in and coming out\n");

    /*
     * The right hip pitch drive's count rises as the leg swings FORWARD, which
     * is negative in the URDF. If only the reading were corrected, the
     * estimator would be right and the gait would swing that leg the wrong way
     * - a robot that kicks forward with one leg on its first step. If only the
     * command were corrected, the gait would be right and the estimator would
     * put the right foot behind the robot when it is in front. Both halves, so
     * both are checked, and the feedforwards with them: a position flipped
     * without its torque is a joint commanded one way and pushed the other.
     */
    CHECK(g_joint_dir[NEXUS_J_R_HIP_PITCH] == -1.0f,
          "right hip pitch direction is %.1f, measured -1 on 2026-11-21",
          (double)g_joint_dir[NEXUS_J_R_HIP_PITCH]);

    /* The right ankle's motor encoder counts toes-UP, the left's toes-down.
       At +1 (until 2026-11-26) the right ankle did the mirror of every
       command, and its reading was mirrored to match, so the Pi saw a
       perfectly tracking ankle while the foot pushed the wrong way. */
    CHECK(g_joint_dir[NEXUS_J_R_ANKLE_PITCH] == -1.0f &&
              g_joint_dir[NEXUS_J_L_ANKLE_PITCH] == +1.0f,
          "ankle directions are L %.1f R %.1f, measured +1 / -1 on 2026-11-26",
          (double)g_joint_dir[NEXUS_J_L_ANKLE_PITCH],
          (double)g_joint_dir[NEXUS_J_R_ANKLE_PITCH]);

    const int j = NEXUS_J_R_HIP_PITCH;

    fresh_board();
    drive_reports_position(j, 0.10f, 0.5f);     /* the drive's own count */

    act_telemetry_t t;
    act_get(&t);
    CHECK(NEAR(t.pos[j], -0.10f, 1e-6f),
          "the drive said +0.10 turns and the robot read %.4f, expected -0.10",
          (double)t.pos[j]);
    CHECK(NEAR(t.vel[j], -0.5f, 1e-6f),
          "the drive said +0.5 turns/s and the robot read %.4f, expected -0.5",
          (double)t.vel[j]);

    /* Ask for the leg to stay exactly where it is, with a feedforward. */
    float vel[NEXUS_NUM_JOINTS] = { 0 };
    float tau[NEXUS_NUM_JOINTS] = { 0 };
    vel[j] = -0.5f;
    tau[j] = -47.0f;                    /* 47:1 -> -1.000 Nm in URDF terms */
    act_set_feedforward(vel, tau);

    float target[NEXUS_NUM_JOINTS];
    act_telemetry_t now;
    act_get(&now);
    for (int k = 0; k < NEXUS_NUM_JOINTS; k++) { target[k] = now.pos[k]; }
    act_set_targets(target);

    host_can_forget_sent();
    cmd_tick();

    const host_can_frame_t *f = sent_to(j, CMD_SET_INPUT_POS);
    CHECK(f != 0, "no position command reached the right hip");
    if (f)
    {
        CHECK(NEAR(get_f32(&f->data[0]), 0.10f, 1e-6f),
              "holding the leg still sent %.4f turns, expected the drive's own "
              "+0.10 - anything else moves the leg on arming",
              (double)get_f32(&f->data[0]));
        CHECK(get_i16(&f->data[4]) == 500,
              "the velocity hint went out as %d thousandths, expected +500",
              get_i16(&f->data[4]));
        CHECK(get_i16(&f->data[6]) == 1000,
              "the torque went out as %d thousandths, expected +1000",
              get_i16(&f->data[6]));
    }
}

static void test_a_frame_from_a_wire_that_does_not_exist_is_bounded(void)
{
    printf("a frame handed in against a wire number that cannot exist\n");

    /*
     * There are two wires. The routine that reads incoming frames is called
     * by the two interrupt handlers, which pass 0 and 1, so a larger number
     * should never arrive - but it used to work out WHICH JOINT a frame
     * belonged to by multiplying that number out, without checking it first.
     * A 2 would have filed the frame as joint 10, 11 or 12, and there are
     * only eight. The write would have gone past the end of the table and
     * landed on whichever variable happened to sit next to it in memory.
     *
     * Nothing on the board does that today. The check is here because the
     * cost of being wrong is a variable changing by itself, which is close to
     * the worst thing to have to debug on a robot, and because the same
     * routine already guarded the frame counter the same way - so half of it
     * was careful and half was not.
     *
     * Two things are being checked, by two different mechanisms. The
     * assertions below catch a bogus wire number being read from the wrong
     * place. The sanitizer job in CI catches the write that follows going
     * past the end of the table - which is why the same frame is handed in on
     * BOTH wires: without the frame on wire 1 there is nothing for the
     * unbounded version to read, and so nothing for it to misfile.
     */
    fresh_board();

    /* The reply count is deliberately never reset - it is a total since the
       board powered on, which is how the health check spots a wire going
       quiet - so compare against where it stood, not against zero. */
    uint32_t before = act_rx_count(0);

    uint8_t d[8];
    put_f32(&d[0], 4.25f);
    put_f32(&d[4], 0.0f);

    host_can_deliver(0, (1u << 5) | CMD_GET_ENCODER, d);
    host_can_deliver(1, (1u << 5) | CMD_GET_ENCODER, d);
    act_on_rx(2);            /* there is no wire 2 */

    act_telemetry_t t;
    act_get(&t);

    CHECK(NEAR(t.pos[0], 4.25f, 1e-6f),
          "a frame handed in against wire 2 was filed as joint 0 with "
          "position %.4f, expected 4.25 - it should be treated as one of the "
          "two real wires", (double)t.pos[0]);
    CHECK(act_rx_count(0) == before + 1u,
          "the reply count for wire 0 went from %u to %u, expected one more",
          before, act_rx_count(0));
}

static void test_a_reading_is_handed_over_once_and_then_ages(void)
{
    printf("freshness of readings\n");

    fresh_board();
    drive_reports_position(0, 1.0f, 0.0f);

    act_telemetry_t a, b;
    act_get(&a);
    CHECK((a.flags[0] & NEXUS_ACT_TELEM_FRESH) != 0u,
          "a reading that just arrived was not marked as new");

    /*
     * The "this is new" mark is consumed by reading it. Otherwise every
     * reader after the first would see a stale mark and believe a value that
     * had not been refreshed since.
     */
    act_get(&b);
    CHECK((b.flags[0] & NEXUS_ACT_TELEM_FRESH) == 0u,
          "the same reading was handed over as new twice");
    CHECK(NEAR(b.pos[0], 1.0f, 1e-6f),
          "the reading itself disappeared along with its mark");

    /* Age, on the other hand, is a number and keeps counting. */
    ticks(5);
    act_get(&b);
    CHECK(b.pos_age[0] == 5u,
          "after 5 ticks the reading looked %u ticks old", b.pos_age[0]);

    /* A joint never heard from sits at the top of the scale rather than
       rolling over and pretending to be brand new. */
    ticks(20);
    act_get(&b);
    CHECK(b.pos_age[NEXUS_NUM_JOINTS - 1] == 0xFFFFu,
          "a joint that has never reported now looks %u ticks old",
          b.pos_age[NEXUS_NUM_JOINTS - 1]);
}

/*
 * What a failure means on the robot: the estimator only updates its foot
 * contacts on a NEW position, and for tens of seconds at a time never saw one
 * - the 1 kHz aging ran between the frame landing and the read, so "new" was
 * gone by the time anyone looked. It dead-reckoned to metres per second.
 */
static void test_a_new_position_survives_the_aging_before_the_read(void)
{
    printf("a new position is still new after the tick's aging, and only once\n");

    fresh_board();
    drive_reports_position(2, 0.5f, 0.0f);
    ticks(1);                         /* the aging runs before the read... */

    act_telemetry_t a, b;
    act_get(&a);
    CHECK(a.pos_age[2] == 1u, "setup: age %u, expected 1 after one tick", a.pos_age[2]);
    CHECK(a.pos_new[2] == 1u, "a frame that arrived before the tick's aging was not handed over as new");
    CHECK(a.pos_new[3] == 0u, "a joint that sent nothing was handed over as new");

    act_get(&b);
    CHECK(b.pos_new[2] == 0u, "the same position was handed over as new twice");
}

/*
 * What a failure means on the robot: after a rewiring the left knee's encoder
 * picked up interference (2026-11-24). Standing still at -12.6 deg, single
 * frames read -29, -23, +10, +66 deg and straight back, with the frame's own
 * velocity near zero - and the policy steered on them at 50 Hz.
 */
static void test_a_position_glitch_is_dropped_but_real_motion_is_not(void)
{
    printf("a position that jumps further than its own velocity allows is a bad read\n");
    const int K = 2;                               /* left knee */
    const float DEG = 1.0f / 360.0f;

    fresh_board();
    act_telemetry_t a;
    drive_reports_position(K, -12.6f * DEG, 0.0f);
    ticks(1);
    drive_reports_position(K, -12.6f * DEG, 0.0f);

    /* The recorded glitches, one frame each, 1 ms apart, velocity ~0. */
    const float glitch[] = { -29.3f, -12.6f, 10.1f, -12.6f, 66.1f, -12.6f, -23.2f, -12.6f };
    for (unsigned i = 0; i < sizeof(glitch) / sizeof(glitch[0]); i++)
    {
        ticks(1);
        drive_reports_position(K, glitch[i] * DEG, 0.001f);
        act_get(&a);
        CHECK(NEAR(a.pos[K], -12.6f * DEG, 0.1f * DEG),
              "after a %.1f deg read the knee is believed at %.2f deg",
              (double)glitch[i], (double)(a.pos[K] * 360.0f));
    }
    CHECK(act_pos_rejects(K) == 4u, "%u reads dropped, expected the 4 glitches",
          (unsigned)act_pos_rejects(K));

    /* Real motion at walking speed - 300 deg/s, a frame a millisecond - is
       followed exactly: each step is within what the velocity allows. */
    float q = -12.6f * DEG;
    for (int i = 0; i < 50; i++)
    {
        q += 0.3f * DEG;
        ticks(1);
        drive_reports_position(K, q, 300.0f * DEG);
    }
    act_get(&a);
    CHECK(NEAR(a.pos[K], q, 1e-6f), "a 300 deg/s move was not followed (%.2f deg, expected %.2f)",
          (double)(a.pos[K] * 360.0f), (double)(q * 360.0f));

    /* A genuine discontinuity - an ankle re-zeroed - is believed after
       ACT_POS_GLITCH_RESYNC frames, never locked out. */
    for (int i = 0; i < 6; i++)
    {
        ticks(1);
        drive_reports_position(K, 40.0f * DEG, 0.0f);
    }
    act_get(&a);
    CHECK(NEAR(a.pos[K], 40.0f * DEG, 1e-6f), "a lasting jump to 40 deg was never accepted (%.2f deg)",
          (double)(a.pos[K] * 360.0f));
}

/*
 * What a failure means on the robot: the motor supply sagged one second into
 * a walk (a left knee drive tripped DC_BUS_UNDER_VOLTAGE, 2026-11-25) and the
 * recording had no voltage in it - the sag had to be guessed from symptoms.
 */
static void test_each_drive_bus_voltage_lands_on_its_joint(void)
{
    printf("Get_Bus_Voltage_Current: voltage and current, per joint, with an age\n");
    fresh_board();
    float vb[NEXUS_NUM_JOINTS], ib[NEXUS_NUM_JOINTS];
    uint16_t age[NEXUS_NUM_JOINTS];
    act_get_bus(vb, ib, age);
    CHECK(age[2] == 0xFFFFu, "a joint never heard from has age %u, expected 0xFFFF", age[2]);

    uint8_t d[8];
    put_f32(&d[0], 21.5f);
    put_f32(&d[4], 3.25f);
    host_can_deliver(bus_of(2), id_of(2, 0x017u), d);
    act_on_rx(bus_of(2));
    ticks(3);
    act_get_bus(vb, ib, age);
    CHECK(NEAR(vb[2], 21.5f, 1e-6f) && NEAR(ib[2], 3.25f, 1e-6f),
          "left knee bus read %.2f V %.2f A, sent 21.5 V 3.25 A", (double)vb[2], (double)ib[2]);
    CHECK(age[2] == 3u, "after 3 ticks the reading is %u old", age[2]);
    CHECK(age[6] == 0xFFFFu, "the reading also landed on joint 6");
}

static void test_a_wire_that_shuts_itself_down_is_restarted(void)
{
    printf("a wire in trouble\n");

    fresh_board();

    /* The hardware keeps a running unhappiness score for each wire. */
    host_can_set_tx_errors(0, 42u);
    act_bus_service();
    CHECK(act_tx_error_count(0) == 42u,
          "the unhappiness score read back as %u, expected 42",
          act_tx_error_count(0));

    /*
     * If that score cannot be read this time round, the last known value
     * stays. Reporting a fictitious zero would look exactly like a wire that
     * had just recovered.
     */
    host_can_break_counter_read(0, 1);
    host_can_set_tx_errors(0, 0u);
    act_bus_service();
    CHECK(act_tx_error_count(0) == 42u,
          "a failed read reported %u; it should have kept the last known 42",
          act_tx_error_count(0));
    host_can_break_counter_read(0, 0);

    /*
     * Too much unhappiness and the wire switches itself off entirely. It does
     * not come back on its own, and the only symptom is that replies quietly
     * stop - so this is the code that notices and restarts it.
     */
    uint32_t starts_before = host_can_start_count(0);
    host_can_set_bus_off(0, 1);
    act_bus_service();

    CHECK(act_bus_off_count(0) == 1u,
          "the wire shut down but the count says %u", act_bus_off_count(0));
    CHECK(host_can_start_count(0) == starts_before + 1u,
          "the wire was not restarted");

    /* A wire whose state cannot be read at all is left alone rather than
       guessed at. */
    starts_before = host_can_start_count(1);
    host_can_break_status_read(1, 1);
    host_can_set_bus_off(1, 1);
    act_bus_service();

    CHECK(act_bus_off_count(1) == 0u,
          "a wire that could not be asked was recorded as shut down anyway");
    CHECK(host_can_start_count(1) == starts_before,
          "a wire that could not be asked was restarted anyway");
    host_can_break_status_read(1, 0);

    /* Asking about a wire that does not exist answers zero rather than
       reading past the end of the two it has. */
    CHECK(act_bus_off_count(9) == 0u && act_tx_error_count(9) == 0u &&
              act_tx_dropped(9) == 0u && act_rx_count(9) == 0u,
          "asking about a third wire returned something");
}

static void test_the_emergency_stop_bypasses_everything(void)
{
    printf("the emergency stop\n");

    fresh_board();
    set_all_targets(1.0f);

    /* Bus 0 is blocked, so its queues are full and a backlog is waiting. */
    host_can_wire_blocked(0, 1);
    ticks(2);
    host_can_forget_sent();

    uint32_t dropped_before = act_tx_dropped(0);

    /*
     * This runs from a crash handler, where the ordinary queue may be exactly
     * what is broken. So it goes straight to the hardware, and it must finish
     * even when a wire will never accept anything again - hanging here would
     * strand the other wire too, and with it the other four joints.
     */
    act_emergency_idle();

    CHECK(host_can_sent_count(1) == (uint32_t)NODES_PER_BUS,
          "the healthy wire carried %u stop requests, expected %d",
          host_can_sent_count(1), NODES_PER_BUS);

    for (int j = NODES_PER_BUS; j < NEXUS_NUM_JOINTS; j++)
    {
        const host_can_frame_t *f = sent_to(j, CMD_SET_STATE);
        CHECK(f != NULL, "joint %d got no emergency stop", j);
        if (f)
        {
            CHECK(f->data[0] == (uint8_t)ODRV_AXIS_STATE_IDLE,
                  "joint %d's emergency stop asked for state %u, expected %u",
                  j, f->data[0], ODRV_AXIS_STATE_IDLE);
        }
    }

    /* It touched neither the ordinary queue nor its counters. */
    CHECK(act_tx_dropped(0) == dropped_before,
          "the emergency stop disturbed the ordinary queue's counters");

    host_can_wire_blocked(0, 0);
    host_can_forget_sent();
    act_tx_pump();
    CHECK(host_can_sent_count(0) > 0u,
          "the backlog waiting on the ordinary queue was lost");
}

/*
 * THE GAINS THE DRIVES ARE GIVEN
 *
 * Each ODrive closes its own position and velocity loops; this board only
 * sends targets. Which gains those loops use decides whether a joint tracks
 * or lags, so they cannot be left to whatever happens to be saved in each
 * drive: the board writes them on every arm, and the Pi can replace them
 * between runs while tuning.
 */
static void test_arming_writes_the_gains_to_every_drive(void)
{
    printf("arming writes the gain table to every drive\n");

    fresh_board();
    act_request_arm();

    CHECK(count_of_cmd(CMD_SET_POS_GAIN) == (uint32_t)NEXUS_NUM_JOINTS,
          "%u position gains were sent, expected one per joint",
          count_of_cmd(CMD_SET_POS_GAIN));
    CHECK(count_of_cmd(CMD_SET_VEL_GAINS) == (uint32_t)NEXUS_NUM_JOINTS,
          "%u velocity gains were sent, expected one per joint",
          count_of_cmd(CMD_SET_VEL_GAINS));

    /* The values are the table in robot_config.c, not zeros or leftovers. */
    const host_can_frame_t *f = sent_to(NEXUS_J_L_HIP_PITCH, CMD_SET_POS_GAIN);
    CHECK(f != NULL && get_f32(f->data) == g_drive_gains[NEXUS_J_L_HIP_PITCH].pos_gain,
          "left hip pitch got pos_gain %f, expected %f",
          f ? (double)get_f32(f->data) : -1.0,
          (double)g_drive_gains[NEXUS_J_L_HIP_PITCH].pos_gain);

    f = sent_to(NEXUS_J_R_ANKLE_PITCH, CMD_SET_VEL_GAINS);
    CHECK(f != NULL && get_f32(f->data) == g_drive_gains[NEXUS_J_R_ANKLE_PITCH].vel_gain &&
              get_f32(&f->data[4]) == g_drive_gains[NEXUS_J_R_ANKLE_PITCH].vel_int_gain,
          "right ankle got the wrong velocity gains");

    /*
     * And again on the next arm. A drive that browned out and rebooted comes
     * back with its own saved gains; if the board only wrote them once at
     * startup, the robot would be running gains nobody chose.
     */
    host_can_forget_sent();
    act_request_arm();
    CHECK(count_of_cmd(CMD_SET_POS_GAIN) == (uint32_t)NEXUS_NUM_JOINTS,
          "the second arm sent %u position gains, expected one per joint",
          count_of_cmd(CMD_SET_POS_GAIN));
}

/*
 * What a failure here means on the robot: a drive left in whatever mode its
 * saved config says. On 2026-11-23 four drives sat in VELOCITY_CONTROL - in
 * closed loop, no errors, ignoring every position they were sent: two hips
 * that never moved and two ankles that sagged under the robot's weight.
 */
static void test_arming_puts_every_drive_in_position_passthrough_first(void)
{
    printf("arming sets position control + passthrough on every drive, before closed loop\n");

    fresh_board();
    /* The worst case for the queue: every axis has tripped and is idle, so
       each gets gains, a mode, a clear-errors and a closed-loop request - all
       in one burst, with the wire blocked so nothing drains meanwhile. */
    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        drive_reports_state(j, 0x20u, (uint8_t)ODRV_AXIS_STATE_IDLE);
    }
    host_can_forget_sent();
    host_can_wire_blocked(0, 1);
    host_can_wire_blocked(1, 1);
    act_request_arm();
    CHECK(act_tx_dropped(0) == 0u && act_tx_dropped(1) == 0u,
          "arming with every axis tripped dropped %u + %u frames - some drive "
          "would never be asked into closed loop", act_tx_dropped(0), act_tx_dropped(1));
    host_can_wire_blocked(0, 0);
    host_can_wire_blocked(1, 0);
    act_tx_pump();
    act_tx_pump();

    CHECK(count_of_cmd(CMD_SET_CTRL_MODE) == (uint32_t)NEXUS_NUM_JOINTS,
          "%u drives were given a controller mode, expected all %d",
          count_of_cmd(CMD_SET_CTRL_MODE), NEXUS_NUM_JOINTS);

    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        const host_can_frame_t *m = sent_to(j, CMD_SET_CTRL_MODE);
        const host_can_frame_t *s = sent_to(j, CMD_SET_STATE);
        uint32_t ctl = m ? (uint32_t)m->data[0] | ((uint32_t)m->data[1] << 8) : 0u;
        uint32_t inp = m ? (uint32_t)m->data[4] | ((uint32_t)m->data[5] << 8) : 0u;

        CHECK(m != NULL && ctl == 3u && inp == 1u,
              "joint %d: controller mode %u / input %u, expected 3 (position) / 1 (passthrough)",
              j, (unsigned)ctl, (unsigned)inp);
        /* The mode must land before the axis goes into closed loop, or the
           first closed-loop instants run in the old mode. Frames on one bus
           go out in queue order, so the earlier pointer was sent first. */
        CHECK(m != NULL && s != NULL && m < s,
              "joint %d: the closed-loop request went out before the mode", j);
        /* Clear_Errors shares the arm's frame buffer; its byte 0 is the
           Identify flag, so mode bytes left in it would blink every drive. */
        const host_can_frame_t *c = sent_to(j, CMD_CLEAR_ERRORS);
        CHECK(c != NULL && c->data[0] == 0u && c->data[4] == 0u,
              "joint %d: Clear_Errors carried bytes %u/%u from another frame", j,
              c ? (unsigned)c->data[0] : 99u, c ? (unsigned)c->data[4] : 99u);
    }
}

static void test_the_pi_can_replace_the_gains_between_runs(void)
{
    printf("gains from the Pi are written now and kept for the next arm\n");

    fresh_board();

    drive_gains_t g[NEXUS_NUM_JOINTS];
    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        g[j].pos_gain     = 12.0f + (float)j;
        g[j].vel_gain     = 0.5f;
        g[j].vel_int_gain = 2.5f;
    }

    CHECK(act_set_gains(g) == 1u, "gains were refused on an idle board");

    const host_can_frame_t *f = sent_to(3, CMD_SET_POS_GAIN);
    CHECK(f != NULL && get_f32(f->data) == 15.0f,
          "joint 3 got pos_gain %f, expected 15", f ? (double)get_f32(f->data) : -1.0);

    drive_gains_t back[NEXUS_NUM_JOINTS];
    act_get_gains(back);
    CHECK(back[3].pos_gain == 15.0f && back[3].vel_int_gain == 2.5f,
          "the board did not keep the gains it was given");

    /* The next arm uses them, not the compiled-in table. */
    host_can_forget_sent();
    act_request_arm();
    f = sent_to(3, CMD_SET_POS_GAIN);
    CHECK(f != NULL && get_f32(f->data) == 15.0f,
          "arming went back to the built-in gains");
}

static void test_gains_are_refused_while_the_robot_is_driving(void)
{
    printf("gains are refused while the robot is being driven\n");

    fresh_board();
    act_request_arm();
    all_drives_report_running();
    set_all_targets(0.5f);              /* now driving */
    ticks(1);

    drive_gains_t g[NEXUS_NUM_JOINTS];
    act_get_gains(g);
    float before = g[0].pos_gain;
    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        g[j].pos_gain = 99.0f;
    }

    host_can_forget_sent();
    CHECK(act_set_gains(g) == 0u,
          "a gain change was accepted mid-stride - a step change in torque "
          "with a leg's weight behind it");
    CHECK(count_of_cmd(CMD_SET_POS_GAIN) == 0u, "gain frames went out anyway");

    act_get_gains(g);
    CHECK(g[0].pos_gain == before,
          "the refused gains were kept anyway (%f)", (double)g[0].pos_gain);

    /* Stop driving and the same change is accepted. */
    act_disarm();
    CHECK(act_set_gains(g) == 1u, "gains were still refused after disarming");
}

static void test_the_torque_feedforward_reaches_the_wire_in_motor_nm(void)
{
    printf("the gait's torque goes out as motor torque, not output torque\n");

    /*
     * Those two bytes were hardcoded to zero until the policy's gait arrived,
     * and a drive with no torque feedforward has to make the whole gait torque
     * out of position error. So the verdict here is: did anything arrive, and
     * was it CONVERTED.
     *
     * Torque_FF is MOTOR Nm and the gait table is OUTPUT Nm, so the number on
     * the wire must be the input divided by that joint's gear ratio. Joint 0
     * is hip pitch at 47:1, so 47 Nm in must come out as 1.000 Nm, which is
     * 1000 in the field's thousandths. Sending 47 Nm unconverted would be 47x
     * the torque with a leg's weight behind it, and it would look exactly like
     * a gain that needed turning down.
     */
    fresh_board();
    drive_reports_position(0, 0.0f, 0.0f);

    float vel[NEXUS_NUM_JOINTS] = { 0 };
    float tau[NEXUS_NUM_JOINTS] = { 0 };
    tau[0] = 47.0f;                     /* hip pitch, 47:1 -> 1.000 Nm motor */
    tau[1] = -26.0f;                    /* hip roll,  26:1 -> -1.000 Nm      */
    tau[3] = 15.21f;                    /* ankle,  15.21:1 -> 1.000 Nm       */
    act_set_feedforward(vel, tau);

    set_all_targets(0.0f);
    host_can_forget_sent();
    cmd_tick();

    const host_can_frame_t *f0 = sent_to(0, CMD_SET_INPUT_POS);
    CHECK(f0 && get_i16(&f0->data[6]) == 1000,
          "hip pitch: 47 Nm at the output went out as %d thousandths of a "
          "motor Nm, expected 1000 (47 / 47:1)",
          f0 ? get_i16(&f0->data[6]) : 0);

    const host_can_frame_t *f1 = sent_to(1, CMD_SET_INPUT_POS);
    CHECK(f1 && get_i16(&f1->data[6]) == -1000,
          "hip roll: -26 Nm went out as %d, expected -1000 (26:1)",
          f1 ? get_i16(&f1->data[6]) : 0);

    const host_can_frame_t *f3 = sent_to(3, CMD_SET_INPUT_POS);
    CHECK(f3 && get_i16(&f3->data[6]) == 1000,
          "ankle pitch: 15.21 Nm went out as %d, expected 1000 (15.21:1)",
          f3 ? get_i16(&f3->data[6]) : 0);

    /* A joint given no torque sends none - not a stale neighbour's. */
    const host_can_frame_t *f2 = sent_to(2, CMD_SET_INPUT_POS);
    CHECK(f2 && get_i16(&f2->data[6]) == 0,
          "knee was given no feedforward but %d went out",
          f2 ? get_i16(&f2->data[6]) : -1);
}

static void test_the_feedforward_refuses_nonsense_rather_than_packing_it(void)
{
    printf("a nonsense feedforward becomes zero, not whatever the cast gives\n");

    /*
     * A NaN cast to int16 in C is undefined - on this core it can come out as
     * anything, including the field's maximum, which is full torque. Zero is
     * the only safe reading of "I do not know": a drive with no feedforward
     * tracks worse, a drive with a random one is dangerous.
     */
    fresh_board();
    drive_reports_position(0, 0.0f, 0.0f);

    float vel[NEXUS_NUM_JOINTS] = { 0 };
    float tau[NEXUS_NUM_JOINTS] = { 0 };
    tau[0] = NAN;
    tau[1] = INFINITY;
    act_set_feedforward(vel, tau);

    set_all_targets(0.0f);
    host_can_forget_sent();
    cmd_tick();

    for (int j = 0; j < 2; j++)
    {
        const host_can_frame_t *f = sent_to(j, CMD_SET_INPUT_POS);
        CHECK(f != NULL, "joint %d was sent nothing", j);
        if (f)
        {
            CHECK(get_i16(&f->data[6]) == 0,
                  "joint %d: a non-finite torque was packed as %d",
                  j, get_i16(&f->data[6]));
        }
    }
}

static void test_a_huge_torque_clamps_instead_of_wrapping_sign(void)
{
    printf("a torque too big for the field clamps, not wraps\n");

    /*
     * The same trap as the velocity hint, and the same reason it matters: an
     * out-of-range float cast to int16 WRAPS, so the largest possible forward
     * torque becomes the largest possible reverse one. On a leg carrying the
     * robot that is the difference between pushing and pulling.
     */
    fresh_board();
    drive_reports_position(0, 0.0f, 0.0f);

    float vel[NEXUS_NUM_JOINTS] = { 0 };
    float tau[NEXUS_NUM_JOINTS] = { 0 };
    tau[0] =  100000.0f;                /* / 47 is still far over 32.767 Nm */
    tau[1] = -100000.0f;
    act_set_feedforward(vel, tau);

    set_all_targets(0.0f);
    host_can_forget_sent();
    cmd_tick();

    const host_can_frame_t *f0 = sent_to(0, CMD_SET_INPUT_POS);
    CHECK(f0 && get_i16(&f0->data[6]) == 32767,
          "a huge forward torque went out as %d; expected the maximum, 32767",
          f0 ? get_i16(&f0->data[6]) : 0);

    const host_can_frame_t *f1 = sent_to(1, CMD_SET_INPUT_POS);
    CHECK(f1 && get_i16(&f1->data[6]) == -32768,
          "a huge reverse torque went out as %d; expected the minimum, -32768",
          f1 ? get_i16(&f1->data[6]) : 0);
}

static void test_the_velocity_hint_is_the_gait_not_the_target_slope(void)
{
    printf("the speed hint is the gait's own velocity once one is given\n");

    /*
     * Before the policy's gait there was no velocity to send, so the firmware
     * sent the slope of its own interpolated target. Those are different
     * quantities: the slope is how fast the COMMAND is changing, residual and
     * interpolator staircase included, while the gait's velocity is how fast
     * the motion is meant to be going. Training used the second.
     *
     * Checked by moving the target a long way - a slope of hundreds of turns/s
     * - while handing over a small gait velocity. If the slope were still
     * winning, the field would be clamped at its maximum.
     */
    fresh_board();
    drive_reports_position(0, 0.0f, 0.0f);

    float vel[NEXUS_NUM_JOINTS] = { 0 };
    float tau[NEXUS_NUM_JOINTS] = { 0 };
    vel[0] = 0.25f;                     /* 250 thousandths of a turn/s */
    act_set_feedforward(vel, tau);

    set_all_targets(1.0f);              /* slope would be ~250 turns/s */
    host_can_forget_sent();
    cmd_tick();

    const host_can_frame_t *f = sent_to(0, CMD_SET_INPUT_POS);
    CHECK(f && get_i16(&f->data[4]) == 250,
          "the speed hint was %d; expected 250 - the gait's 0.25 turns/s, not "
          "the target's own slope, which would have clamped at 32767",
          f ? get_i16(&f->data[4]) : 0);
}

static void test_the_target_that_went_out_can_be_read_back(void)
{
    printf("what each drive was told is reported back for tuning\n");

    fresh_board();

    float sent[NEXUS_NUM_JOINTS];
    CHECK(act_get_sent_targets(sent) == 0u,
          "a board that is not driving claims it is");

    act_request_arm();
    all_drives_report_running();
    set_all_targets(1.0f);
    cmd_tick();

    CHECK(act_get_sent_targets(sent) == 1u, "a driving board claims it is not");

    const host_can_frame_t *f = sent_to(0, CMD_SET_INPUT_POS);
    CHECK(f != NULL && NEAR(sent[0], get_f32(f->data), 1e-6f),
          "joint 0 reports %f as its target but %f went on the wire",
          (double)sent[0], f ? (double)get_f32(f->data) : -1.0);

    act_disarm();
    CHECK(act_get_sent_targets(sent) == 0u,
          "a disarmed board still claims to be driving");
}

static void test_the_left_ankle_motor_encoder_is_scaled_both_ways(void)
{
    printf("the left ankle reads its motor encoder: /15.21 in, x15.21 out, torque untouched\n");

    /*
     * The left ankle's drive uses its commutation encoder behind a 15.21:1
     * box (15 until 2026-12-14, when the builder gave the exact ratio), so it
     * speaks motor turns. Unscaled, a 10 degree gait command turns that ankle
     * 0.7 degrees and the estimator sees it 15x bent. Expected values are
     * written first: the drive says 1.521 motor turns and 3.042 motor turns/s,
     * the robot must read 0.1 turns and 0.2 turns/s of ankle.
     */
    const int j = NEXUS_J_L_ANKLE_PITCH;

    CHECK(g_joint_enc_ratio[j] == 15.21f,
          "left ankle encoder ratio is %.2f, stated 15.21:1 commutation encoder",
          (double)g_joint_enc_ratio[j]);
    CHECK(g_joint_enc_ratio[NEXUS_J_R_ANKLE_PITCH] == 15.21f,
          "right ankle reads its commutation encoder too since 2026-11-22 (15.21), is %.2f",
          (double)g_joint_enc_ratio[NEXUS_J_R_ANKLE_PITCH]);
    /* The right hip roll, since 2026-12-14: its load encoder died, so it reads
       its motor through the 26:1 box like an ankle. */
    CHECK(g_joint_enc_ratio[NEXUS_J_R_HIP_ROLL] == 26.0f,
          "right hip roll reads its motor encoder since 2026-12-14 (26), is %.2f",
          (double)g_joint_enc_ratio[NEXUS_J_R_HIP_ROLL]);
    for (int k = 0; k < NEXUS_NUM_JOINTS; k++)
    {
        if ((k != NEXUS_J_L_ANKLE_PITCH) && (k != NEXUS_J_R_ANKLE_PITCH) &&
            (k != NEXUS_J_R_HIP_ROLL))
        {
            CHECK(g_joint_enc_ratio[k] == 1.0f,
                  "joint %d is load-side and must read 1:1, is %.1f", k,
                  (double)g_joint_enc_ratio[k]);
        }
    }

    fresh_board();
    drive_reports_position(j, 1.521f, 3.042f);

    act_telemetry_t t;
    act_get(&t);
    CHECK(NEAR(t.pos[j], 0.1f, 1e-6f),
          "drive said 1.521 motor turns, robot read %.4f, expected 0.1", (double)t.pos[j]);
    CHECK(NEAR(t.vel[j], 0.2f, 1e-6f),
          "drive said 3.042 motor turns/s, robot read %.4f, expected 0.2", (double)t.vel[j]);

    /* Torque is motor torque from every drive; the encoder's shaft does not
       change it. 0.5 motor Nm in must come out as 0.5. */
    uint8_t tq[8];
    put_f32(&tq[0], 0.0f);
    put_f32(&tq[4], 0.5f);
    host_can_deliver(bus_of(j), id_of(j, CMD_GET_TORQUES), tq);
    act_on_rx(bus_of(j));
    act_get(&t);
    CHECK(NEAR(t.torque[j], 0.5f, 1e-6f),
          "torque came back %.4f, expected the drive's own 0.5", (double)t.torque[j]);

    /* Hold where it is, with a velocity hint: the wire must carry motor
       units - 1.521 turns, and 0.2 x 15.21 = 3.042 turns/s = 3042 thousandths
       (a count either way: the int16 cast truncates). */
    float vel[NEXUS_NUM_JOINTS] = { 0 };
    float tau[NEXUS_NUM_JOINTS] = { 0 };
    vel[j] = 0.2f;
    act_set_feedforward(vel, tau);

    float target[NEXUS_NUM_JOINTS];
    for (int k = 0; k < NEXUS_NUM_JOINTS; k++) { target[k] = t.pos[k]; }
    act_set_targets(target);
    host_can_forget_sent();
    cmd_tick();

    const host_can_frame_t *f = sent_to(j, CMD_SET_INPUT_POS);
    CHECK(f != 0, "no position command reached the left ankle");
    if (f)
    {
        CHECK(NEAR(get_f32(&f->data[0]), 1.521f, 1e-5f),
              "holding still sent %.4f, expected the drive's own 1.521 motor turns "
              "- anything else moves the ankle on arming", (double)get_f32(&f->data[0]));
        CHECK(abs(get_i16(&f->data[4]) - 3042) <= 1,
              "velocity hint went out as %d thousandths, expected 3042 (0.2 x 15.21)",
              get_i16(&f->data[4]));
    }
}

static void test_set_abs_pos_speaks_each_drive_s_own_units_and_never_while_driving(void)
{
    printf("Set_Absolute_Position: drive units on the wire, refused while armed\n");

    /*
     * Expected, written first: the left ankle reads its motor through 15.21:1,
     * so "this ankle is at 0.1 turns" is 1.521 motor turns on the wire; the
     * right hip pitch counts backwards, so 0.1 is -0.1; zero is zero for
     * both. While driving nothing may be sent - a drive told mid-stride that
     * it is somewhere else leaps to make it true.
     */
    fresh_board();
    host_can_forget_sent();

    CHECK(act_set_abs_pos(NEXUS_J_L_ANKLE_PITCH, 0.1f) == 1u, "left ankle refused while idle");
    act_tx_pump();
    const host_can_frame_t *f = sent_to(NEXUS_J_L_ANKLE_PITCH, CMD_SET_ABS_POS);
    CHECK(f && NEAR(get_f32(&f->data[0]), 1.521f, 1e-5f),
          "left ankle 0.1 turns went out as %.4f, expected 1.521 motor turns",
          f ? (double)get_f32(&f->data[0]) : -1.0);

    host_can_forget_sent();
    CHECK(act_set_abs_pos(NEXUS_J_R_HIP_PITCH, 0.1f) == 1u, "right hip refused while idle");
    act_tx_pump();
    f = sent_to(NEXUS_J_R_HIP_PITCH, CMD_SET_ABS_POS);
    CHECK(f && NEAR(get_f32(&f->data[0]), -0.1f, 1e-6f),
          "right hip 0.1 turns went out as %.4f, expected -0.1 (it counts backwards)",
          f ? (double)get_f32(&f->data[0]) : -1.0);

    host_can_forget_sent();
    CHECK(act_set_abs_pos(NEXUS_J_R_ANKLE_PITCH, 0.0f) == 1u, "right ankle zero refused");
    act_tx_pump();
    f = sent_to(NEXUS_J_R_ANKLE_PITCH, CMD_SET_ABS_POS);
    CHECK(f && get_f32(&f->data[0]) == 0.0f, "zero did not go out as 0.0");

    CHECK(act_set_abs_pos(NEXUS_NUM_JOINTS, 0.0f) == 0u, "a joint that does not exist was accepted");
    CHECK(act_set_abs_pos(NEXUS_J_L_ANKLE_PITCH, NAN) == 0u, "NaN was accepted");

    /* Armed: refused, and nothing on the wire. */
    for (int j = 0; j < NEXUS_NUM_JOINTS; j++) { drive_reports_position(j, 0.0f, 0.0f); }
    set_all_targets(0.0f);
    host_can_forget_sent();
    CHECK(act_set_abs_pos(NEXUS_J_L_ANKLE_PITCH, 0.0f) == 0u,
          "Set_Absolute_Position accepted while the robot is driving");
    act_tx_pump();
    CHECK(sent_to(NEXUS_J_L_ANKLE_PITCH, CMD_SET_ABS_POS) == 0,
          "a position redefinition reached a drive mid-run");
}

int main(void)
{
    printf("act_odrive.c host tests\n");
    printf("-----------------------\n");

    /* First, and it has to be: there is no way back to "not set up yet". */
    test_the_emergency_stop_is_safe_before_startup();

    test_startup_wakes_both_wires_and_commands_nothing();
    test_the_first_move_starts_from_where_the_leg_is();
    test_an_old_or_nonsense_reading_is_not_used_as_a_start();
    test_a_move_is_spread_over_four_ticks_and_then_stops();
    test_a_fast_move_reports_a_capped_speed_not_a_reversed_one();
    test_stopping_goes_limp_and_stays_limp();
    test_switching_on_clears_only_real_errors();
    test_it_keeps_asking_until_every_motor_confirms();
    test_a_partial_arm_touches_only_its_joints();
    test_dropping_a_drive_that_cannot_run();
    test_a_blocked_wire_loses_commands_and_says_so();
    test_a_refused_message_is_kept_not_thrown_away();
    test_replies_land_on_the_right_joint();
    test_a_reversed_drive_is_reversed_both_ways();
    test_the_left_ankle_motor_encoder_is_scaled_both_ways();
    test_set_abs_pos_speaks_each_drive_s_own_units_and_never_while_driving();
    test_a_frame_from_a_wire_that_does_not_exist_is_bounded();
    test_a_reading_is_handed_over_once_and_then_ages();
    test_a_new_position_survives_the_aging_before_the_read();
    test_a_position_glitch_is_dropped_but_real_motion_is_not();
    test_each_drive_bus_voltage_lands_on_its_joint();
    test_a_wire_that_shuts_itself_down_is_restarted();
    test_the_emergency_stop_bypasses_everything();
    test_arming_writes_the_gains_to_every_drive();
    test_arming_puts_every_drive_in_position_passthrough_first();
    test_the_pi_can_replace_the_gains_between_runs();
    test_gains_are_refused_while_the_robot_is_driving();
    test_the_target_that_went_out_can_be_read_back();
    test_the_torque_feedforward_reaches_the_wire_in_motor_nm();
    test_the_feedforward_refuses_nonsense_rather_than_packing_it();
    test_a_huge_torque_clamps_instead_of_wrapping_sign();
    test_the_velocity_hint_is_the_gait_not_the_target_slope();

    printf("-----------------------\n");
    if (s_fail)
    {
        printf("FAILED (%d)\n", s_fail);
        return 1;
    }
    printf("PASSED (0 failures)\n");
    return 0;
}
