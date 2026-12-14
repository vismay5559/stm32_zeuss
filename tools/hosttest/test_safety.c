/*
 * Host test for safety.c - the state machine that decides whether a command
 * from the Pi is allowed to reach ten actuators.
 *
 * Everything this file asserts is a rule that, if it silently stopped
 * holding, would not show up as a crash or a log line. It would show up as a
 * robot that kept moving after the thing controlling it stopped existing.
 */

#include "safety.h"
#include "act_odrive.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* ---- stubs for the actuator driver ---------------------------------- */

static int     s_disarm_calls;
static int     s_arm_requests;
static uint8_t s_closed_loop = 1;   /* drives are ready unless a test says not */
static int     s_drop_calls;
static uint8_t s_drop_leaves = 1;   /* act_drop_not_closed_loop: a joint is left */

static int s_clear_latched_calls;

void health_clear_latched(void)   { s_clear_latched_calls++; }
void act_disarm(void)             { s_disarm_calls++; }
uint8_t act_is_armed(void)        { return 0; }
void act_request_arm(void)        { s_arm_requests++; }
uint8_t act_all_closed_loop(void) { return s_closed_loop; }
uint8_t act_drop_not_closed_loop(void)
{
    s_drop_calls++;
    if (s_drop_leaves)
    {
        s_closed_loop = 1;          /* what is left is all in closed loop */
    }
    return s_drop_leaves;
}

/* ---- harness --------------------------------------------------------- */

static int s_fail;

#define CHECK(cond, fmt, ...)                                            \
    do {                                                                 \
        if (!(cond)) {                                                   \
            s_fail++;                                                    \
            printf("  FAIL  " fmt "\n", ##__VA_ARGS__);                  \
        }                                                                \
    } while (0)

static uint32_t s_seq;

/*
 * The reference the residual is added to. Zero for most tests, so a residual
 * IS the target and every pre-residual test keeps its meaning. The envelope
 * tests set it, because a joint is driven past its limit by the sum, and the
 * sum is the only place that can happen once the residual itself is bounded.
 */
static float s_ref[NEXUS_NUM_JOINTS];

/*
 * A residual that is legal on EVERY joint.
 *
 * SAFETY_MAX_RESIDUAL_TURNS is one uniform bound (0.1 turn, 36 deg) and the
 * per-joint envelope is much tighter than that in places - hip roll's whole
 * range is 0.08 turns - so half the residual limit is not a legal step on
 * every joint, which is what these tests want when they are testing something
 * else. The two limits are deliberately different things: the residual bound
 * catches a diverged policy cheaply, g_joint_limit catches what the joint can
 * actually be asked to do.
 */
static float legal_step_turns(void)
{
    float smallest = g_joint_limit[0].max_turns;

    for (int j = 1; j < NEXUS_NUM_JOINTS; j++)
    {
        if (g_joint_limit[j].max_turns < smallest)
        {
            smallest = g_joint_limit[j].max_turns;
        }
        if (-g_joint_limit[j].min_turns < smallest)
        {
            smallest = -g_joint_limit[j].min_turns;
        }
    }
    return 0.3f * smallest;
}

static nexus_cmd_t make_cmd(float pos, uint16_t flags)
{
    nexus_cmd_t c;

    memset(&c, 0, sizeof(c));
    c.sync    = NEXUS_SYNC;
    c.msg_id  = NEXUS_MSG_COMMAND;
    c.version = NEXUS_PROTO_VERSION;
    c.seq     = ++s_seq;
    c.flags   = flags;

    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        c.residual[j] = pos;
    }
    return c;
}

/* Drive the machine to ARMED from a cold start. */
static void arm(float pos)
{
    safety_init();
    memset(s_ref, 0, sizeof(s_ref));
    s_seq = 0;
    s_disarm_calls = 0;
    s_arm_requests = 0;
    s_clear_latched_calls = 0;
    s_closed_loop  = 1;

    safety_tick(0);                       /* BOOT -> IDLE */

    float t[NEXUS_NUM_JOINTS];
    nexus_cmd_t c = make_cmd(pos, NEXUS_CMD_ENABLE);
    (void)safety_accept_command(&c, s_ref, t);
}

/* ---- tests ----------------------------------------------------------- */

static void test_boot_refuses_commands(void)
{
    printf("BOOT refuses commands until the watched subsystems are healthy\n");

    safety_init();
    memset(s_ref, 0, sizeof(s_ref));
    s_seq = 0;
    s_closed_loop = 1;

    float t[NEXUS_NUM_JOINTS];
    nexus_cmd_t c = make_cmd(0.0f, NEXUS_CMD_ENABLE);

    CHECK(safety_state() == SAFETY_BOOT, "did not start in BOOT");
    CHECK(safety_accept_command(&c, s_ref, t) == 0, "accepted a command while in BOOT");

    /*
     * A subsystem that is still coming up holds BOOT. HEALTH_IMU rather than
     * HEALTH_LINK on purpose: a fatal fault would latch FAULT and pull the
     * re-arm handshake into a test that is not about recovery.
     */
    safety_tick(HEALTH_IMU);
    CHECK(safety_state() == SAFETY_BOOT, "left BOOT while a subsystem was faulted");

    c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    CHECK(safety_accept_command(&c, s_ref, t) == 0,
          "accepted a command before the subsystems were healthy");

    /*
     * But not a silent CAN bus (2026-12-13): with every drive on one leg
     * unpowered the board sat in BOOT for good, and the one live drive on the
     * other leg could not be sent home. Arming checks the drives itself.
     */
    safety_tick(HEALTH_CAN2);
    CHECK(safety_state() == SAFETY_IDLE,
          "a silent CAN bus held BOOT (%s) - one live drive could never go home",
          safety_state_name());

    c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    CHECK(safety_accept_command(&c, s_ref, t) == 1, "refused a good command from IDLE");
    CHECK(safety_state() == SAFETY_ARMED, "did not arm on a good command");
}

/* The whole reason this file exists. */
static void test_link_loss_disarms(void)
{
    printf("a lost link takes the actuators away\n");

    arm(0.0f);
    CHECK(safety_state() == SAFETY_ARMED, "setup: not armed");
    s_disarm_calls = 0;

    safety_tick(HEALTH_LINK);

    CHECK(safety_state() == SAFETY_FAULT, "did not fault on HEALTH_LINK");
    CHECK(s_disarm_calls == 1, "act_disarm() called %d times, expected 1",
          s_disarm_calls);

    /* Repeated ticks in fault must not re-issue the disarm every millisecond. */
    safety_tick(HEALTH_LINK);
    safety_tick(HEALTH_LINK);
    CHECK(s_disarm_calls == 1, "re-disarmed while already faulted (%d calls)",
          s_disarm_calls);
}

static void test_missed_deadline_disarms(void)
{
    printf("a missed control deadline takes the actuators away\n");

    arm(0.0f);
    s_disarm_calls = 0;

    safety_tick(HEALTH_TIMING);
    CHECK(safety_state() == SAFETY_FAULT, "did not fault on HEALTH_TIMING");
    CHECK(s_disarm_calls == 1, "did not disarm on HEALTH_TIMING");
}

/* A degraded estimate is the Pi's problem to handle; it must not idle the
   robot on its own, or a single dropped IMU sample stops the machine. */
static void test_sensor_faults_do_not_disarm(void)
{
    printf("a degraded sensor does not idle the robot by itself\n");

    arm(0.0f);
    s_disarm_calls = 0;

    safety_tick(HEALTH_IMU | HEALTH_ENC | HEALTH_CAN1);

    CHECK(safety_state() == SAFETY_ARMED, "faulted on a non-fatal health bit");
    CHECK(s_disarm_calls == 0, "disarmed on a non-fatal health bit");
}

static void test_fault_requires_explicit_rearm(void)
{
    printf("recovery needs an ENABLE-off handshake, not just a clean link\n");

    arm(0.0f);
    safety_tick(HEALTH_LINK);
    CHECK(safety_state() == SAFETY_FAULT, "setup: not faulted");

    safety_tick(0);
    CHECK(safety_state() == SAFETY_IDLE, "did not return to IDLE when clean");

    float t[NEXUS_NUM_JOINTS];

    /* Still enabled: must NOT come straight back under the Pi's control. */
    nexus_cmd_t c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    CHECK(safety_accept_command(&c, s_ref, t) == 0, "re-armed without a handshake");
    CHECK(safety_state() != SAFETY_ARMED, "re-armed without a handshake");

    /* The Pi drops ENABLE, acknowledging it lost control... */
    s_clear_latched_calls = 0;
    c = make_cmd(0.0f, 0);
    (void)safety_accept_command(&c, s_ref, t);

    /*
     * The handshake must also acknowledge the latched timing fault. Without
     * this, one missed tick locks the robot out for the rest of the session -
     * health.c latches HEALTH_TIMING, safety.c treats it as fatal, and the
     * recovery path below can never complete.
     */
    CHECK(s_clear_latched_calls == 1,
          "the re-arm handshake did not acknowledge the latched fault "
          "(%d calls)", s_clear_latched_calls);

    /* ...and only now may it take the robot back. */
    c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    CHECK(safety_accept_command(&c, s_ref, t) == 1, "refused a proper re-arm");
    CHECK(safety_state() == SAFETY_ARMED, "did not arm after the handshake");
}

static void test_enable_off_stands_down(void)
{
    printf("ENABLE off stands the actuators down\n");

    arm(0.0f);
    s_disarm_calls = 0;
    s_clear_latched_calls = 0;

    float t[NEXUS_NUM_JOINTS];
    nexus_cmd_t c = make_cmd(0.0f, 0);

    CHECK(safety_accept_command(&c, s_ref, t) == 0, "acted on a disabled command");
    CHECK(safety_state() == SAFETY_IDLE, "did not stand down on ENABLE off");
    CHECK(s_disarm_calls == 1, "did not disarm on ENABLE off");

    /* A routine stand-down is not a fault acknowledgement. Clearing the
       latched fault on every disabled command would defeat the latch. */
    CHECK(s_clear_latched_calls == 0,
          "a routine stand-down cleared the latched fault (%d calls)",
          s_clear_latched_calls);
}

static void test_rejects_nan_and_out_of_range(void)
{
    printf("NaN and out-of-range targets are refused\n");

    float t[NEXUS_NUM_JOINTS];

    arm(0.0f);
    uint32_t before = safety_rejected();

    nexus_cmd_t c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    c.residual[3] = (float)NAN;
    CHECK(safety_accept_command(&c, s_ref, t) == 0, "accepted a NaN target");

    c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    c.residual[7] = (float)INFINITY;
    CHECK(safety_accept_command(&c, s_ref, t) == 0, "accepted an infinite target");

    /* The envelope is per joint now (g_joint_limit), so the over-range value
       is taken from THAT joint's own limit rather than one pair of scalars.
       Joint 0 is left hip pitch. */
    c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    s_ref[0] = g_joint_limit[0].max_turns + 1.0f;
    CHECK(safety_accept_command(&c, s_ref, t) == 0, "accepted an over-range target");

    c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    s_ref[0] = g_joint_limit[0].min_turns - 1.0f;
    CHECK(safety_accept_command(&c, s_ref, t) == 0, "accepted an under-range target");

    CHECK(safety_rejected() == before + 4,
          "rejection counter = %u, expected %u",
          safety_rejected(), before + 4);
}

static void test_slew_limit(void)
{
    printf("a target that jumps too far in one command is refused\n");

    float t[NEXUS_NUM_JOINTS];

    arm(0.0f);

    nexus_cmd_t c = make_cmd(legal_step_turns(), NEXUS_CMD_ENABLE);
    CHECK(safety_accept_command(&c, s_ref, t) == 1, "refused a legal step");

    c = make_cmd(SAFETY_MAX_STEP_TURNS * 0.5f + SAFETY_MAX_STEP_TURNS + 0.1f,
                 NEXUS_CMD_ENABLE);
    CHECK(safety_accept_command(&c, s_ref, t) == 0, "accepted an oversized step");

    /* The refused command must not have moved the reference. A rejected
       frame that still updates s_last_pos would let a policy walk the robot
       anywhere one rejected step at a time. */
    c = make_cmd(legal_step_turns(), NEXUS_CMD_ENABLE);
    CHECK(safety_accept_command(&c, s_ref, t) == 1,
          "a rejected command moved the slew reference");
}

static void test_replayed_and_stale_seq(void)
{
    printf("replayed and out-of-order frames are refused\n");

    float t[NEXUS_NUM_JOINTS];

    arm(0.0f);

    nexus_cmd_t good = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    CHECK(safety_accept_command(&good, s_ref, t) == 1, "refused a fresh command");

    /* Exact replay. */
    CHECK(safety_accept_command(&good, s_ref, t) == 0, "accepted a replayed frame");

    /* Older sequence number. */
    nexus_cmd_t old = good;
    old.seq = good.seq - 5u;
    CHECK(safety_accept_command(&old, s_ref, t) == 0, "accepted a stale frame");

    /* Sequence wrap must still read as forward motion, not as stale. */
    safety_init();
    memset(s_ref, 0, sizeof(s_ref));
    s_seq = 0;
    s_closed_loop = 1;
    safety_tick(0);

    nexus_cmd_t a = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    a.seq = 0xFFFFFFFEu;
    CHECK(safety_accept_command(&a, s_ref, t) == 1, "setup: refused first command");

    nexus_cmd_t b = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    b.seq = 1u;                    /* wrapped past 0xFFFFFFFF */
    CHECK(safety_accept_command(&b, s_ref, t) == 1,
          "treated a wrapped sequence number as stale");
}

/*
 * The Pi's command counter starts from 0 every time its link node starts. A
 * sequence check that only a reboot of THIS board resets would read every
 * command of the new session as stale - rejected until the new counter passed
 * the old one, which after a few minutes of running is never in practice. The
 * rejections fault the board, the enable-off handshake clears the fault, the
 * next enabled command is rejected again, and the robot cannot be re-armed.
 *
 * An explicit ENABLE off is where a new command session begins, and it is
 * already required before re-arming after a fault, so that is where the
 * sequence baseline resets. Replays WITHIN a session stay refused.
 */
static void test_new_session_after_restart(void)
{
    printf("a restarted Pi, counting from 0 again, can re-arm after ENABLE off\n");

    float t[NEXUS_NUM_JOINTS];

    arm(0.0f);
    for (int i = 0; i < 1000; i++)
    {
        nexus_cmd_t c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
        (void)safety_accept_command(&c, s_ref, t);
    }
    CHECK(safety_state() == SAFETY_ARMED, "setup: not armed after 1000 commands");

    /* The old session ends; the link faults while nothing is sending. */
    safety_tick(HEALTH_LINK);
    CHECK(safety_state() == SAFETY_FAULT, "setup: link loss did not fault");

    /* New session: counter restarts, handshake first. */
    s_seq = 0;
    nexus_cmd_t off = make_cmd(0.0f, 0);
    (void)safety_accept_command(&off, s_ref, t);
    safety_tick(0);
    CHECK(safety_state() == SAFETY_IDLE, "handshake did not return to IDLE");

    nexus_cmd_t on = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    CHECK(safety_accept_command(&on, s_ref, t) == 1,
          "refused the new session's first enabled command (seq %u after %u)",
          (unsigned)on.seq, 1001u);
    CHECK(safety_state() == SAFETY_ARMED, "new session did not re-arm");

    /* Protection within the new session is unchanged. */
    CHECK(safety_accept_command(&on, s_ref, t) == 0, "accepted a replay in the new session");

    /* A routine stand-down and resume, same Pi, counter continuing: still fine. */
    nexus_cmd_t down = make_cmd(0.0f, 0);
    (void)safety_accept_command(&down, s_ref, t);
    nexus_cmd_t up = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    CHECK(safety_accept_command(&up, s_ref, t) == 1, "refused resume after stand-down");

    /* ...and an old frame replayed after that stand-down is not a new session. */
    nexus_cmd_t stale = up;
    stale.seq = up.seq - 3u;
    CHECK(safety_accept_command(&stale, s_ref, t) == 0,
          "accepted an older frame after a stand-down and resume");
}

static void test_sustained_garbage_faults(void)
{
    printf("a sustained run of bad commands faults the link\n");

    float t[NEXUS_NUM_JOINTS];

    arm(0.0f);
    s_disarm_calls = 0;

    for (unsigned i = 0; i < SAFETY_MAX_REJECTS; i++)
    {
        nexus_cmd_t c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
        c.residual[0] = (float)NAN;
        (void)safety_accept_command(&c, s_ref, t);
    }

    CHECK(safety_state() == SAFETY_FAULT,
          "still %s after %u rejected commands",
          safety_state_name(), SAFETY_MAX_REJECTS);
    CHECK(s_disarm_calls == 1, "did not disarm after sustained garbage");
}

static void test_good_command_passes_through_intact(void)
{
    printf("an accepted command reaches the caller unmodified\n");

    float t[NEXUS_NUM_JOINTS];

    safety_init();
    memset(s_ref, 0, sizeof(s_ref));
    s_seq = 0;
    s_closed_loop = 1;
    safety_tick(0);

    /*
     * A distinct LEGAL residual per joint. It was 0.01 * j, which reached
     * 0.07 turns on joint 7 - fine against the old +/-10 turn envelope and
     * outside the real one, so the command was refused and the test was
     * measuring the envelope rather than the pass-through it is named for.
     * A fraction of each joint's own limit is legal by construction.
     */
    nexus_cmd_t c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    float want[NEXUS_NUM_JOINTS];

    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        want[j] = 0.1f * g_joint_limit[j].max_turns * (float)(j + 1)
                  / (float)NEXUS_NUM_JOINTS;
        c.residual[j] = want[j];
    }

    CHECK(safety_accept_command(&c, s_ref, t) == 1, "refused a good command");

    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        CHECK(t[j] == want[j],
              "joint %d came through as %f, expected %f",
              j, (double)t[j], (double)want[j]);
    }
}

/*
 * The firmware used to send position commands to drives that might be sitting
 * in IDLE, and never notice. Nothing moved, and nothing said why.
 */
static void test_arms_the_drives_before_commanding(void)
{
    printf("drives are put into closed loop before any command is acted on\n");

    safety_init();
    memset(s_ref, 0, sizeof(s_ref));
    s_seq = 0;
    s_arm_requests = 0;
    s_disarm_calls = 0;
    s_closed_loop  = 0;              /* drives are idle */
    safety_tick(0);

    float t[NEXUS_NUM_JOINTS];
    nexus_cmd_t c = make_cmd(0.0f, NEXUS_CMD_ENABLE);

    CHECK(safety_accept_command(&c, s_ref, t) == 0,
          "commanded actuators that were not in closed loop");
    CHECK(s_arm_requests == 1, "did not ask the drives to arm");
    CHECK(safety_state() != SAFETY_ARMED, "reported ARMED with idle drives");

    /* Drives arrive in closed loop; the next command goes through. */
    s_closed_loop = 1;
    c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    CHECK(safety_accept_command(&c, s_ref, t) == 1, "refused a command once armed");
    CHECK(safety_state() == SAFETY_ARMED, "did not reach ARMED");
}

static void test_drives_that_never_arm_fault(void)
{
    printf("drives that never reach closed loop fault rather than hang\n");

    safety_init();
    memset(s_ref, 0, sizeof(s_ref));
    s_seq = 0;
    s_arm_requests = 0;
    s_disarm_calls = 0;
    s_closed_loop  = 0;
    safety_tick(0);

    float t[NEXUS_NUM_JOINTS];

    for (unsigned i = 0; i < SAFETY_ARM_TIMEOUT_CMDS; i++)
    {
        nexus_cmd_t c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
        (void)safety_accept_command(&c, s_ref, t);
    }

    CHECK(safety_state() == SAFETY_FAULT,
          "still %s after %u commands with the drives refusing to arm",
          safety_state_name(), SAFETY_ARM_TIMEOUT_CMDS);
    CHECK(s_disarm_calls == 1, "did not disarm after failing to arm");
}

/*
 * BACK TO STANDING with a drive that reports a position but cannot run - the
 * right knee, NOT_CALIBRATED, 2026-12-05. A partial arm lets that drive go
 * and arms the rest; a full arm still faults (the test above); and a partial
 * arm with nothing left faults too. Failing the first case means one bad drive
 * keeps every good one from going home.
 */
static void test_partial_arm_drops_stragglers(void)
{
    printf("a partial arm drops the drives that cannot reach closed loop\n");

    float t[NEXUS_NUM_JOINTS];

    for (int left = 1; left >= 0; left--)
    {
        safety_init();
        memset(s_ref, 0, sizeof(s_ref));
        s_seq          = 0;
        s_disarm_calls = 0;
        s_drop_calls   = 0;
        s_closed_loop  = 0;
        s_drop_leaves  = (uint8_t)left;
        safety_tick(0);
        safety_partial_arm(1);

        uint8_t accepted = 0;
        for (unsigned i = 0; i < SAFETY_ARM_TIMEOUT_CMDS; i++)
        {
            nexus_cmd_t c = make_cmd(0.0f, NEXUS_CMD_ENABLE | NEXUS_CMD_RETURN);
            accepted = safety_accept_command(&c, s_ref, t);
        }

        CHECK(s_drop_calls == 1, "dropped %d times, expected once at the timeout",
              s_drop_calls);
        if (left)
        {
            CHECK(accepted && (safety_state() == SAFETY_ARMED),
                  "partial arm %s with a live drive left after dropping the dead one",
                  safety_state_name());
        }
        else
        {
            CHECK(safety_state() == SAFETY_FAULT,
                  "partial arm %s with no drive left - should fault", safety_state_name());
        }
    }

    s_drop_leaves = 1;
    safety_partial_arm(0);
}

/*
 * 2026-12-14: the robot crouched to knees 77 / 60 deg, ankles -52, outside
 * the stored gait's envelope (knee <= 53, ankle >= -39). A BACK TO STANDING
 * out of idle must start from THERE - it only moves toward zero - so its arm
 * (safety_partial_arm) works in g_recover_joint_limit. Every other arm keeps
 * refusing the same pose. Failing the first half means a crouched robot can
 * only be stood up by hand; failing the second means the gait envelope
 * stopped guarding anything.
 */
static void test_return_starts_from_a_crouch(void)
{
    printf("BACK TO STANDING arms from a crouch the gait envelope refuses\n");

    float t[NEXUS_NUM_JOINTS];
    for (int partial = 1; partial >= 0; partial--)
    {
        safety_init();
        memset(s_ref, 0, sizeof(s_ref));
        s_ref[2] = 77.0f / 360.0f;            /* left knee */
        s_ref[3] = -52.0f / 360.0f;           /* left ankle */
        s_seq = 0;
        s_closed_loop = 1;
        safety_tick(0);
        safety_partial_arm((uint8_t)partial);
        nexus_cmd_t c = make_cmd(0.0f, NEXUS_CMD_ENABLE | NEXUS_CMD_RETURN);
        uint8_t ok = safety_accept_command(&c, s_ref, t);
        if (partial)
        {
            CHECK(ok == 1u, "a return from knee 77 / ankle -52 was refused - the robot cannot stand up");
        }
        else
        {
            CHECK(ok == 0u, "a non-return arm accepted knee 77 deg, outside the gait envelope");
        }
    }
    safety_partial_arm(0);
}

/*
 * The residual is a correction, not a trajectory.
 *
 * Two separate bounds, and both matter. A policy that emits a large value must
 * not be able to fling a joint, so the residual is bounded on its own. And a
 * residual well inside that bound can still take a joint past its envelope
 * when the reference is already near one, so the sum is bounded again.
 */
static void test_residual_bounds(void)
{
    float t[NEXUS_NUM_JOINTS];

    printf("a residual larger than the limit is refused\n");
    arm(0.0f);

    nexus_cmd_t c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    c.residual[2] = SAFETY_MAX_RESIDUAL_TURNS * 1.5f;
    CHECK(safety_accept_command(&c, s_ref, t) == 0,
          "accepted a residual beyond the limit");

    c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    c.residual[2] = -SAFETY_MAX_RESIDUAL_TURNS * 1.5f;
    CHECK(safety_accept_command(&c, s_ref, t) == 0,
          "accepted a large negative residual");

    printf("a legal residual on a reference near the limit is refused\n");
    arm(0.0f);
    s_ref[4] = g_joint_limit[4].max_turns - (SAFETY_MAX_RESIDUAL_TURNS * 0.5f);
    c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    c.residual[4] = SAFETY_MAX_RESIDUAL_TURNS;
    CHECK(safety_accept_command(&c, s_ref, t) == 0,
          "accepted a sum outside the envelope");

    printf("the reference alone drives the joint when the residual is zero\n");
    arm(0.0f);
    /* Half of this joint's own limit - 0.25 turns was 90 degrees, legal only
       against the old scalar envelope. */
    const float ref1 = 0.5f * g_joint_limit[1].max_turns;
    s_ref[1] = ref1;
    c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    CHECK(safety_accept_command(&c, s_ref, t) == 1,
          "refused a zero residual on a valid reference");
    CHECK(t[1] == ref1, "reference did not reach the drives: got %f",
          (double)t[1]);

    printf("a broken reference is refused even with a zero residual\n");
    arm(0.0f);
    s_ref[6] = (float)NAN;
    c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    CHECK(safety_accept_command(&c, s_ref, t) == 0,
          "accepted a NaN reference");
}

/*
 * POLICY MODE (protocol v13). The pure-RL policy's residual is its ABSOLUTE
 * target minus the standing pose, and a swing knee is 70 degrees from that
 * pose. In gait mode that is a diverged policy and must be refused; in policy
 * mode it is a normal stride and must not be - a refusal there is a healthy
 * robot faulting mid-step. Both directions are checked, so neither mode's
 * limits can leak into the other's.
 */
static void arm_policy(void)
{
    safety_init();
    safety_policy_mode(1);
    memset(s_ref, 0, sizeof(s_ref));
    s_seq = 0;
    s_disarm_calls = 0;
    s_arm_requests = 0;
    s_clear_latched_calls = 0;
    s_closed_loop  = 1;

    safety_tick(0);                       /* BOOT -> IDLE */

    float t[NEXUS_NUM_JOINTS];
    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        s_ref[j] = g_policy_stand_turns[j];
    }
    nexus_cmd_t c = make_cmd(0.0f, NEXUS_CMD_ENABLE | NEXUS_CMD_POLICY);
    (void)safety_accept_command(&c, s_ref, t);
}

static void test_policy_mode(void)
{
    float t[NEXUS_NUM_JOINTS];
    const int knee = NEXUS_J_L_KNEE_PITCH;
    /* a swing knee: 92 deg bent, the most the policy used in simulation */
    const float swing = 92.0f / 360.0f;

    printf("policy mode accepts the policy's swing knee; the stored gait refuses it\n");
    arm_policy();
    CHECK(safety_state() == SAFETY_ARMED, "did not arm in policy mode");
    CHECK(safety_is_policy_mode() == 1, "policy mode did not stick");
    CHECK(safety_joint_limits() == g_policy_joint_limit, "wrong envelope in policy mode");

    nexus_cmd_t c = make_cmd(0.0f, NEXUS_CMD_ENABLE | NEXUS_CMD_POLICY);
    c.residual[knee] = swing - g_policy_stand_turns[knee];
    CHECK(safety_accept_command(&c, s_ref, t) == 1,
          "policy mode refused a 92 deg knee - a working policy would fault mid-stride");
    CHECK(fabsf(t[knee] - swing) < 1e-6f, "the drive was not given the target: %f",
          (double)t[knee]);

    arm(0.0f);
    CHECK(safety_is_policy_mode() == 0, "safety_init left policy mode on");
    CHECK(safety_joint_limits() == g_joint_limit, "wrong envelope for the stored gait");
    c = make_cmd(0.0f, NEXUS_CMD_ENABLE);
    c.residual[knee] = SAFETY_MAX_RESIDUAL_TURNS * 0.9f;
    s_ref[knee] = swing - c.residual[knee];
    CHECK(safety_accept_command(&c, s_ref, t) == 0,
          "the stored gait accepted a 92 deg knee, past its envelope");

    printf("policy mode still refuses a target past its own envelope\n");
    arm_policy();
    c = make_cmd(0.0f, NEXUS_CMD_ENABLE | NEXUS_CMD_POLICY);
    c.residual[knee] = (g_policy_joint_limit[knee].max_turns + 2.0f / 360.0f) -
                       g_policy_stand_turns[knee];
    CHECK(safety_accept_command(&c, s_ref, t) == 0,
          "policy mode accepted a knee past its envelope");
    c = make_cmd(0.0f, NEXUS_CMD_ENABLE | NEXUS_CMD_POLICY);
    c.residual[NEXUS_J_R_HIP_ROLL] = 50.0f / 360.0f;
    CHECK(safety_accept_command(&c, s_ref, t) == 0,
          "policy mode accepted a 50 deg hip roll, past the policy's 45");
}

int main(void)
{
    printf("safety.c host tests\n-------------------\n");

    test_boot_refuses_commands();
    test_link_loss_disarms();
    test_missed_deadline_disarms();
    test_sensor_faults_do_not_disarm();
    test_fault_requires_explicit_rearm();
    test_enable_off_stands_down();
    test_rejects_nan_and_out_of_range();
    test_slew_limit();
    test_replayed_and_stale_seq();
    test_new_session_after_restart();
    test_sustained_garbage_faults();
    test_good_command_passes_through_intact();
    test_arms_the_drives_before_commanding();
    test_drives_that_never_arm_fault();
    test_partial_arm_drops_stragglers();
    test_return_starts_from_a_crouch();
    test_residual_bounds();
    test_policy_mode();

    printf("-------------------\n%s (%d failure%s)\n",
           s_fail ? "FAILED" : "PASSED", s_fail, s_fail == 1 ? "" : "s");

    return s_fail ? 1 : 0;
}
