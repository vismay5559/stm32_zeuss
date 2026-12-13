#ifndef ACT_ODRIVE_H
#define ACT_ODRIVE_H

/*
 * Set_Input_Pos goes out every OTHER tick - 500 Hz, not 1 kHz.
 *
 * 500 Hz is the rate the POLICY WAS TRAINED AT: zeus_env.py runs its drive law
 * at DT_PHYS 0.002 and says so. A board sending at 1 kHz is not more accurate,
 * it is sending a rate nothing in training ever saw, four times faster than
 * the 250 Hz command stream that feeds it, and each drive closes its own
 * position loop at 8 kHz off whichever target arrived last either way.
 *
 * It is also half the bus. With eight drives, four to a bus, Set_Input_Pos was
 * 4000 of the 8800 frames a second; at 500 Hz the bus runs at 43% instead of
 * 58%. Raising the data rate is the weaker lever - about 30 us of every frame
 * is the 1 Mbit arbitration phase, which no data rate shortens.
 *
 * ONLY this message is divided. Encoder estimates stay at 1 kHz because the
 * estimator needs a fresh joint angle every tick, and the heartbeat and torque
 * telemetry stay at 100 Hz.
 *
 * CMD_SEGMENT_TICKS must stay a multiple of this, so the last tick of a
 * segment is always a tick that transmits - otherwise the drive never receives
 * the segment's endpoint and every command lands slightly short. act_odrive.c
 * asserts it.
 */
#define ODRV_CMD_DIVIDER          2u


#include <stdint.h>
#include "link_proto.h"
#include "robot_config.h"

/* ODrive axis states, from CANSimple's Heartbeat and Set_Axis_State. */
#define ODRV_AXIS_STATE_UNDEFINED            0u
#define ODRV_AXIS_STATE_IDLE                 1u
#define ODRV_AXIS_STATE_CLOSED_LOOP_CONTROL  8u

/*
 * How long a joint's position may go unheard before it stops counting as a
 * measurement, in 1 kHz ticks.
 *
 * This MUST be looser than the drives' configured encoder message rate
 * (ODrive's `axis.config.can.encoder_msg_rate_ms`) or every joint reads as
 * stale forever. It must also be far tighter than the 200 ms at which
 * health.c notices a bus has gone completely silent: the danger here is not a
 * dead bus, it is one joint quietly repeating its last value while the
 * estimator anchors a contact on it.
 */
#define ACT_POS_STALE_TICKS  100u

typedef struct
{
    float    pos[NEXUS_NUM_JOINTS];
    float    vel[NEXUS_NUM_JOINTS];
    float    torque[NEXUS_NUM_JOINTS];
    uint32_t axis_error[NEXUS_NUM_JOINTS];
    uint8_t  axis_state[NEXUS_NUM_JOINTS];
    uint8_t  flags[NEXUS_NUM_JOINTS];

    /*
     * Ticks since this joint last reported a position, saturating.
     *
     * flags[] carries NEXUS_ACT_TELEM_FRESH, but act_get() clears it every
     * tick - so it answers "did a frame arrive in the last millisecond",
     * which flaps on any drive that reports slower than 1 kHz. Anything
     * deciding whether to TRUST a position wants this instead.
     */
    uint16_t pos_age[NEXUS_NUM_JOINTS];

    /*
     * 1 if a position frame arrived since the previous act_get(), else 0 -
     * set by the RX interrupt, cleared by act_get(), so every frame is handed
     * over exactly once whenever in the tick it lands.
     *
     * This is "is there a NEW measurement", which pos_age == 0 is not:
     * act_tick_1khz() ages every position at the start of the tick, before
     * act_get() reads it, so age 0 only survived for a frame that landed in
     * the few microseconds between the two. The drives send at very nearly
     * 1 kHz on their own clocks, so for tens of seconds at a time no frame
     * landed there, the estimator made no contact updates and dead-reckoned
     * to metres per second, then snapped back when the phase came round
     * again (2026-11-23, stand2 recording: snaps 33 s apart).
     */
    uint8_t  pos_new[NEXUS_NUM_JOINTS];
} act_telemetry_t;

/*
 * Get the motors ready to talk to. Call once at startup, before anything else
 * here. The motors are not switched on for movement at this point.
 */
void act_init(void);
/*
 * The hardware calls this by itself whenever a motor sends something back.
 * Nothing else should call it. `bus_index` says which of the two wires it
 * came in on.
 */
void act_on_rx(uint8_t bus_index);
/*
 * Tell every joint where to go, one target per joint.
 *
 * Do not call this directly with something the Pi sent - safety.c checks
 * instructions first, and this function trusts what it is given completely.
 */
void act_set_targets(const float target_pos[NEXUS_NUM_JOINTS]);

/*
 * The gait's own velocity and torque at the current phase, one per joint, in
 * OUTPUT-shaft units (turns/s and Nm). Call it every tick, before
 * act_tick_1khz().
 *
 * These are FEEDFORWARD: they tell each drive what the motion needs before it
 * has any position error to work from. Without them a drive has to manufacture
 * the whole gait torque out of error alone, so the limb lags its reference and
 * the lag compounds across the stride.
 *
 * Why it is separate from act_set_targets(): a target arrives with a command,
 * at 250 Hz, and is then interpolated. The feedforward comes from the gait
 * clock, which moves every tick, so latching it with the command would feed
 * the drives a value up to 4 ms stale and a staircase instead of a curve.
 *
 * TORQUE IS CONVERTED HERE, not by the caller: Torque_FF on the wire is MOTOR
 * Nm and these are output Nm, so each is divided by its own gear ratio
 * (g_joint_gear). Velocity passes through unscaled - see the note on
 * g_joint_gear about the ankle.
 *
 * Calling it with NULLs, or never calling it, leaves both at zero, which is
 * what the firmware did before and is still what the single-leg test does.
 */
void act_set_feedforward(const float vel_turns_s[NEXUS_NUM_JOINTS],
                         const float torque_out_nm[NEXUS_NUM_JOINTS]);

/*
 * What each drive was last actually told, in output-shaft turns - the
 * interpolated value act_tick_1khz() put on the wire, not the target it was
 * working towards. Returns 0 if nothing is being driven, in which case the
 * values are stale.
 *
 * This is the number to plot a measured position against when tuning: it has
 * been through the reference, the residual, the safety envelope, the slew
 * limit and the interpolator, which is everything between the policy and the
 * motor.
 */
uint8_t act_get_sent_targets(float out[NEXUS_NUM_JOINTS]);

/*
 * Replace the gains written to the drives, and write them now.
 *
 * Returns 0 - changing nothing - if the robot is driving; gains are a
 * between-runs thing. The table is re-sent on every arm, so a drive that
 * reboots comes back with these rather than its own saved values.
 */
uint8_t act_set_gains(const drive_gains_t gains[NEXUS_NUM_JOINTS]);

/* Arm with g_policy_gains (policy mode, NEXUS_CMD_POLICY) instead of the
   pushed or default gains. Takes effect at the next arm - see act_odrive.c. */
void act_use_policy_gains(uint8_t on);


/* The gains currently in force. */
void act_get_gains(drive_gains_t out[NEXUS_NUM_JOINTS]);

/*
 * Redefine where a joint's drive says it is: Set_Absolute_Position, so that
 * its position reads out_turns (output turns, URDF convention) from now on.
 * Moves nothing. Refused (returns 0) while the board is driving, for a joint
 * that does not exist, or for a non-finite value.
 *
 * Used for the ankles, whose drives come back from every reboot without a
 * valid position: see NEXUS_CMD_ZERO_ANKLES in link_proto.h.
 */
uint8_t act_set_abs_pos(uint8_t joint, float out_turns);
/*
 * The regular motor work: send out the current targets and ask for fresh
 * readings back. Call once per heartbeat.
 */
void act_tick_1khz(void);
/*
 * Copy out the newest readings from every motor - where each joint is, how
 * fast it is moving, how hard it is working, and whether it is reporting a
 * problem.
 *
 * Interrupts are held off for the moment it takes to copy, so the readings
 * all describe the same instant rather than being stitched together from two.
 */
void act_get(act_telemetry_t *out);

/*
 * Stop commanding position and ask every axis to go to IDLE.
 *
 * Idempotent and safe to call every tick while faulted; the request is only
 * re-sent periodically, not at 1 kHz. After this, act_tick_1khz() emits
 * nothing until a new target arrives.
 */
/*
 * Tell the motors to stop holding position and go limp. The robot will sag
 * under its own weight, so this is for a machine on a stand or already on the
 * ground, not one standing up.
 */
void act_disarm(void);

/* Non-zero while position commands are being sent. */
/* Whether the motors are currently switched on for movement. */
uint8_t act_is_armed(void);

/*
 * Last-resort disarm for fault handlers.
 *
 * Pushes Set_Axis_State(IDLE) straight into the hardware TX FIFOs with
 * bounded spins, bypassing the software queue and the main loop entirely, so
 * it works with interrupts disabled and a wedged application. Best-effort by
 * nature - it cannot confirm the drives heard it - but a CAN frame that
 * probably lands beats ten actuators holding torque for certain.
 */
/*
 * Stop the motors immediately, from anywhere, including the emergency
 * shutdown path.
 *
 * Safe to call before the motors have even been set up - it checks first,
 * because something failing very early in startup would otherwise crash
 * inside the very code meant to handle the failure.
 */
void act_emergency_idle(void);

/*
 * Ask every axis to enter closed-loop control, and clear any latched errors
 * first.
 *
 * The firmware used to do neither: it sent position commands and assumed ten
 * drives had been put into closed loop by hand before power-on. That is a
 * reasonable bench posture and an untenable one for a machine that is supposed
 * to come up on its own - and it meant an axis that tripped mid-run could only
 * be recovered by someone with a laptop.
 *
 * Idempotent; the request is repeated at a low rate until the axes report they
 * arrived. Errors are cleared only here, on an explicit arm - never
 * automatically, because an error that clears itself is an error nobody
 * investigates.
 */
/*
 * Ask the motors to switch on for movement.
 *
 * A motor that has previously tripped refuses to start until its recorded
 * error is cleared, so this clears them - once, here, on a deliberate
 * request. Errors are never cleared automatically, so "something went wrong"
 * stays visible until a person, or the Pi, actually asks to start again.
 */
void act_request_arm(void);

/* Non-zero once every axis reports CLOSED_LOOP_CONTROL on its heartbeat. */
/*
 * Whether every motor has confirmed it is actively holding its position.
 *
 * Asking a motor to switch on and it agreeing are two different things. The
 * robot should not be treated as ready to move until this says yes.
 */
uint8_t act_all_closed_loop(void);

/* Bitmask of joints NOT in closed loop, for diagnostics. */
/*
 * Which specific motors have NOT confirmed they are holding position - one
 * yes/no per joint. Useful when the robot refuses to start and you need to
 * know which joint is the hold-up.
 */
uint16_t act_not_closed_loop_mask(void);

/*
 * Which joints the next arm covers, bit j for joint j - all eight unless set
 * otherwise. Ignored while armed or arming. A joint outside the mask is never
 * asked into closed loop or sent a position; act_all_closed_loop() looks only
 * at the joints inside it. For BACK TO STANDING with drives missing (app.c).
 */
void    act_set_active_mask(uint8_t mask);
uint8_t act_active_mask(void);

/*
 * Take the joints that have not reached closed loop out of the arm, and send
 * them IDLE. Non-zero if any joint is left. For a partial arm only (safety.c):
 * a drive that reports a position but cannot run - NOT_CALIBRATED, say - must
 * not stop the others going home.
 */
uint8_t act_drop_not_closed_loop(void);

/*
 * Poll both buses for protocol errors and drive bus-off recovery.
 *
 * Call once per tick. A bus that reaches bus-off stays there forever
 * otherwise: nothing in the driver noticed, and the only symptom was
 * act_rx_count() quietly ceasing to change.
 */
/*
 * Check on the health of the two wires the motors are on, and recover a wire
 * that has shut itself down. Call once per heartbeat.
 *
 * A wire that sees too many errors switches itself off completely and will
 * not come back on its own. Without this, the only visible symptom would be
 * motors that quietly stopped replying.
 */
void act_bus_service(void);

/* Times each bus has entered bus-off since boot. */
/*
 * How many times this wire has shut itself down from too many errors. Should
 * be zero. Anything else points at wiring, connectors or interference rather
 * than at the software.
 */
uint32_t act_bus_off_count(uint8_t bus);

/* Transmit error counter, the leading indicator that a bus is failing. */
/*
 * How unhappy this wire is right now, as a running score kept by the
 * hardware. It climbs on failures and falls on successes, so a number sitting
 * steadily above zero means messages are still getting through but the wire
 * is struggling - an early warning before it shuts down entirely.
 */
uint8_t act_tx_error_count(uint8_t bus);

/* Moves queued frames into the hardware TX FIFO. Must be called often from
   the main loop - see the queue comment in act_odrive.c. */
/*
 * Move queued messages out to the motors. Call often - much more than once
 * per heartbeat.
 *
 * The hardware can only hold a few messages at a time, so the rest wait in a
 * queue. Calling this frequently keeps that queue draining, which is what
 * gets each heartbeat's messages onto the wire inside that heartbeat.
 */
void act_tx_pump(void);

/* Non-zero means that bus is oversubscribed and frames are being lost. */
/*
 * How many messages were thrown away because the queue was full. Anything
 * other than zero means instructions are not reaching the motors.
 */
uint32_t act_tx_dropped(uint8_t bus);

/* Total frames accepted from a bus. Stops changing when the bus goes quiet. */
/*
 * How many replies have arrived on this wire in total. If this stops
 * climbing, the motors on that wire have gone silent.
 */
uint32_t act_rx_count(uint8_t bus);

/* Position frames dropped as bad reads on this joint since act_init()
   (see pos_believable in act_odrive.c). */
uint32_t act_pos_rejects(int joint);

/* Each drive's DC bus voltage (V) and current (A), as last reported by
   Get_Bus_Voltage_Current, and the ticks since (0xFFFF = never). */
void act_get_bus(float vbus[NEXUS_NUM_JOINTS], float ibus[NEXUS_NUM_JOINTS],
                 uint16_t age[NEXUS_NUM_JOINTS]);

#endif /* ACT_ODRIVE_H */
