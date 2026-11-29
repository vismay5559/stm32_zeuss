/*
 * The firmware estimator as a shared library, fed one 1 kHz tick at a time.
 *
 *   cc -shared -fPIC -std=c11 -O2 -DNEXUS_HOSTTEST=1 \
 *      -Itools/hosttest/stub -IAppli/App -o libest.so tools/replay/est_lib.c \
 *      Appli/App/fusion.c Appli/App/inekf.c Appli/App/lie_group.c \
 *      Appli/App/zeus_kinematics.c Appli/App/robot_config.c -lm
 *
 * Built from Appli/App unchanged, like replay_fusion.c, so what comes out is
 * what the board would compute. Its user is zeus_8dof_deploy's
 * zeus_control_interface/sim_check/estimator_loop.py, which walks the policy
 * in its own training simulator on THESE numbers instead of the simulator's
 * truth - the test that found, on 2026-11-29, that the old IMU glitch filter
 * took the policy from 10 s of walking to under 2.
 *
 * Inputs are handled as replay_fusion.c does: a new accelerometer or gyro
 * sample is one whose value changed; every drive reports every tick, fresh
 * and fault-free; all four spring encoders valid. Joint angles in TURNS,
 * which is what the drives report: robot_config.c's g_leg_joints are sign +1,
 * offset 0, so turns * 2 pi is the URDF angle.
 */
#include <string.h>

#include "act_odrive.h"
#include "fusion.h"
#include "imu_bno085.h"
#include "link_proto.h"

static imu_sample_t    s_imu;
static act_telemetry_t s_act;
static float           s_prev_a[3], s_prev_g[3];

void est_init(void)
{
    memset(&s_imu, 0, sizeof(s_imu));
    memset(&s_act, 0, sizeof(s_act));
    memset(s_prev_a, 0, sizeof(s_prev_a));
    memset(s_prev_g, 0, sizeof(s_prev_g));
    fusion_init();
}

/*
 * One tick. turns[NEXUS_NUM_JOINTS] in the protocol's joint order,
 * spring[4] in rad (left hip, left knee, right hip, right knee), contacts as
 * NEXUS_CONTACT_* bits (1 = left, 2 = right).
 *
 * out[12]: fused_valid, contacts in the filter, pelvis_z, vel_hdg[3],
 *          quat[4] (w x y z), foot_z[2] (right, left).
 */
void est_tick(unsigned t_us, const float *accel, const float *gyro, const float *turns,
              const float *spring, unsigned char contacts, float *out)
{
    if (memcmp(accel, s_prev_a, sizeof(s_prev_a)) != 0)
    {
        s_imu.accel_seq++;
        s_imu.seq++;
        memcpy(s_prev_a, accel, sizeof(s_prev_a));
    }
    if (memcmp(gyro, s_prev_g, sizeof(s_prev_g)) != 0)
    {
        s_imu.gyro_seq++;
        s_imu.seq++;
        memcpy(s_prev_g, gyro, sizeof(s_prev_g));
    }
    memcpy(s_imu.accel, accel, sizeof(s_imu.accel));
    memcpy(s_imu.gyro, gyro, sizeof(s_imu.gyro));

    for (int j = 0; j < NEXUS_NUM_JOINTS; j++)
    {
        s_act.pos[j]        = turns[j];
        s_act.axis_error[j] = 0u;
        s_act.pos_age[j]    = 0u;
        s_act.pos_new[j]    = 1u;
    }
    float sp[NEXUS_NUM_ENCODERS] = { 0 };
    memcpy(sp, spring, 4 * sizeof(float));

    fusion_tick(&s_imu, &s_act, sp, 0x0Fu, contacts, t_us);

    nexus_state_t st;
    memset(&st, 0, sizeof(st));
    fusion_fill_state(&st);
    out[0] = (float)st.fused_valid;
    out[1] = (float)fusion_num_contacts();
    out[2] = st.pelvis_z;
    for (int i = 0; i < 3; i++) { out[3 + i] = st.vel_hdg[i]; }
    for (int i = 0; i < 4; i++) { out[6 + i] = st.quat[i]; }
    out[10] = st.foot_z[0];
    out[11] = st.foot_z[1];
}
