/*
 * Simulation rig: the control core wired to the plant model the way the
 * firmware wires it to the robot, at the real control rate.
 */
#ifndef TB_RIG_H
#define TB_RIG_H

#include <math.h>

#include "../core/control.h"
#include "plant.h"

#define CONTROL_DT 0.005 /* 200 Hz control period, s */
#define PLANT_H 0.001    /* plant integration step, s */
#define DEG (PLANT_PI / 180.0)
/* As in the firmware. */
#define WHEEL_PERSIST 3
#define WHEEL_RATE_LIMIT 4.0f

#define RIG_DELAY_MAX 8
/* Extra control periods between a command and the motors. On the robot the
 * IMU's filter (98 Hz) and the loop's own work come to about 4 ms, within
 * the period the rig already holds each command for, and the fit
 * (tools/fit.py) is best with none. A longer delay was needed only before the
 * plant had the measured wheel inertia and gear play. */
#define RIG_DELAY_DEFAULT 0

enum { CTRL_PID, CTRL_PID_SOFT, CTRL_COUNT };

typedef struct {
    plant_t plant;
    tb_est_complementary_t est_ctx;
    tb_estimator_t est;
    tb_pid_t pid_ctx[CTRL_COUNT];
    tb_controller_t ctrl[CTRL_COUNT];
    const tb_controller_t *table[CTRL_COUNT];
    tb_loop_t loop;
    tb_wheel_t wheel_left, wheel_right;
    tb_command_t cmd;                    /* the controller's latest command */
    tb_command_t queue[RIG_DELAY_MAX];   /* commands not yet at the motors */
    int delay_steps;                     /* extra whole periods of loop delay */
    double t;
    double max_tilt; /* largest true |tilt| seen; callers reset it as needed */
} rig_t;

/* Plant parameters, gains and limits may be changed after this returns. */
static inline void rig_init(rig_t *rig, double tilt0_deg)
{
    static const tb_limits_t limits = {
        .tilt_cutoff = (float)(35.0 * DEG),
        .tilt_rearm = (float)(15.0 * DEG),
        .tilt_switch = (float)(10.0 * DEG),
        .v_max = 12.0f,
        .wheel_accel_max = 3.0f * 1.545f, /* the firmware's; see fw/main.c */
    };

    plant_init(&rig->plant, tilt0_deg * DEG);
    tb_est_complementary_init(&rig->est_ctx, &rig->est);

    tb_pid_init(&rig->pid_ctx[CTRL_PID], &rig->ctrl[CTRL_PID], "pid");
    tb_pid_init(&rig->pid_ctx[CTRL_PID_SOFT], &rig->ctrl[CTRL_PID_SOFT], "pid-soft");
    rig->ctrl[CTRL_PID_SOFT].params[TB_PID_KP_TILT] *= 0.85f;
    rig->ctrl[CTRL_PID_SOFT].params[TB_PID_KD_TILT] *= 0.85f;

    for (int i = 0; i < CTRL_COUNT; i++) {
        rig->table[i] = &rig->ctrl[i];
    }
    tb_loop_init(&rig->loop, &rig->est, rig->table, CTRL_COUNT, &limits);

    tb_wheel_init(&rig->wheel_left, WHEEL_PERSIST, WHEEL_RATE_LIMIT);
    tb_wheel_init(&rig->wheel_right, WHEEL_PERSIST, WHEEL_RATE_LIMIT);
    rig->cmd = (tb_command_t){0};
    for (int i = 0; i < RIG_DELAY_MAX; i++) {
        rig->queue[i] = (tb_command_t){0};
    }
    rig->delay_steps = RIG_DELAY_DEFAULT;
    rig->t = 0.0;
    rig->max_tilt = 0.0;
}

/* The gains the robot ran before the defaults were designed for a phone on
 * top (#21): for tests that check the model against runs made on them, or
 * whose scenario was built around their response. */
static inline void rig_reference_gains(rig_t *rig)
{
    float *k = rig->ctrl[CTRL_PID].params;
    k[TB_PID_KP_TILT] = 27.0f;
    k[TB_PID_KD_TILT] = 1.5f;
    k[TB_PID_KP_VEL] = 0.9f / 1.545f;
    k[TB_PID_KI_VEL] = 0.4f / 1.545f;
}

/* One sensor sample as the firmware would see it: the wheel angles come from
 * unsigned edge counts and the last motor command. */
static inline void rig_sense(rig_t *rig, tb_sensors_t *sensors)
{
    uint16_t left, right;

    plant_sense(&rig->plant, sensors);
    plant_edges(&rig->plant, &left, &right);
    tb_wheel_update(&rig->wheel_left, left, rig->cmd.left);
    tb_wheel_update(&rig->wheel_right, right, rig->cmd.right);
    sensors->enc_left = (float)(rig->wheel_left.edges * plant_edge_angle(&rig->plant));
    sensors->enc_right = (float)(rig->wheel_right.edges * plant_edge_angle(&rig->plant));
}

/* Advance one control period. Setpoints are in m/s and rad/s. */
static inline void rig_step(rig_t *rig, double speed, double yaw_rate)
{
    const tb_setpoint_t sp = {
        .wheel_vel = (float)(speed / rig->plant.p.r_wheel),
        .yaw_rate = (float)yaw_rate,
    };
    tb_sensors_t sensors;

    rig_sense(rig, &sensors);
    tb_loop_step(&rig->loop, &sensors, &sp, (float)CONTROL_DT, &rig->cmd);

    /* The motors get the command from delay_steps periods ago. */
    tb_command_t applied = rig->cmd;
    if (rig->delay_steps > 0) {
        applied = rig->queue[0];
        for (int i = 0; i + 1 < rig->delay_steps; i++) {
            rig->queue[i] = rig->queue[i + 1];
        }
        rig->queue[rig->delay_steps - 1] = rig->cmd;
    }
    plant_step(&rig->plant, &applied, CONTROL_DT, PLANT_H);
    rig->t += CONTROL_DT;
    rig->max_tilt = fmax(rig->max_tilt, fabs(rig->plant.s.theta));
}

#endif
