/*
 * Runs one hands-off balance scenario with chosen plant parameters, gains and
 * disturbances, and writes what the firmware would report, as CSV. It exists
 * so that simulated runs can be compared with logs from the robot.
 *
 * Usage: simulate [name=value ...] [kick=TIME:RATE ...] [speed=TIME:MPS ...]
 *        simulate defaults     print each option's default as name=value
 *
 *   seconds, tilt0_deg     run length and starting tilt
 *   report_hz              output rate (default 50, as the robot's logs)
 *   v_max                  motor voltage limit, V
 *   accel_max              slew limit on the speed command, rad/s^2 of wheel
 *   delay_steps            extra whole control periods between a command and
 *                          the motors (0 to 8; default RIG_DELAY_DEFAULT)
 *   kp_tilt, kd_tilt, kp_vel, ki_vel, int_limit, v_stick   PID gains
 *   m_body, l_com, i_body, m_wheels, r_wheel, motor_k, motor_r, motor_tau,
 *   coast_rate, friction_v, friction_s, friction_w, stribeck_w, roll_resist,
 *   roll_w, roll_stick, i_wheel_own, backlash, gear_stiffness, gear_damping, vbat
 *                          plant parameters (sim/plant.h)
 *   phone_h                a phone on top, its centre this many metres above
 *                          the axle (plant_add_phone); 0, the default, for none
 *   kick=TIME:RATE         add RATE rad/s to the tilt rate at TIME seconds,
 *                          like a tap on the body; may be repeated
 *   speed=TIME:MPS         command MPS m/s from TIME seconds on; may be
 *                          repeated, in time order
 *
 * Output columns match data/README.md where they overlap. `tilt_cdeg` and
 * `wheel_crad_s` are the estimator's values, as on the robot; `true_tilt_cdeg`
 * and `speed_mm_s` are the plant's.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rig.h"

#define MAX_EVENTS 8

/* A tap (value in rad/s) or a speed command (value in m/s) at a time. */
typedef struct {
    double time;
    double value;
    int done;
} event_t;

typedef struct {
    const char *name;
    double *value;
} option_t;

static int set_option(const option_t *options, size_t count, const char *arg)
{
    const char *eq = strchr(arg, '=');

    if (!eq) {
        return 0;
    }
    for (size_t i = 0; i < count; i++) {
        if (strlen(options[i].name) == (size_t)(eq - arg)
            && strncmp(options[i].name, arg, (size_t)(eq - arg)) == 0) {
            char *end;

            *options[i].value = strtod(eq + 1, &end);
            return end != eq + 1 && *end == '\0';
        }
    }
    return 0;
}

int main(int argc, char **argv)
{
    static rig_t rig;
    event_t kicks[MAX_EVENTS], speeds[MAX_EVENTS];
    int kick_count = 0, speed_count = 0;

    rig_init(&rig, 0.0);
    plant_params_t *p = &rig.plant.p;

    double seconds = 30.0, tilt0_deg = 2.0, report_hz = 50.0;
    double v_max = (double)rig.loop.limits.v_max;
    double delay_steps = (double)rig.delay_steps;
    double accel_max = (double)rig.loop.limits.wheel_accel_max;
    double phone_h = 0.0;
    double gain[TB_PID_PARAM_COUNT];
    for (int i = 0; i < TB_PID_PARAM_COUNT; i++) {
        gain[i] = (double)rig.ctrl[CTRL_PID].params[i];
    }

    const option_t options[] = {
        {"seconds", &seconds}, {"tilt0_deg", &tilt0_deg}, {"report_hz", &report_hz},
        {"v_max", &v_max}, {"delay_steps", &delay_steps},
        {"accel_max", &accel_max},
        {"kp_tilt", &gain[TB_PID_KP_TILT]}, {"kd_tilt", &gain[TB_PID_KD_TILT]},
        {"kp_vel", &gain[TB_PID_KP_VEL]}, {"ki_vel", &gain[TB_PID_KI_VEL]},
        {"int_limit", &gain[TB_PID_INT_LIMIT]}, {"v_stick", &gain[TB_PID_V_STICK]},
        {"m_body", &p->m_body}, {"l_com", &p->l_com}, {"i_body", &p->i_body},
        {"m_wheels", &p->m_wheels}, {"r_wheel", &p->r_wheel},
        {"motor_k", &p->motor_k}, {"motor_r", &p->motor_r}, {"motor_tau", &p->motor_tau},
        {"coast_rate", &p->coast_rate}, {"friction_v", &p->friction_v},
        {"friction_s", &p->friction_s}, {"friction_w", &p->friction_w},
        {"stribeck_w", &p->stribeck_w}, {"roll_resist", &p->roll_resist},
        {"roll_w", &p->roll_w}, {"roll_stick", &p->roll_stick},
        {"i_wheel_own", &p->i_wheel_own},
        {"backlash", &p->backlash}, {"gear_stiffness", &p->gear_stiffness},
        {"gear_damping", &p->gear_damping}, {"vbat", &p->vbat},
        {"phone_h", &phone_h},
    };

    const size_t option_count = sizeof options / sizeof options[0];
    if (argc == 2 && strcmp(argv[1], "defaults") == 0) {
        for (size_t i = 0; i < option_count; i++) {
            printf("%s=%.9g\n", options[i].name, *options[i].value);
        }
        return 0;
    }

    for (int i = 1; i < argc; i++) {
        double time, value;

        if (sscanf(argv[i], "kick=%lf:%lf", &time, &value) == 2 && kick_count < MAX_EVENTS) {
            kicks[kick_count++] = (event_t){time, value, 0};
        } else if (sscanf(argv[i], "speed=%lf:%lf", &time, &value) == 2
                   && speed_count < MAX_EVENTS) {
            speeds[speed_count++] = (event_t){time, value, 0};
        } else if (!set_option(options, option_count, argv[i])) {
            fprintf(stderr, "simulate: bad argument '%s'\n", argv[i]);
            return 2;
        }
    }
    if (seconds <= 0.0 || report_hz <= 0.0 || report_hz > 1.0 / CONTROL_DT
        || delay_steps < 0.0 || delay_steps > RIG_DELAY_MAX) {
        fprintf(stderr, "simulate: seconds, report_hz or delay_steps out of range\n");
        return 2;
    }
    rig.delay_steps = (int)delay_steps;
    if (phone_h > 0.0) {
        plant_add_phone(p, phone_h); /* after any m_body, l_com or i_body given */
    }

    rig.plant.s.theta = tilt0_deg * DEG;
    rig.loop.limits.v_max = (float)v_max;
    rig.loop.limits.wheel_accel_max = (float)accel_max;
    for (int i = 0; i < TB_PID_PARAM_COUNT; i++) {
        rig.ctrl[CTRL_PID].params[i] = (float)gain[i];
    }

    const double steps_per_report = 1.0 / (report_hz * CONTROL_DT);
    double next_report = steps_per_report;
    long step = 0;

    double speed = 0.0;

    printf("host_s,armed,tilt_cdeg,wheel_crad_s,left_mv,right_mv,true_tilt_cdeg,speed_mm_s\n");
    while (rig.t < seconds - 0.5 * CONTROL_DT) {
        for (int i = 0; i < kick_count; i++) {
            if (!kicks[i].done && rig.t >= kicks[i].time) {
                rig.plant.s.theta_dot += kicks[i].value;
                kicks[i].done = 1;
            }
        }
        for (int i = 0; i < speed_count; i++) {
            if (!speeds[i].done && rig.t >= speeds[i].time) {
                speed = speeds[i].value;
                speeds[i].done = 1;
            }
        }
        rig_step(&rig, speed, 0.0);

        if ((double)++step >= next_report) {
            next_report += steps_per_report;
            printf("%.3f,%d,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f\n", rig.t, rig.loop.armed,
                   (double)rig.loop.state.tilt / DEG * 100.0,
                   (double)rig.loop.state.wheel_vel * 100.0,
                   (double)rig.cmd.left * 1000.0, (double)rig.cmd.right * 1000.0,
                   rig.plant.s.theta / DEG * 100.0, rig.plant.s.x_dot * 1000.0);
        }
    }
    return 0;
}
