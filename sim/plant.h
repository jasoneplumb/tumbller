/*
 * Host-only model of the robot: a planar wheeled inverted pendulum driven by
 * two geared DC motors, plus a single-axis yaw model.
 *
 * Each parameter in plant_init is marked measured, fitted, chosen or
 * guessed. The fitted ones come from tools/fit.py on the logs in data/
 * (docs/simulation.md, "Fitting the unknown parameters"); the motor ones from
 * `tools/fit.py motor` on the voltage sweep. Gear play, when `backlash` is
 * set, is modelled for driving and balancing but not for turning. A stand
 * the body can rest on, when `rest_front` or `rest_back` is set, holds the
 * tilt but has no friction: pinned to it, the body is carried along with the
 * wheels. With `rest_height` set the stand stays where it is, so the lean it
 * holds depends on where the wheels are. With `roll_resist` set, the floor
 * drags on the wheels against the motion either way (rolling resistance, as
 * a soft floor gives); the robot then leans into the motion to roll at all.
 * With `roll_stick` set above it, a wheel at rest must also break a larger
 * drag before it starts to roll, as on carpet. With `com_offset` set, the centre of mass is off the body's axis, as with
 * a stand clipped on: the IMU still reads the body's tilt, and
 * the robot balances with the body leaning that much forward. Not
 * modelled: wheel slip, and the IMU's offset from the axle.
 */
#ifndef TB_PLANT_H
#define TB_PLANT_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#include "../core/control.h"
#include "../core/robot.h"

#define PLANT_G 9.81
/* The sensor noise's seed. The stick-slip and the gear play make runs
 * sensitive to it, so tests are worth running with others: make seeds, or
 * make test PLANT_SEED=7 BUILD=build/seed-7. */
#ifndef PLANT_SEED
#define PLANT_SEED 0x12345678u
#endif
#define PLANT_PI 3.14159265358979323846

typedef struct {
    double m_body;    /* body mass without wheels, kg */
    double l_com;     /* axle to body centre of mass, m */
    double i_body;    /* body pitch inertia about its centre of mass, kg m^2 */
    double m_wheels;  /* both wheels, kg */
    double r_wheel;   /* m */
    double track;     /* distance between wheels, m */
    double i_yaw;     /* kg m^2 */
    double motor_k;   /* torque and back-EMF constant at the wheel, N m/A = V s/rad */
    double motor_r;   /* winding resistance, ohm */
    /* A free wheel's time constant, J R / k^2 with J the wheel's inertia
     * including the rotor's through the gears, s. The sweep measures this
     * and not J, so the inertia follows the resistance (plant_wheel_inertia). */
    double motor_tau;
    double coast_rate; /* viscous drag over inertia, b / J, of a free wheel, 1/s */
    double friction_v; /* dry friction per wheel while turning, as the motor voltage it cancels, V */
    double friction_s; /* the same at rest: the voltage that starts a wheel, V */
    double friction_w; /* wheel speed over which dry friction builds up, rad/s */
    double stribeck_w; /* wheel speed over which friction falls from friction_s to friction_v, rad/s */
    double roll_resist; /* rolling resistance at the floor, as a fraction of the robot's weight */
    double roll_w;      /* wheel speed over which it builds up, rad/s */
    /* The drag a wheel at rest has to break to start rolling, as a fraction
     * of the robot's weight. It falls to roll_resist over stribeck_w, as the
     * motors' friction falls; at or below roll_resist it adds nothing. */
    double roll_stick;
    double i_wheel_own; /* one wheel's inertia without the rotor's, kg m^2 */
    double backlash;    /* play in the gears at the wheel, rad; zero for rigid gears */
    double gear_stiffness; /* both gearboxes once the play is taken up, N m/rad */
    double gear_damping;   /* the same, N m s/rad */
    double enc_counts_per_rev;
    double gyro_noise;  /* rad/s, standard deviation */
    double gyro_bias;   /* rad/s */
    double accel_noise; /* m/s^2, standard deviation */
    double vbat;        /* V */
    /* The body tilt at which the centre of mass is over the axle, rad,
     * positive forward: the centre of mass sits that far behind the axis
     * the IMU's tilt is measured about. */
    double com_offset;
    /* Leans the body rests at, on a stand or a bumper, forward and back, rad
     * (both positive); zero for none. Past horizontal it lies on the ground.
     * A negative one, with `rest_height` zero, holds the body past upright
     * on the other side: the robot's back stand rests it 7 deg forward, 10
     * behind a balance angle of 17. */
    double rest_front;
    double rest_back;
    /* Zero: the stand moves with the robot, holding those leans wherever it
     * is. Otherwise the stand stays put, touching the body this high above
     * the axle, m, and holds those leans with the axle at `rest_x`, m. */
    double rest_height;
    double rest_x;
} plant_params_t;

typedef struct {
    double x, x_dot;         /* axle position, m */
    double theta, theta_dot; /* tilt, rad */
    double psi, psi_dot;     /* yaw, rad */
    double phi, phi_dot;     /* motors ahead of the wheels within the gear play, rad;
                                zero without backlash */
} plant_state_t;

typedef struct {
    plant_params_t p;
    plant_state_t s;
    double x_ddot; /* latest axle acceleration, for the accelerometer */
    long enc_left, enc_right; /* encoder position at the last plant_edges call, edges */
    uint32_t rng;
    bool touching; /* the body was against a stand during the last plant_step */
} plant_t;

static inline void plant_init(plant_t *pl, double tilt0)
{
    pl->p = (plant_params_t){
        .m_body = 0.753,   /* measured total 0.833 kg, less the guessed wheels */
        .l_com = 0.0285,   /* fitted */
        .i_body = 0.0071,  /* fitted */
        .m_wheels = 0.08,  /* guessed */
        .r_wheel = TB_WHEEL_RADIUS, /* measured */
        .track = 0.16,     /* guessed */
        .i_yaw = 0.002,    /* guessed */
        .motor_k = 0.257,  /* measured: `tools/fit.py motor` */
        .motor_r = 7.8,    /* fitted, loosely: 5.3 to 9.2 fit nearly as well */
        .motor_tau = 0.062, /* measured: `tools/fit.py motor` */
        .coast_rate = 0.9,  /* measured: `tools/fit.py motor` */
        .friction_v = 0.125, /* fitted; the sweep's lines give 0.14 to 0.29 in the air */
        .friction_s = 0.5,   /* measured: the sweep's wheels started between 0.25 and 0.75 V */
        .friction_w = 0.05,  /* chosen: small enough that a wheel sticks */
        .stribeck_w = 0.5,   /* guessed */
        .roll_resist = 0.0,  /* none: a hard floor; about 0.05 on the floor of 2026-11-27 */
        .roll_w = 0.05,      /* chosen, as friction_w */
        .roll_stick = 0.0,   /* none; 0.12 needs about 1 V to start, as a carpet did */
        .i_wheel_own = 2.0e-5, /* guessed: a 30 g wheel and tyre */
        .backlash = 0.031, /* fitted: 1.8 degrees */
        .gear_stiffness = 20.0, /* guessed */
        .gear_damping = 0.04,   /* guessed */
        .enc_counts_per_rev = TB_ENCODER_EDGES_PER_REV, /* measured: 5 hand turns */
        .gyro_noise = 0.005, /* guessed */
        .gyro_bias = 0.01,   /* guessed */
        .accel_noise = 0.05, /* guessed */
        .vbat = 7.8,         /* a typical reading with the pack on */
        .com_offset = 0.0,   /* none; about 20 deg with the back stand */
        .rest_front = 0.0,
        .rest_back = 0.0,
        .rest_height = 0.0,
        .rest_x = 0.0,
    };
    pl->s = (plant_state_t){.theta = tilt0};
    pl->x_ddot = 0.0;
    pl->enc_left = pl->enc_right = 0;
    pl->rng = PLANT_SEED;
    pl->touching = false;
}

/* A phone on top of the robot, as on 2026-12-05 (#11): an iPhone 15 Pro,
 * 0.187 kg (docs/perimeter/iphone.md), its centre PHONE_HEIGHT above the
 * axle, fitted to the loaded and unloaded holds by their rocking ratio and
 * period. The firmware's default gains were designed on this plant (#21). */
#define PHONE_MASS 0.187   /* kg */
#define PHONE_HEIGHT 0.24  /* m, axle to the phone's centre */
#define PHONE_LENGTH 0.147 /* m, its long side, standing */

/* Adds the phone to the body, its centre `height` above the axle
 * (PHONE_HEIGHT as fitted): its mass, the centre of mass between the two,
 * and the pitch inertia about that centre by the parallel-axis rule, with
 * the phone's own as a uniform rod. */
static inline void plant_add_phone(plant_params_t *p, double height)
{
    const double m = p->m_body + PHONE_MASS;
    const double l = (p->m_body * p->l_com + PHONE_MASS * height) / m;
    const double body = p->l_com - l, phone = height - l;

    p->i_body += p->m_body * body * body + PHONE_MASS * phone * phone
                 + PHONE_MASS * PHONE_LENGTH * PHONE_LENGTH / 12.0;
    p->m_body = m;
    p->l_com = l;
}

/* One wheel's inertia about its axle, the rotor's through the gears
 * included, kg m^2. */
static inline double plant_wheel_inertia(const plant_params_t *p)
{
    return p->motor_tau * p->motor_k * p->motor_k / p->motor_r;
}

/* One wheel's dry friction at speed `w` relative to the body, as a voltage.
 * tanh stands in for a true stick-slip model: friction rises smoothly over
 * friction_w instead of holding the wheel still. From friction_s at rest it
 * falls to friction_v as the wheel speeds up (the Stribeck effect). */
static inline double plant_friction(const plant_params_t *p, double w)
{
    const double fall = w / p->stribeck_w;
    const double level = p->friction_v + (p->friction_s - p->friction_v) * exp(-fall * fall);
    return level * tanh(w / p->friction_w);
}

/* Gear torque through the backlash, both wheels together, N m: none while
 * the twist `phi` is inside the gap, then a stiff damped spring. */
static inline double plant_gear_torque(const plant_params_t *p, double phi, double phi_dot)
{
    const double half = 0.5 * p->backlash;
    if (fabs(phi) <= half) {
        return 0.0;
    }
    return p->gear_stiffness * (phi - copysign(half, phi)) + p->gear_damping * phi_dot;
}

static inline void plant_deriv(const plant_params_t *p, const plant_state_t *s,
                               double v_left, double v_right,
                               plant_state_t *d, double *x_ddot)
{
    const double gain = p->motor_k / p->motor_r;
    const double i_wheel = plant_wheel_inertia(p);
    const double damping = p->coast_rate * i_wheel; /* per wheel, N m s/rad */
    /* The rotor's share of the inertia turns with the motor, relative to the
     * body; the wheel's own turns with the ground. */
    const double i_own = fmin(p->i_wheel_own, i_wheel);
    const double i_rotor = 2.0 * (i_wheel - i_own); /* both motors */
    /* Play needs a rotor on the far side of it. */
    const bool geared = p->backlash > 0.0 && i_rotor > 0.0;
    /* The centre of mass's lean, which differs from the body's by a
     * constant, so their rates are the same. */
    const double sin_t = sin(s->theta - p->com_offset);
    const double cos_t = cos(s->theta - p->com_offset);

    /* Mean wheel speed relative to the body, and the motors' speed: the same
     * unless the gears have play. Motor speed sets back-EMF and drag. */
    const double w_rel = s->x_dot / p->r_wheel - s->theta_dot;
    const double w_motor = w_rel + (geared ? s->phi_dot : 0.0);
    /* Each motor's speed and its dry friction torque. */
    const double w_half = 0.5 * s->psi_dot * p->track / p->r_wheel;
    const double drag_left = gain * plant_friction(p, w_motor - w_half);
    const double drag_right = gain * plant_friction(p, w_motor + w_half);

    const double tau_motor = gain * (v_left + v_right - 2.0 * p->motor_k * w_motor)
                           - 2.0 * damping * w_motor - drag_left - drag_right;
    /* The torque reaching the wheels. */
    const double tau = geared ? plant_gear_torque(p, s->phi, s->phi_dot) : tau_motor;

    /*
     * a x'' + b th'' = tau/r + M l sin(th) th'^2
     * b x'' + c th'' = -tau  + M g l sin(th)
     *
     * With rigid gears the rotors are part of the wheels, turning at x'/r - th'
     * (the -i_rotor terms); with play they are a coordinate of their own.
     */
    const double r = p->r_wheel;
    const double ml = p->m_body * p->l_com;
    const double i_coupled = geared ? 0.0 : i_rotor;
    const double a = p->m_body + p->m_wheels + (2.0 * i_own + i_coupled) / (r * r);
    const double b = ml * cos_t - i_coupled / r;
    const double c = p->i_body + ml * p->l_com + i_coupled;
    /* Rolling resistance, on the wheels' turning over the ground: roll_stick
     * at rest, falling to roll_resist as they roll. */
    const double roll_fall = s->x_dot / (r * p->stribeck_w);
    const double roll_level = p->roll_resist
        + fmax(p->roll_stick - p->roll_resist, 0.0) * exp(-roll_fall * roll_fall);
    const double roll = roll_level * (p->m_body + p->m_wheels) * PLANT_G
                      * tanh(s->x_dot / (r * p->roll_w));
    const double rhs1 = tau / r - roll + ml * sin_t * s->theta_dot * s->theta_dot;
    const double rhs2 = -tau + ml * PLANT_G * sin_t;
    const double det = a * c - b * b;

    /* Right minus left wheel speed and torque drive yaw. Play is not
     * modelled here. */
    const double w_diff = s->psi_dot * p->track / p->r_wheel;
    const double tau_diff = gain * (v_right - v_left - p->motor_k * w_diff)
                          - damping * w_diff - (drag_right - drag_left);

    d->x = s->x_dot;
    d->x_dot = (c * rhs1 - b * rhs2) / det;
    d->theta = s->theta_dot;
    d->theta_dot = (a * rhs2 - b * rhs1) / det;
    d->psi = s->psi_dot;
    d->psi_dot = tau_diff * p->track / (2.0 * p->r_wheel * p->i_yaw);
    d->phi = s->phi_dot;
    d->phi_dot = 0.0;
    if (geared) {
        /* Rotor: i_rotor (w_rel + phi)'' = tau_motor - tau. */
        const double w_rel_dot = d->x_dot / r - d->theta_dot;
        d->phi_dot = (tau_motor - tau) / i_rotor - w_rel_dot;
    }
    *x_ddot = d->x_dot;
}

static inline plant_state_t plant_axpy(const plant_state_t *s, const plant_state_t *d, double h)
{
    return (plant_state_t){
        s->x + h * d->x,         s->x_dot + h * d->x_dot,
        s->theta + h * d->theta, s->theta_dot + h * d->theta_dot,
        s->psi + h * d->psi,     s->psi_dot + h * d->psi_dot,
        s->phi + h * d->phi,     s->phi_dot + h * d->phi_dot,
    };
}

/* The lean a stand holds the body at, with the axle at `x`, rad (positive
 * for both sides). A stand it cannot reach from there, too far off or with
 * the axle already past it, holds it at horizontal: no contact. */
static inline double plant_rest_lean(const plant_params_t *p, double rest, double side, double x)
{
    if (!(p->rest_height > 0.0)) {
        return rest;
    }
    /* sin of the lean at which the body's contact point is at the stand. */
    const double sin_lean = sin(rest) - side * (x - p->rest_x) / p->rest_height;
    /* At or below zero the axle is at the stand or past it. */
    return sin_lean <= 0.0 || sin_lean >= 1.0 ? PLANT_PI / 2.0 : asin(sin_lean);
}

/* Holds the body at a stand it has reached, stopping its fall onto it.
 * Returns whether it is against one. */
static inline bool plant_rest(const plant_params_t *p, plant_state_t *s)
{
    if (p->rest_front != 0.0) {
        const double lean = plant_rest_lean(p, p->rest_front, 1.0, s->x);
        if (s->theta > lean) {
            s->theta = lean;
            s->theta_dot = fmin(s->theta_dot, 0.0);
            return true;
        }
    }
    if (p->rest_back != 0.0) {
        const double lean = plant_rest_lean(p, p->rest_back, -1.0, s->x);
        if (s->theta < -lean) {
            s->theta = -lean;
            s->theta_dot = fmax(s->theta_dot, 0.0);
            return true;
        }
    }
    return false;
}

/* Advance by `dt` with the command held constant, in RK4 substeps of `h`. */
static inline void plant_step(plant_t *pl, const tb_command_t *cmd, double dt, double h)
{
    const double limit = pl->p.vbat;
    const double vl = fmax(-limit, fmin(limit, (double)cmd->left));
    const double vr = fmax(-limit, fmin(limit, (double)cmd->right));

    pl->touching = false;
    for (double t = 0.0; t < dt - 0.5 * h; t += h) {
        /* Once past horizontal the robot is lying on the ground. */
        if (fabs(pl->s.theta) >= PLANT_PI / 2.0) {
            pl->s.theta = copysign(PLANT_PI / 2.0, pl->s.theta);
            pl->s.x_dot = pl->s.theta_dot = pl->s.psi_dot = pl->s.phi_dot = 0.0;
            pl->x_ddot = 0.0;
            return;
        }

        plant_state_t k1, k2, k3, k4, tmp;
        double unused;
        plant_deriv(&pl->p, &pl->s, vl, vr, &k1, &pl->x_ddot);
        tmp = plant_axpy(&pl->s, &k1, 0.5 * h);
        plant_deriv(&pl->p, &tmp, vl, vr, &k2, &unused);
        tmp = plant_axpy(&pl->s, &k2, 0.5 * h);
        plant_deriv(&pl->p, &tmp, vl, vr, &k3, &unused);
        tmp = plant_axpy(&pl->s, &k3, h);
        plant_deriv(&pl->p, &tmp, vl, vr, &k4, &unused);

        pl->s = plant_axpy(&pl->s, &k1, h / 6.0);
        pl->s = plant_axpy(&pl->s, &k2, h / 3.0);
        pl->s = plant_axpy(&pl->s, &k3, h / 3.0);
        pl->s = plant_axpy(&pl->s, &k4, h / 6.0);
        pl->touching |= plant_rest(&pl->p, &pl->s);
    }
}

/* Zero-mean uniform noise with the given standard deviation (xorshift32). */
static inline double plant_noise(plant_t *pl, double sigma)
{
    pl->rng ^= pl->rng << 13;
    pl->rng ^= pl->rng >> 17;
    pl->rng ^= pl->rng << 5;
    const double unit = (double)pl->rng / 4294967295.0 * 2.0 - 1.0;
    return unit * sigma * 1.7320508;
}

static inline void plant_sense(plant_t *pl, tb_sensors_t *out)
{
    const plant_params_t *p = &pl->p;
    const plant_state_t *s = &pl->s;
    const double sin_t = sin(s->theta);
    const double cos_t = cos(s->theta);

    out->accel_x = (float)(pl->x_ddot * cos_t - PLANT_G * sin_t + plant_noise(pl, p->accel_noise));
    out->accel_z = (float)(pl->x_ddot * sin_t + PLANT_G * cos_t + plant_noise(pl, p->accel_noise));
    out->gyro_pitch = (float)(s->theta_dot + p->gyro_bias + plant_noise(pl, p->gyro_noise));
    out->gyro_yaw = (float)(s->psi_dot + plant_noise(pl, p->gyro_noise));

    out->vbat = (float)p->vbat;
}

/* Radians of wheel rotation per encoder edge. */
static inline double plant_edge_angle(const plant_t *pl)
{
    return 2.0 * PLANT_PI / pl->p.enc_counts_per_rev;
}

/* Edges seen on each wheel since the last call. Like the real single-channel
 * encoders, this says how far each wheel turned but not which way. The
 * encoders are on the motor shafts, so they count the gear play too. */
static inline void plant_edges(plant_t *pl, uint16_t *left, uint16_t *right)
{
    const plant_state_t *s = &pl->s;
    const double wheel = s->x / pl->p.r_wheel - s->theta + s->phi;
    const double split = s->psi * pl->p.track / (2.0 * pl->p.r_wheel);
    const long now_left = lround((wheel - split) / plant_edge_angle(pl));
    const long now_right = lround((wheel + split) / plant_edge_angle(pl));

    *left = (uint16_t)labs(now_left - pl->enc_left);
    *right = (uint16_t)labs(now_right - pl->enc_right);
    pl->enc_left = now_left;
    pl->enc_right = now_right;
}

#endif
