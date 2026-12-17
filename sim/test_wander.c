/*
 * Tests of the wander behaviour (core/wander.c): its choices on their own, its
 * bump detector against a recorded bump, and a whole cycle in closed loop
 * against the plant model with a wall in front.
 *
 * Run from the repository root, which holds data/.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../core/wander.h"
#include "rig.h"


/* No echo from the range sensor, and nothing seen by the side IR sensors. */
#define NO_RANGE 0.0f
#define NO_IR 0U

/* Both motors driven alike: no side from the drive. */
static const tb_command_t NO_DRIVE = {0.0f, 0.0f};

/* A back-up crawls while its speed target is at or past CRAWL_TARGET back
 * and its wheels, smoothed, turn slower than CRAWL_WHEEL either way, rad/s.
 */
#define CRAWL_TARGET 1.5f
#define CRAWL_WHEEL 1.5f

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            failures++;                                                      \
        }                                                                    \
    } while (0)

/* Steps the behaviour with a fixed state until the phase changes or `limit`
 * seconds pass. Returns the time taken. */
static double run_until_change(tb_wander_t *w, const tb_state_t *state,
                               const tb_setpoint_t *target, float range, double limit,
                               tb_setpoint_t *sp)
{
    const tb_wander_phase_t start = w->phase;
    double t = 0.0;

    while (w->phase == start && t < limit) {
        tb_wander_step(w, state, target, &NO_DRIVE, range, NO_IR, (float)CONTROL_DT, sp);
        t += CONTROL_DT;
    }
    return t;
}

static void test_turn_choices(void)
{
    printf("turn_choices\n");
    int left = 0;
    float lo = 1000.0f, hi = 0.0f;

    for (uint32_t seed = 0; seed < 2000; seed++) {
        tb_wander_t w;
        tb_wander_init(&w, seed * 2654435761UL);
        /* Skip forward to a turn: a propped tilt is a bump, then back up
         * from wheel_pos 0 to the end point. */
        tb_setpoint_t sp, target = {0};
        tb_state_t state = {.tilt = 0.3f};

        tb_wander_step(&w, &state, &target, &NO_DRIVE, NO_RANGE, NO_IR, (float)CONTROL_DT, &sp);
        state = (tb_state_t){.wheel_pos = -w.backup_dist};
        tb_wander_step(&w, &state, &target, &NO_DRIVE, NO_RANGE, NO_IR, (float)CONTROL_DT, &sp);
        run_until_change(&w, &state, &target, NO_RANGE, 2.0, &sp);
        CHECK(w.phase == TB_WANDER_TURN);

        const float angle = fabsf(w.turn_goal) / (float)DEG;
        lo = fminf(lo, angle);
        hi = fmaxf(hi, angle);
        left += w.turn_goal > 0.0f;
        CHECK(sp.wheel_vel == 0.0f);
        CHECK(sp.yaw_rate == (w.turn_goal > 0.0f ? 1.0f : -1.0f));
    }
    CHECK(lo > 94.999f && hi < 175.001f);
    CHECK(lo < 97.0f && hi > 173.0f); /* the whole range is used */
    CHECK(left > 900 && left < 1100); /* about half each way */
}

static void test_phase_sequence(void)
{
    printf("phase_sequence\n");
    tb_wander_t w;
    tb_setpoint_t sp;
    tb_wander_init(&w, 1);

    /* Forward at the set speed. While the ramp is still short of it, slow
     * wheels are not a stall. */
    tb_setpoint_t target = {.wheel_vel = 2.0f};
    tb_state_t state = {.wheel_vel = 0.0f};
    run_until_change(&w, &state, &target, NO_RANGE, 3.0, &sp);
    CHECK(w.phase == TB_WANDER_FORWARD);
    CHECK(fabsf(sp.wheel_vel - 0.232f / 0.0325f) < 1e-4f && sp.yaw_rate == 0.0f);

    /* Ramped up and moving: still forward. */
    target.wheel_vel = w.forward_vel;
    state.wheel_vel = w.forward_vel;
    run_until_change(&w, &state, &target, NO_RANGE, 3.0, &sp);
    CHECK(w.phase == TB_WANDER_FORWARD);

    /* Stalled: a bump after the stall time, not before. */
    state.wheel_vel = 0.0f;
    state.wheel_pos = 12.0f;
    const double stall = run_until_change(&w, &state, &target, NO_RANGE, 3.0, &sp);
    CHECK(w.phase == TB_WANDER_BACKUP && w.bumps == 1);
    CHECK(stall > 0.14 && stall < 0.16);
    CHECK(sp.wheel_vel < 0.0f);

    /* Backs up until backup_dist behind the furthest point forward, slowing
     * as it nears the end. */
    state.wheel_pos = 12.5f;
    state.wheel_vel = -w.backup_vel;
    run_until_change(&w, &state, &target, NO_RANGE, 1.0, &sp);
    CHECK(w.phase == TB_WANDER_BACKUP);
    CHECK(fabsf(sp.wheel_vel + 0.155f / 0.0325f) < 1e-4f);
    state.wheel_pos = 12.0f - w.backup_dist + 0.2f;
    run_until_change(&w, &state, &target, NO_RANGE, 0.1, &sp);
    CHECK(w.phase == TB_WANDER_BACKUP);
    CHECK(sp.wheel_vel < -0.8f && sp.wheel_vel > -1.1f); /* sqrt(2 * 2.3 * 0.2) */
    state.wheel_pos -= 0.2f;
    run_until_change(&w, &state, &target, NO_RANGE, 1.0, &sp);
    CHECK(w.phase == TB_WANDER_BACKUP_SETTLE);
    CHECK(fabsf(sp.wheel_vel) < 0.05f && sp.yaw_rate == 0.0f);
    state.wheel_vel = 0.0f;

    /* While settling it steers back to the end point if it drifts. */
    state.wheel_pos += 0.5f;
    tb_wander_step(&w, &state, &target, &NO_DRIVE, NO_RANGE, NO_IR, (float)CONTROL_DT, &sp);
    CHECK(sp.wheel_vel < -0.24f && sp.wheel_vel > -0.26f); /* 0.5/s * 0.5 rad */
    state.wheel_pos -= 0.5f;

    /* Settles, turns until the gyro says the goal is reached, settles. */
    const double settle = run_until_change(&w, &state, &target, NO_RANGE, 3.0, &sp);
    CHECK(w.phase == TB_WANDER_TURN && fabs(settle - 1.0) < 0.01);
    state.yaw_rate = copysignf(1.0f, w.turn_goal);
    const double turn = run_until_change(&w, &state, &target, NO_RANGE, 5.0, &sp);
    CHECK(w.phase == TB_WANDER_TURN_SETTLE);
    CHECK(fabs(turn - (double)(fabsf(w.turn_goal) - w.turn_done)) < 0.01);
    state.yaw_rate = 0.0f;
    run_until_change(&w, &state, &target, NO_RANGE, 3.0, &sp);
    CHECK(w.phase == TB_WANDER_FORWARD && sp.wheel_vel > 0.0f);
}

static void test_blocked_backup_and_turn_time_out(void)
{
    printf("blocked_backup_and_turn_time_out\n");
    tb_wander_t w;
    tb_setpoint_t sp, target = {0};
    tb_state_t state = {.tilt = 0.3f};
    tb_wander_init(&w, 7);

    tb_wander_step(&w, &state, &target, &NO_DRIVE, NO_RANGE, NO_IR, (float)CONTROL_DT, &sp);
    state.tilt = 0.0f;
    const double backup = run_until_change(&w, &state, &target, NO_RANGE, 10.0, &sp);
    CHECK(w.phase == TB_WANDER_BACKUP_SETTLE && fabs(backup - 6.0) < 0.01);
    CHECK(w.stuck == 0); /* the speed target never ramped to the back-up's */
    run_until_change(&w, &state, &target, NO_RANGE, 10.0, &sp);
    const double turn = run_until_change(&w, &state, &target, NO_RANGE, 10.0, &sp);
    CHECK(w.phase == TB_WANDER_TURN_SETTLE && fabs(turn - 6.0) < 0.01);
}

/* Index of `name` in a CSV header line, or -1. */
static int column(const char *header, const char *name)
{
    char copy[512];
    int index = 0;

    strncpy(copy, header, sizeof copy - 1);
    copy[sizeof copy - 1] = '\0';
    for (char *field = strtok(copy, ",\r\n"); field; field = strtok(NULL, ",\r\n"), index++) {
        if (strcmp(field, name) == 0) {
            return index;
        }
    }
    return -1;
}

/* The numbers in a CSV line, into `v`; missing fields read as 0. */
static void split_row(char *line, double v[32])
{
    int n = 0;

    memset(v, 0, 32 * sizeof v[0]);
    for (char *field = strtok(line, ",\r\n"); field && n < 32; field = strtok(NULL, ",\r\n")) {
        v[n++] = atof(field);
    }
}

/* The bump detector run over a recorded drive into a wall, commanded as
 * 0.15 m/s with the old encoder count (0.23 m/s true) from 6 s: the bump must
 * be seen between `earliest` and `latest`, and on `side`. A log with a
 * distance_mm column feeds the range to it too, and the bump must then be the
 * range sensor's. Reports are every 20 ms (60 ms in the range log). */
static void check_recorded_bump(const char *path, double earliest, double latest, int side)
{
    printf("  %s\n", path);
    FILE *f = fopen(path, "r");
    CHECK(f != NULL);
    if (!f) {
        return;
    }

    char line[512];
    CHECK(fgets(line, sizeof line, f) != NULL);
    const int c_t = column(line, "host_s"), c_tilt = column(line, "tilt_cdeg"),
              c_w = column(line, "wheel_crad_s"), c_s = column(line, "target_crad_s"),
              c_y = column(line, "yaw_crad_s"), c_l = column(line, "left_mrad"),
              c_r = column(line, "right_mrad"), c_d = column(line, "distance_mm"),
              c_ul = column(line, "left_mv"), c_ur = column(line, "right_mv");
    CHECK(c_t >= 0 && c_tilt >= 0 && c_w >= 0 && c_s >= 0 && c_y >= 0 && c_l >= 0 && c_r >= 0
          && c_ul >= 0 && c_ur >= 0);

    tb_wander_t w;
    tb_wander_init(&w, 1);
    double prev = -1.0, bump_at = -1.0;

    while (fgets(line, sizeof line, f)) {
        double v[32];
        split_row(line, v);
        const double t = v[c_t];
        if (t < 6.0 || t > 11.0) {
            continue; /* from the drive command to its end */
        }
        /* Recorded with an encoder count of 890 per turn, not 576: wheel
         * angles and speeds scale up by this to true units. */
        const double scale = 890.0 / TB_ENCODER_EDGES_PER_REV;
        const float tilt = (float)(v[c_tilt] / 100.0 * DEG);
        const tb_state_t state = {
            .tilt = tilt,
            .wheel_vel = (float)(v[c_w] / 100.0 * scale),
            .yaw_rate = (float)(v[c_y] / 100.0),
            .wheel_pos = (float)((v[c_l] + v[c_r]) / 2000.0 * scale) + tilt,
        };
        const tb_setpoint_t target = {.wheel_vel = (float)(v[c_s] / 100.0 * scale)};
        const tb_command_t drive = {(float)(v[c_ul] / 1000.0), (float)(v[c_ur] / 1000.0)};
        const float range = c_d >= 0 ? (float)(v[c_d] / 1000.0) : NO_RANGE;
        tb_setpoint_t sp;

        tb_wander_step(&w, &state, &target, &drive, range, NO_IR,
                       prev < 0.0 ? 0.02f : (float)(t - prev), &sp);
        prev = t;
        if (w.phase != TB_WANDER_FORWARD) {
            bump_at = t;
            break;
        }
    }
    fclose(f);
    printf("    bump detected at %.3f s, side %d, yaw peak %.2f rad/s, drive peak %.2f V\n",
           bump_at, w.side, (double)w.yaw_peak, (double)w.steer_peak);
    CHECK(bump_at > earliest && bump_at < latest);
    CHECK(w.side == side);
    CHECK(w.range_bumps == (c_d >= 0 ? 1 : 0));
}

static void test_detects_recorded_bumps(void)
{
    printf("detects_recorded_bumps\n");
    check_recorded_bump("data/bump-run1-2026-11-23.csv", 9.05, 9.4, 0);   /* head-on */
    check_recorded_bump("data/bump-left-2026-11-23.csv", 7.86, 8.2, 1);   /* left corner */
    check_recorded_bump("data/bump-right-2026-11-23.csv", 8.06, 8.5, -1); /* right corner */
    /* Read 204 mm at 9.18 s and 198 at 9.24; contact at about 9.93 s. */
    check_recorded_bump("data/range-approach-2026-11-23.csv", 9.2, 9.4, 0);
}

/* Steps a back-up until it ends: `restarts` counts the periods that asked for
 * a controller restart. Returns the time taken. */
static double run_backup(tb_wander_t *w, const tb_state_t *state, const tb_setpoint_t *target,
                         double limit, tb_setpoint_t *sp, int *restarts)
{
    double t = 0.0;

    while (w->phase == TB_WANDER_BACKUP && t < limit) {
        *restarts += tb_wander_step(w, state, target, &NO_DRIVE, NO_RANGE, NO_IR,
                                    (float)CONTROL_DT, sp);
        t += CONTROL_DT;
    }
    return t;
}

/* A back-up whose wheels stay behind the ramped speed target ends where it
 * is after stuck_time, asking once for a restart; a brief spell of backing
 * between only delays it. It then settles and turns as usual. */
static void test_stuck_backup(void)
{
    printf("stuck_backup\n");
    tb_wander_t w;
    tb_setpoint_t sp;
    int restarts = 0;
    tb_wander_init(&w, 11);
    const tb_setpoint_t target = {.wheel_vel = -w.backup_vel};
    tb_state_t state = {.tilt = 0.3f, .wheel_pos = 3.0f};

    /* Propped: a bump at wheel_pos 3, so the end point is backup_dist behind. */
    restarts += tb_wander_step(&w, &state, &target, &NO_DRIVE, NO_RANGE, NO_IR, (float)CONTROL_DT,
                               &sp);
    CHECK(w.phase == TB_WANDER_BACKUP && w.front == 3.0f);

    /* Pinned, creeping forward now and then: the creep counts as lagging. */
    state = (tb_state_t){.wheel_pos = 3.0f, .wheel_vel = 1.2f};
    double t = run_backup(&w, &state, &target, 0.3, &sp, &restarts);
    state.wheel_vel = 0.0f;
    t += run_backup(&w, &state, &target, 0.2, &sp, &restarts);
    /* Backing for 0.1 s takes 0.1 s back off the count, without resetting it. */
    state.wheel_vel = -3.0f;
    t += run_backup(&w, &state, &target, 0.1, &sp, &restarts);
    state.wheel_vel = 0.0f;
    t += run_backup(&w, &state, &target, 2.0, &sp, &restarts);
    printf("  stuck after %.3f s\n", t);
    CHECK(fabs(t - 1.2) < 0.011);
    CHECK(w.phase == TB_WANDER_BACKUP_SETTLE && w.stuck == 1 && restarts == 1);
    /* It holds where it is rather than pushing on toward the old end point. */
    CHECK(fabsf(sp.wheel_vel) < 1e-3f);
    CHECK(fabsf(w.front - w.backup_dist - state.wheel_pos) < 1e-4f);

    const double settle = run_until_change(&w, &state, &target, NO_RANGE, 3.0, &sp);
    CHECK(w.phase == TB_WANDER_TURN && fabs(settle - 1.0) < 0.01);

    /* Wheels that follow, even at a third of the target, are not stuck. */
    tb_wander_init(&w, 11);
    state = (tb_state_t){.tilt = 0.3f};
    tb_wander_step(&w, &state, &target, &NO_DRIVE, NO_RANGE, NO_IR, (float)CONTROL_DT, &sp);
    state = (tb_state_t){.wheel_vel = -w.backup_vel / 3.0f};
    restarts = 0;
    run_backup(&w, &state, &target, 10.0, &sp, &restarts);
    CHECK(w.stuck == 0 && restarts == 0 && w.phase == TB_WANDER_BACKUP_SETTLE);
}

/* A back-up that crawls near its end ends there once its wheels, smoothed,
 * fall below backup_slow, rocking or not; further out, or still backing at
 * speed, it does not. */
static void test_slow_backup_end(void)
{
    printf("slow_backup_end\n");
    tb_wander_t w;
    tb_setpoint_t sp;
    int restarts = 0;
    tb_wander_init(&w, 13);
    const tb_setpoint_t target = {.wheel_vel = -1.5f};
    const float end = 3.0f - w.backup_dist;
    tb_state_t state = {.tilt = 0.3f, .wheel_pos = 3.0f, .wheel_vel = -w.backup_vel};

    tb_wander_step(&w, &state, &target, &NO_DRIVE, NO_RANGE, NO_IR, (float)CONTROL_DT, &sp);
    CHECK(w.phase == TB_WANDER_BACKUP);

    /* Stopped just outside backup_near: no end before the time-out. */
    state = (tb_state_t){.wheel_pos = end + w.backup_near + 0.05f};
    double t = run_backup(&w, &state, &target, 2.0, &sp, &restarts);
    CHECK(w.phase == TB_WANDER_BACKUP && t > 1.99);

    /* Backing at 3 rad/s, out there and then inside it: not slow. */
    state.wheel_vel = -3.0f;
    t = run_backup(&w, &state, &target, 1.0, &sp, &restarts);
    state.wheel_pos = end + 1.0f;
    t += run_backup(&w, &state, &target, 0.5, &sp, &restarts);
    CHECK(w.phase == TB_WANDER_BACKUP && t > 1.49);

    /* Then rocking by 1 rad/s about still: it ends once the smoothed speed
     * falls from about 3 to under 1.5 rad/s, about 0.35 s, short of the end
     * and well before the time-out. */
    t = 0.0;
    for (int i = 0; w.phase == TB_WANDER_BACKUP && t < 3.0; i++) {
        state.wheel_vel = (i / 20) % 2 ? 1.0f : -1.0f;
        tb_wander_step(&w, &state, &target, &NO_DRIVE, NO_RANGE, NO_IR, (float)CONTROL_DT, &sp);
        t += CONTROL_DT;
    }
    printf("  slow after %.3f s\n", t);
    CHECK(w.phase == TB_WANDER_BACKUP_SETTLE && t > 0.25 && t < 0.5);
    CHECK(w.stuck == 0 && restarts == 0);
    /* The settle still steers on to the end point, gently. */
    CHECK(sp.wheel_vel < -0.45f && sp.wheel_vel > -0.55f); /* 0.5/s * 1 rad */
}

/* What the back-ups of the recorded wanders came to, replayed. */
typedef struct {
    int backups;
    double peak;  /* s: the longest net lag of those not stuck */
    int slowed;   /* ended short, as slow near the end */
    double saved; /* s: by those, against how long they ran on the robot */
} replay_t;

/* Every back-up in a recorded wander, the robot's own estimate and speed
 * target fed back to the stuck and slow detectors. `scale` takes the log's
 * wheel units to true ones. None is stuck, unless `stuck_from` is given, when
 * the back-up starting then must be found stuck between `earliest` and
 * `latest`. Only a back-up that crawled, running over 3.5 s on the robot, may
 * end as slow; a free one took 1.6 to 3.4 s. Adds to `*out`. Reports 5 a
 * second. */
static void check_recorded_backups(const char *path, double scale, double stuck_from,
                                   double earliest, double latest, replay_t *out)
{
    printf("  %s\n", path);
    FILE *f = fopen(path, "r");
    CHECK(f != NULL);
    if (!f) {
        return;
    }

    char line[512];
    CHECK(fgets(line, sizeof line, f) != NULL);
    const int c_t = column(line, "host_s"), c_tilt = column(line, "tilt_cdeg"),
              c_w = column(line, "wheel_crad_s"), c_s = column(line, "target_crad_s"),
              c_l = column(line, "left_mrad"), c_r = column(line, "right_mrad"),
              c_x = column(line, "wander");
    CHECK(c_t >= 0 && c_tilt >= 0 && c_w >= 0 && c_s >= 0 && c_l >= 0 && c_r >= 0 && c_x >= 0);

    tb_wander_t w;
    double prev = 0.0, start = 0.0, stuck_at = -1.0, lag = 0.0, slow_at = -1.0;
    int count = 0, stuck = 0;
    bool backing = false;
    tb_wander_init(&w, 1);

    while (fgets(line, sizeof line, f)) {
        double v[32];
        split_row(line, v);
        const double t = v[c_t];
        const float tilt = (float)(v[c_tilt] / 100.0 * DEG);
        tb_state_t state = {
            .tilt = tilt,
            .wheel_vel = (float)(v[c_w] / 100.0 * scale),
            .wheel_pos = (float)((v[c_l] + v[c_r]) / 2000.0 * scale) + tilt,
        };
        const tb_setpoint_t target = {.wheel_vel = (float)(v[c_s] / 100.0 * scale)};
        tb_setpoint_t sp;

        if (v[c_x] != 2.0) {
            if (backing && slow_at >= 0.0) {
                /* The robot's back-up ran until the last report, `prev`. */
                printf("    back-up from %.2f s slow at %.2f s, %.1f s before its end\n", start,
                       slow_at, prev - slow_at);
                CHECK(prev - start > 3.5);
                out->slowed++;
                out->saved += prev - slow_at;
            }
            backing = false;
            slow_at = -1.0;
        } else if (!backing) {
            /* A propped tilt starts a back-up from here. */
            backing = true;
            count++;
            start = t;
            tb_wander_init(&w, 1);
            state.tilt = 1.0f;
            tb_wander_step(&w, &state, &target, &NO_DRIVE, NO_RANGE, NO_IR, 0.2f, &sp);
        } else if (w.phase == TB_WANDER_BACKUP) {
            if (tb_wander_step(&w, &state, &target, &NO_DRIVE, NO_RANGE, NO_IR, (float)(t - prev),
                               &sp)) {
                stuck++;
                stuck_at = t;
                printf("    back-up from %.2f s stuck at %.2f s\n", start, t);
                CHECK(fabs(start - stuck_from) < 0.01);
                lag = 0.0; /* not a free one */
            } else if (w.phase != TB_WANDER_BACKUP
                       && state.wheel_pos > w.front - w.backup_dist + w.backup_done
                       && t - start < (double)w.phase_timeout) {
                slow_at = t; /* short of the end, before the time-out */
            }
        }
        if (backing && w.phase == TB_WANDER_BACKUP) {
            lag = fmax(lag, (double)w.stalled);
        } else if (lag > 0.0) {
            out->peak = fmax(out->peak, lag);
            lag = 0.0;
        }
        prev = t;
    }
    fclose(f);
    out->peak = fmax(out->peak, lag);
    printf("    %d back-ups\n", count);
    out->backups += count;
    CHECK(count > 0);
    CHECK(stuck == (stuck_from >= 0.0 ? 1 : 0));
    if (stuck_from >= 0.0) {
        CHECK(stuck_at > earliest && stuck_at < latest);
    }
}

/* The forward run of a recorded wander, the robot's own estimate, speed
 * target and range readings fed back to the bump detector from the `x`
 * command: it must end in a stop by range at `stop_at`, give or take a
 * report, and not in a stall as the wheels undershoot the slowing target.
 * `dips` says whether they fell below the stall fraction on the way.
 * Reports 5 a second, each longer than stall_time, so a single one under the
 * stall fraction would count as a stall if the stall were judged then. */
static void check_recorded_range_stop(const char *path, double stop_at, bool dips)
{
    printf("  %s\n", path);
    FILE *f = fopen(path, "r");
    CHECK(f != NULL);
    if (!f) {
        return;
    }

    char line[512];
    CHECK(fgets(line, sizeof line, f) != NULL);
    const int c_t = column(line, "host_s"), c_tilt = column(line, "tilt_cdeg"),
              c_w = column(line, "wheel_crad_s"), c_s = column(line, "target_crad_s"),
              c_y = column(line, "yaw_crad_s"), c_l = column(line, "left_mrad"),
              c_r = column(line, "right_mrad"), c_x = column(line, "wander"),
              c_d = column(line, "distance_mm");
    CHECK(c_t >= 0 && c_tilt >= 0 && c_w >= 0 && c_s >= 0 && c_y >= 0 && c_l >= 0 && c_r >= 0
          && c_x >= 0 && c_d >= 0);

    tb_wander_t w;
    tb_wander_init(&w, 1);
    double prev = -1.0, stop = -1.0, under = 1.0;

    while (fgets(line, sizeof line, f)) {
        double v[32];
        split_row(line, v);
        const double t = v[c_t];
        if (v[c_x] != 1.0 && prev < 0.0) {
            continue; /* until the wander starts */
        }
        const float tilt = (float)(v[c_tilt] / 100.0 * DEG);
        const tb_state_t state = {
            .tilt = tilt,
            .wheel_vel = (float)(v[c_w] / 100.0),
            .yaw_rate = (float)(v[c_y] / 100.0),
            .wheel_pos = (float)((v[c_l] + v[c_r]) / 2000.0) + tilt,
        };
        const tb_setpoint_t target = {.wheel_vel = (float)(v[c_s] / 100.0)};
        tb_setpoint_t sp;

        if (prev >= 0.0 && target.wheel_vel >= 0.95f * w.cruise) {
            under = fmin(under, (double)(state.wheel_vel / w.cruise));
        }
        tb_wander_step(&w, &state, &target, &NO_DRIVE, (float)(v[c_d] / 1000.0), NO_IR,
                       prev < 0.0 ? 0.2f : (float)(t - prev), &sp);
        prev = t;
        if (w.phase != TB_WANDER_FORWARD) {
            stop = t;
        }
        if (w.phase != TB_WANDER_FORWARD || v[c_x] != 1.0) {
            break; /* at the replay's stop or the robot's, whichever is first */
        }
    }
    fclose(f);
    printf("    stop at %.3f s, the wheels as low as %.0f%% of the speed set\n", stop,
           100.0 * under);
    CHECK(fabs(stop - stop_at) < 0.21);
    CHECK(w.bumps == 1 && w.range_bumps == 1);
    CHECK((under < (double)w.stall_fraction) == dips);
}

/* Slowing for a wall and a chair leg on 2026-11-26, both stopped by range.
 */
static void test_recorded_range_stops(void)
{
    printf("recorded_range_stops\n");
    check_recorded_range_stop("data/wander-range-wall2-2026-11-26.csv", 14.45, false);
    check_recorded_range_stop("data/wander-chair-leg-2026-11-26.csv", 12.65, true);
}

/* The wander's forward runs in a recorded log, each from where the robot set
 * off, its own estimate, speed target, drive and range readings fed back.
 * A forward run the replay has not ended by the report where the robot
 * logged its bump ends there, as a touch (a propped tilt). Each bump in
 * `known` must be replayed, on its side; the rest are printed with their
 * peaks. Reports 20 a second (5 in the range-wall and chair-leg logs). */
typedef struct {
    double at; /* s, the robot's bump */
    int side;
} known_side_t;

static void check_recorded_sides(const char *path, const known_side_t *known, int count)
{
    printf("  %s\n", path);
    FILE *f = fopen(path, "r");
    CHECK(f != NULL);
    if (!f) {
        return;
    }

    char line[512];
    CHECK(fgets(line, sizeof line, f) != NULL);
    const int c_t = column(line, "host_s"), c_tilt = column(line, "tilt_cdeg"),
              c_w = column(line, "wheel_crad_s"), c_s = column(line, "target_crad_s"),
              c_y = column(line, "yaw_crad_s"), c_l = column(line, "left_mrad"),
              c_r = column(line, "right_mrad"), c_x = column(line, "wander"),
              c_d = column(line, "distance_mm"), c_ul = column(line, "left_mv"),
              c_ur = column(line, "right_mv");
    CHECK(c_t >= 0 && c_tilt >= 0 && c_w >= 0 && c_s >= 0 && c_y >= 0 && c_l >= 0 && c_r >= 0
          && c_x >= 0 && c_d >= 0 && c_ul >= 0 && c_ur >= 0);

    tb_wander_t w;
    double prev = 0.0, set_off = 0.0;
    bool forward = false;
    int found = 0;

    while (fgets(line, sizeof line, f)) {
        double v[32];
        split_row(line, v);
        const double t = v[c_t];
        const bool logged_forward = v[c_x] == 1.0;
        if (logged_forward && !forward) {
            set_off = t;
            tb_wander_init(&w, 1);
        }
        /* Up to and including the report that ends the robot's run. */
        if (logged_forward || forward) {
            const float tilt = (float)(v[c_tilt] / 100.0 * DEG);
            tb_state_t state = {
                .tilt = tilt,
                .wheel_vel = (float)(v[c_w] / 100.0),
                .yaw_rate = (float)(v[c_y] / 100.0),
                .wheel_pos = (float)((v[c_l] + v[c_r]) / 2000.0) + tilt,
            };
            const tb_setpoint_t target = {.wheel_vel = (float)(v[c_s] / 100.0)};
            const tb_command_t drive = {(float)(v[c_ul] / 1000.0), (float)(v[c_ur] / 1000.0)};
            const float dt = (float)(t - prev);
            tb_setpoint_t sp;
            bool forced = false;

            if (w.phase == TB_WANDER_FORWARD) {
                tb_wander_step(&w, &state, &target, &drive, (float)(v[c_d] / 1000.0), NO_IR, dt,
                               &sp);
            }
            if (w.phase == TB_WANDER_FORWARD && v[c_x] == 2.0) {
                state.tilt = 1.0f;
                tb_wander_step(&w, &state, &target, &drive, NO_RANGE, NO_IR, 0.0f, &sp);
                forced = true;
            }
            if (w.phase != TB_WANDER_FORWARD && w.bumps == 1) {
                w.bumps++; /* printed once */
                printf("    from %6.2f s: bump at %6.2f s%s, side %2d, yaw peak %+.2f rad/s, "
                       "drive peak %+.2f V\n",
                       set_off, t, w.range_bumps ? " by range" : (forced ? " (forced)" : ""),
                       w.side, (double)w.yaw_peak, (double)w.steer_peak);
                for (int k = 0; k < count; k++) {
                    if (fabs(t - known[k].at) < 0.3) {
                        found++;
                        CHECK(w.side == known[k].side);
                    }
                }
            }
        }
        forward = logged_forward;
        prev = t;
    }
    fclose(f);
    CHECK(found == count);
}

/* Bumps whose side is known, all on 2026-11-26: those that give a
 * yaw snap and those that give none, and head-on bumps and stops that must
 * stay head-on. */
static void test_recorded_sides(void)
{
    printf("recorded_sides\n");
    /* Grazing a wall on the left, a yaw peak of only 0.2 rad/s; a pillow on
     * the left, 0.85 rad/s; the wall on the right, with a snap, as the range
     * sensor saw it. */
    static const known_side_t graze[] = {{16.26, 1}, {27.88, 1}, {39.45, -1}};
    /* Tyre strikes, the first seen 0.35 s after its yaw peak. */
    static const known_side_t strike[] = {{11.70, 1}}, strike3[] = {{10.64, 1}},
                              strike4[] = {{11.90, -1}};
    /* Head-on: the cork sheet, the low obstacle, and two stops by range. */
    static const known_side_t cork[] = {{11.80, 0}}, low[] = {{13.25, 0}},
                              chair[] = {{12.65, 0}}, wall[] = {{14.45, 0}};

    check_recorded_sides("data/wander-wall-graze-2026-11-26.csv", graze, 3);
    check_recorded_sides("data/wander-left-wheel-strike-2026-11-26.csv", strike, 1);
    check_recorded_sides("data/wander-left-wheel-strike3-2026-11-26.csv", strike3, 1);
    check_recorded_sides("data/wander-left-wheel-strike4-2026-11-26.csv", strike4, 1);
    check_recorded_sides("data/wander-cork-45deg-2026-11-26.csv", cork, 1);
    check_recorded_sides("data/wander-low-obstacle-2026-11-26.csv", low, 1);
    check_recorded_sides("data/wander-chair-leg-2026-11-26.csv", chair, 1);
    check_recorded_sides("data/wander-range-wall2-2026-11-26.csv", wall, 1);
}

static void test_recorded_backups(void)
{
    printf("recorded_backups\n");
    /* Before the encoder count was corrected; as in check_recorded_bump. */
    const double old = 890.0 / TB_ENCODER_EDGES_PER_REV;
    static const char *const free_runs[] = {
        "data/wander-run1-2026-11-23.csv",
        "data/wander-run2-2026-11-23.csv",
        "data/wander-run3-2026-11-23.csv",
        "data/wander-run4-2026-11-23.csv",
        "data/wander-chair-leg-2026-11-26.csv",
        "data/wander-cork-45deg-2026-11-26.csv",
        "data/wander-left-wheel-strike-2026-11-26.csv",
        "data/wander-left-wheel-strike3-2026-11-26.csv",
        "data/wander-left-wheel-strike4-2026-11-26.csv",
        "data/wander-low-obstacle-2026-11-26.csv",
        "data/wander-range-wall2-2026-11-26.csv",
        "data/wander-wall-graze-2026-11-26.csv",
        "data/wander-ble-untethered2-2026-11-27.csv",
    };
    replay_t out = {0};

    for (size_t i = 0; i < sizeof free_runs / sizeof free_runs[0]; i++) {
        const double scale = strstr(free_runs[i], "-11-23") ? old : 1.0;
        check_recorded_backups(free_runs[i], scale, -1.0, 0.0, 0.0, &out);
    }
    /* Only the two back-ups that crawled there, of 4.7 and 5.1 s. */
    CHECK(out.slowed == 2);
    const replay_t before = out;
    /* Pinned from 177.3 s, the target ramped by then; broke free at 180.3 s.
     * The rest of its back-ups were free, but 8 crawled to the 6 s time-out.
     */
    check_recorded_backups("data/wander-untethered-ble-2026-11-27.csv", 1.0, 174.73, 177.9, 178.6,
                           &out);
    printf("  %d back-ups; the free ones lagged for at most %.2f s net; %d slow, %.1f s sooner\n",
           out.backups, out.peak, out.slowed, out.saved);
    CHECK(out.backups == 53);
    CHECK(out.peak > 0.5 && out.peak < 0.6); /* against a stuck_time of 1 s */
    CHECK(out.slowed - before.slowed >= 7 && out.saved - before.saved > 8.0);
}

/* A recorded wander's steady cruise lean, the mean tilt while the speed
 * target is at the forward speed and the wheels within 1 rad/s of it, and
 * its back-ups' crawls as run_floor counts them, the wheel speed smoothed
 * over BACKUP_SPEED_TAU's 0.5 s. True units, 5 reports a second or more.
 * Gives the number of back-ups and of those that crawled for over
 * `crawl_limit` s. */
typedef struct {
    double lean;
    int backups, crawled;
    double longest_crawl;
} floor_log_t;

static floor_log_t read_floor_log(const char *path, double crawl_limit)
{
    floor_log_t out = {0};
    FILE *f = fopen(path, "r");
    CHECK(f != NULL);
    if (!f) {
        return out;
    }
    char line[512];
    CHECK(fgets(line, sizeof line, f) != NULL);
    const int c_t = column(line, "host_s"), c_tilt = column(line, "tilt_cdeg"),
              c_w = column(line, "wheel_crad_s"), c_s = column(line, "target_crad_s"),
              c_x = column(line, "wander");
    CHECK(c_t >= 0 && c_tilt >= 0 && c_w >= 0 && c_s >= 0 && c_x >= 0);

    tb_wander_t w;
    tb_wander_init(&w, 1);
    double tilt_sum = 0.0, prev = -1.0, smooth = 0.0, crawl = 0.0, longest = 0.0;
    long cruising = 0;
    bool backing = false;
    while (fgets(line, sizeof line, f)) {
        double v[32];
        split_row(line, v);
        const double dt = prev < 0.0 ? 0.0 : v[c_t] - prev;
        const double wheel = v[c_w] / 100.0, target = v[c_s] / 100.0;
        prev = v[c_t];
        if (v[c_x] == 1.0 && target >= 0.98 * (double)w.forward_vel
            && fabs(wheel - target) < 1.0) {
            tilt_sum += v[c_tilt] / 100.0 * DEG;
            cruising++;
        }
        if (v[c_x] == 2.0) {
            if (!backing) {
                backing = true;
                smooth = wheel;
                crawl = longest = 0.0;
            }
            smooth += (wheel - smooth) * fmin(dt / 0.5, 1.0);
            crawl = target <= -(double)CRAWL_TARGET && fabs(smooth) < (double)CRAWL_WHEEL
                  ? crawl + dt : 0.0;
            longest = fmax(longest, crawl);
        } else if (backing) {
            backing = false;
            out.backups++;
            out.crawled += longest > crawl_limit;
            out.longest_crawl = fmax(out.longest_crawl, longest);
        }
    }
    fclose(f);
    CHECK(cruising > 10);
    out.lean = cruising ? tilt_sum / (double)cruising : 0.0;
    printf("  %s: cruise lean %.2f deg, %d of %d back-ups crawled over %.1f s, longest %.1f s\n",
           path, out.lean / DEG, out.crawled, out.backups, crawl_limit, out.longest_crawl);
    return out;
}

/* The floor of 2026-11-27's untethered run against the rest: leaning
 * further into the cruise, and crawling in nearly every back-up. Elsewhere,
 * the hardwood of 2026-11-28 included, a back-up crawled for 1 s at most:
 * the first of wander-ble-2026-11-28.csv, let go by hand 1.4 s before. */
static void test_recorded_floor_drag(void)
{
    printf("recorded_floor_drag\n");
    static const char *const others[] = {
        "data/wander-chair-leg-2026-11-26.csv",
        "data/wander-cork-45deg-2026-11-26.csv",
        "data/wander-left-wheel-strike-2026-11-26.csv",
        "data/wander-left-wheel-strike3-2026-11-26.csv",
        "data/wander-left-wheel-strike4-2026-11-26.csv",
        "data/wander-low-obstacle-2026-11-26.csv",
        "data/wander-range-wall2-2026-11-26.csv",
        "data/wander-wall-alongside-2026-11-26.csv",
        "data/wander-wall-graze-2026-11-26.csv",
        "data/wander-ble-untethered2-2026-11-27.csv",
        "data/wander-backup-held-2026-11-27.csv",
        "data/wander-box-pin-2026-11-27.csv",
        "data/wander-ble-2026-11-28.csv",
        "data/wander-checksum-ble-2026-11-28.csv",
    }; /* wander-wall-timer2-2026-11-27.csv never cruised for long */
    double most = 0.0;
    for (size_t i = 0; i < sizeof others / sizeof others[0]; i++) {
        const floor_log_t log = read_floor_log(others[i], 1.1);
        CHECK(log.lean < 3.0 * DEG && log.crawled == 0);
        most = fmax(most, log.lean);
    }
    /* Pinned in its last back-up, which crawled for 4.2 s. */
    const floor_log_t sticky = read_floor_log("data/wander-untethered-ble-2026-11-27.csv", 1.1);
    CHECK(sticky.lean > 4.0 * DEG && sticky.lean > most + 1.5 * DEG);
    CHECK(sticky.backups == 12 && sticky.crawled >= 8);
}

/* The forward speed against the range, and a stop by range: not on one
 * short reading, nor on no echo. */
static void test_range_slows_and_stops(void)
{
    printf("range_slows_and_stops\n");
    tb_wander_t w;
    tb_setpoint_t sp;
    tb_wander_init(&w, 5);
    const tb_setpoint_t target = {.wheel_vel = w.forward_vel};
    const tb_state_t state = {.wheel_vel = w.forward_vel};
    const float ranges[] = {NO_RANGE, 3.0f, 0.5f, 0.35f, 0.2f, -1.0f, NAN, INFINITY};
    const float speeds[] = {1.0f, 1.0f, 1.0f, 0.75f, 0.5f, 1.0f, 1.0f, 1.0f};

    for (int k = 0; k < 8; k++) {
        tb_wander_step(&w, &state, &target, &NO_DRIVE, ranges[k], NO_IR, (float)CONTROL_DT, &sp);
        CHECK(w.phase == TB_WANDER_FORWARD);
        CHECK(fabsf(sp.wheel_vel - speeds[k] * w.forward_vel) < 1e-4f);
    }

    /* One reading inside the stop range, 50 ms, then clear: no bump. */
    for (int i = 0; i < 10; i++) {
        tb_wander_step(&w, &state, &target, &NO_DRIVE, 0.1f, NO_IR, (float)CONTROL_DT, &sp);
    }
    tb_wander_step(&w, &state, &target, &NO_DRIVE, NO_RANGE, NO_IR, (float)CONTROL_DT, &sp);
    for (int i = 0; i < 10; i++) {
        tb_wander_step(&w, &state, &target, &NO_DRIVE, 0.15f, NO_IR, (float)CONTROL_DT, &sp);
    }
    CHECK(w.phase == TB_WANDER_FORWARD && w.bumps == 0);

    /* Inside it for a second reading: a bump by range, on the side the yaw
     * rate snapped toward a moment ago, as a corner does that hits while
     * the sensor sees what it hit (data/wander-wall-graze-2026-11-26.csv,
     * 39.45 s). */
    const tb_state_t spun = {.wheel_vel = w.forward_vel, .yaw_rate = 3.0f};
    tb_wander_step(&w, &spun, &target, &NO_DRIVE, 0.15f, NO_IR, (float)CONTROL_DT, &sp);
    const double stop = run_until_change(&w, &state, &target, 0.15f, 1.0, &sp);
    CHECK(w.phase == TB_WANDER_BACKUP);
    /* 75 ms inside, counting the 11 periods above, to within a period. */
    CHECK(0.055 + stop > 0.069 && 0.055 + stop < 0.081);
    CHECK(w.bumps == 1 && w.range_bumps == 1 && w.side == 1);
    CHECK(sp.wheel_vel < 0.0f);
}

/* Slowed by the range, the wheels stalling below 30% of the slowed speed
 * still make a bump: the obstacle may be below the sensor's beam. */
static void test_stall_while_slowed(void)
{
    printf("stall_while_slowed\n");
    tb_wander_t w;
    tb_setpoint_t sp;
    tb_wander_init(&w, 9);
    const float range = 0.25f;
    const float slowed = w.forward_vel * (0.5f + 0.5f * (0.05f / 0.3f));
    const tb_setpoint_t target = {.wheel_vel = slowed};
    tb_state_t state = {.wheel_vel = slowed};

    run_until_change(&w, &state, &target, range, 2.0, &sp);
    CHECK(w.phase == TB_WANDER_FORWARD && fabsf(sp.wheel_vel - slowed) < 1e-4f);
    state.wheel_vel = 0.25f * slowed;
    const double stall = run_until_change(&w, &state, &target, range, 1.0, &sp);
    CHECK(w.phase == TB_WANDER_BACKUP && w.bumps == 1 && w.range_bumps == 0);
    CHECK(stall > 0.14 && stall < 0.16);
}

/* Slowing for the range, wheels that undershoot the falling speed target are
 * not a stall; once the target has held for stall_settle, the same wheels
 * are. */
static void test_no_stall_while_slowing(void)
{
    printf("no_stall_while_slowing\n");
    tb_wander_t w;
    tb_setpoint_t sp;
    tb_wander_init(&w, 13);
    tb_setpoint_t target = {.wheel_vel = w.forward_vel};
    tb_state_t state = {.wheel_vel = w.forward_vel};
    run_until_change(&w, &state, &target, NO_RANGE, 2.0, &sp); /* cruising */

    /* The range falls 1 cm per 50 ms reading, as in the model's approach,
     * from 0.45 m to 0.25 m; the target follows the speed set a period
     * late, as the ramp does. The wheels run at a fifth of it throughout. */
    float range = 0.45f;
    int periods = 0;
    while (range > 0.25f && w.phase == TB_WANDER_FORWARD) {
        if (++periods % 10 == 0) {
            range -= 0.01f;
        }
        state.wheel_vel = 0.2f * target.wheel_vel;
        tb_wander_step(&w, &state, &target, &NO_DRIVE, range, NO_IR, (float)CONTROL_DT, &sp);
        target.wheel_vel = sp.wheel_vel;
    }
    CHECK(w.phase == TB_WANDER_FORWARD && w.bumps == 0);

    /* Held there, it is a stall after stall_settle, counting the 50 ms since
     * the last fall, and stall_time. */
    const double stall = run_until_change(&w, &state, &target, range, 2.0, &sp);
    printf("  a stall %.3f s after the target stopped falling\n", stall);
    CHECK(w.phase == TB_WANDER_BACKUP && w.bumps == 1 && w.range_bumps == 0);
    CHECK(stall > (double)(w.stall_settle + w.stall_time) - 0.06
          && stall < (double)(w.stall_settle + w.stall_time) + 0.01);

    /* A jitter in the reading too small to matter does not hold it off. */
    tb_wander_init(&w, 13);
    target.wheel_vel = w.forward_vel * 0.75f;
    state.wheel_vel = target.wheel_vel;
    run_until_change(&w, &state, &target, 0.35f, 2.0, &sp);
    state.wheel_vel = 0.0f;
    double t = 0.0;
    for (int i = 0; w.phase == TB_WANDER_FORWARD && t < 2.0; i++) {
        const float jitter = i % 2 ? 0.002f : 0.0f;
        tb_wander_step(&w, &state, &target, &NO_DRIVE, 0.35f + jitter, NO_IR, (float)CONTROL_DT,
                       &sp);
        target.wheel_vel = sp.wheel_vel;
        t += CONTROL_DT;
    }
    CHECK(w.phase == TB_WANDER_BACKUP && t > 0.14 && t < 0.16);
}

/* A yaw spike shortly before the bump sets the side, and the turn goes the
 * other way; a spike that has faded, or none, leaves it to chance. */
static void test_turns_away_from_the_side_hit(void)
{
    printf("turns_away_from_the_side_hit\n");
    const float spikes[] = {3.0f, -3.0f, 0.5f};
    const int sides[] = {1, -1, 0};

    for (int k = 0; k < 3; k++) {
        int lefts = 0;
        for (uint32_t seed = 1; seed <= 200; seed++) {
            tb_wander_t w;
            tb_setpoint_t sp;
            tb_wander_init(&w, seed * 2654435761UL);
            const tb_setpoint_t target = {.wheel_vel = w.forward_vel};
            tb_state_t state = {.wheel_vel = w.forward_vel};

            run_until_change(&w, &state, &target, NO_RANGE, 2.0, &sp); /* cruising */
            state.yaw_rate = spikes[k];
            tb_wander_step(&w, &state, &target, &NO_DRIVE, NO_RANGE, NO_IR, (float)CONTROL_DT, &sp);
            state.yaw_rate = 0.0f;
            state.wheel_vel = 0.0f; /* stalled 0.15 s later */
            run_until_change(&w, &state, &target, NO_RANGE, 1.0, &sp);
            CHECK(w.phase == TB_WANDER_BACKUP && w.side == sides[k]);

            state.wheel_pos = w.front - w.backup_dist;
            run_until_change(&w, &state, &target, NO_RANGE, 1.0, &sp);
            run_until_change(&w, &state, &target, NO_RANGE, 2.0, &sp);
            CHECK(w.phase == TB_WANDER_TURN);
            lefts += w.turn_goal > 0.0f;
        }
        if (sides[k] == 1) {
            CHECK(lefts == 0);
        } else if (sides[k] == -1) {
            CHECK(lefts == 200);
        } else {
            CHECK(lefts > 70 && lefts < 130);
        }
    }

    /* A spike long before the stall has faded below the threshold. */
    tb_wander_t w;
    tb_setpoint_t sp;
    tb_wander_init(&w, 3);
    const tb_setpoint_t target = {.wheel_vel = w.forward_vel};
    tb_state_t state = {.wheel_vel = w.forward_vel, .yaw_rate = 3.0f};
    tb_wander_step(&w, &state, &target, &NO_DRIVE, NO_RANGE, NO_IR, (float)CONTROL_DT, &sp);
    state.yaw_rate = 0.0f;
    run_until_change(&w, &state, &target, NO_RANGE, 2.0, &sp);
    state.wheel_vel = 0.0f;
    run_until_change(&w, &state, &target, NO_RANGE, 1.0, &sp);
    CHECK(w.side == 0);
}

/* Cruises with the drive `offset` V more on the left than the right, the
 * yaw loop's share for the motors' mismatch; `rise` V more for 0.2 s just
 * before a stall with no yaw snap; then stalls. Returns the side. */
static int side_from_drive(uint32_t seed, float offset, float rise)
{
    tb_wander_t w;
    tb_setpoint_t sp;
    tb_wander_init(&w, seed);
    const tb_setpoint_t target = {.wheel_vel = w.forward_vel};
    tb_state_t state = {.wheel_vel = w.forward_vel};
    tb_command_t drive = {2.0f + 0.5f * offset, 2.0f - 0.5f * offset};

    for (int i = 0; i < 600; i++) { /* 3 s cruising */
        tb_wander_step(&w, &state, &target, &drive, NO_RANGE, NO_IR, (float)CONTROL_DT, &sp);
    }
    drive.left += 0.5f * rise;
    drive.right -= 0.5f * rise;
    for (int i = 0; i < 40 && w.phase == TB_WANDER_FORWARD; i++) {
        tb_wander_step(&w, &state, &target, &drive, NO_RANGE, NO_IR, (float)CONTROL_DT, &sp);
    }
    drive.left -= 0.5f * rise;
    drive.right += 0.5f * rise;
    state.wheel_vel = 0.0f;
    for (int i = 0; i < 200 && w.phase == TB_WANDER_FORWARD; i++) {
        tb_wander_step(&w, &state, &target, &drive, NO_RANGE, NO_IR, (float)CONTROL_DT, &sp);
    }
    CHECK(w.phase == TB_WANDER_BACKUP && w.bumps == 1);
    return w.side;
}

/* The yaw loop driving one side harder than it did while cruising marks a
 * bump on that side, with no yaw snap; a steady difference, the motors'
 * mismatch, marks none. */
static void test_drive_sides_a_bump(void)
{
    printf("drive_sides_a_bump\n");
    for (uint32_t seed = 1; seed <= 20; seed++) {
        const uint32_t s = seed * 2654435761UL;
        CHECK(side_from_drive(s, 0.0f, 0.4f) == 1);
        CHECK(side_from_drive(s, 0.0f, -0.4f) == -1);
        CHECK(side_from_drive(s, -0.3f, 0.4f) == 1);
        CHECK(side_from_drive(s, 0.6f, -0.4f) == -1);
        /* Under side_drive, or no rise over a large offset: head-on. */
        CHECK(side_from_drive(s, 0.0f, 0.25f) == 0);
        CHECK(side_from_drive(s, 0.0f, -0.25f) == 0);
        CHECK(side_from_drive(s, 0.8f, 0.0f) == 0);
        CHECK(side_from_drive(s, -0.8f, 0.0f) == 0);
    }
}

/* Cruises, then sees `ir` for one period. Returns the turn the robot then
 * makes after backing up, + for left. */
static float turn_after_ir(uint32_t seed, uint8_t ir, tb_wander_t *w)
{
    tb_setpoint_t sp;
    tb_wander_init(w, seed * 2654435761UL);
    const tb_setpoint_t target = {.wheel_vel = w->forward_vel};
    tb_state_t state = {.wheel_vel = w->forward_vel};

    run_until_change(w, &state, &target, NO_RANGE, 2.0, &sp); /* cruising */
    tb_wander_step(w, &state, &target, &NO_DRIVE, NO_RANGE, ir, (float)CONTROL_DT, &sp);
    CHECK(w->phase == TB_WANDER_BACKUP);
    CHECK(sp.wheel_vel < 0.0f);
    const int8_t side = w->side;

    /* Seen again while backing up and settling: no new bump. */
    state.wheel_pos = w->front - w->backup_dist;
    while (w->phase != TB_WANDER_TURN) {
        tb_wander_step(w, &state, &target, &NO_DRIVE, NO_RANGE, TB_IR_LEFT | TB_IR_RIGHT,
                       (float)CONTROL_DT, &sp);
    }
    CHECK(w->bumps == 1 && w->side == side);
    return w->turn_goal;
}

/* A side IR sensor that sees something is a bump on that side, at once, and
 * the turn goes the other way. Both seeing it is head-on. */
static void test_ir_sees_the_side(void)
{
    printf("ir_sees_the_side\n");
    const uint8_t irs[] = {TB_IR_LEFT, TB_IR_RIGHT, TB_IR_LEFT | TB_IR_RIGHT};
    const int sides[] = {1, -1, 0};

    for (int k = 0; k < 3; k++) {
        int lefts = 0;
        for (uint32_t seed = 1; seed <= 200; seed++) {
            tb_wander_t w;
            lefts += turn_after_ir(seed, irs[k], &w) > 0.0f;
            CHECK(w.side == sides[k] && w.ir_bumps == 1 && w.range_bumps == 0);
        }
        if (sides[k] == 1) {
            CHECK(lefts == 0);
        } else if (sides[k] == -1) {
            CHECK(lefts == 200);
        } else {
            CHECK(lefts > 70 && lefts < 130);
        }
    }

    /* Nothing seen: still cruising after 2 s. */
    tb_wander_t w;
    tb_setpoint_t sp;
    tb_wander_init(&w, 8);
    const tb_setpoint_t target = {.wheel_vel = w.forward_vel};
    const tb_state_t state = {.wheel_vel = w.forward_vel};
    run_until_change(&w, &state, &target, NO_RANGE, 2.0, &sp);
    CHECK(w.phase == TB_WANDER_FORWARD && w.bumps == 0);
    CHECK(fabsf(sp.wheel_vel - w.forward_vel) < 1e-4f);
}

/* The IR side fills in where the yaw rate gives none, for a touch or a
 * stop by range that comes in the same period as the IR sensor sees: alone
 * it would have stopped the robot already. A snap still decides the side when
 * there is one. */
static tb_wander_t ir_with_bump(uint8_t ir, float yaw_spike, bool propped, float range)
{
    tb_wander_t w;
    tb_setpoint_t sp;
    tb_wander_init(&w, 21);
    w.range_time = 0.001f; /* the range stops it in one period */
    const tb_setpoint_t target = {.wheel_vel = w.forward_vel};
    tb_state_t state = {.wheel_vel = w.forward_vel};

    run_until_change(&w, &state, &target, NO_RANGE, 2.0, &sp); /* cruising */
    state.yaw_rate = yaw_spike;
    tb_wander_step(&w, &state, &target, &NO_DRIVE, NO_RANGE, NO_IR, (float)CONTROL_DT, &sp);
    state.yaw_rate = 0.0f;
    state.tilt = propped ? 0.3f : 0.0f;
    tb_wander_step(&w, &state, &target, &NO_DRIVE, range, ir, (float)CONTROL_DT, &sp);
    CHECK(w.phase == TB_WANDER_BACKUP && w.bumps == 1);
    return w;
}

static void test_ir_sides_other_bumps(void)
{
    printf("ir_sides_other_bumps\n");
    tb_wander_t w;

    w = ir_with_bump(TB_IR_RIGHT, 0.0f, true, NO_RANGE); /* touch, no snap */
    CHECK(w.side == -1 && w.ir_bumps == 0 && w.range_bumps == 0);
    w = ir_with_bump(TB_IR_LEFT, 0.0f, false, 0.15f); /* stop by range */
    CHECK(w.side == 1 && w.ir_bumps == 0 && w.range_bumps == 1);
    w = ir_with_bump(TB_IR_LEFT | TB_IR_RIGHT, 0.0f, false, 0.15f);
    CHECK(w.side == 0 && w.range_bumps == 1);
    w = ir_with_bump(TB_IR_LEFT, -3.0f, true, NO_RANGE); /* snapped right */
    CHECK(w.side == -1 && w.ir_bumps == 0);
}

/* The range sensor as on the robot: the distance from its face, which is
 * `face` behind the front, read as 1.03 times it plus 14 mm
 * (docs/behaviour.md), once every 50 ms (10 control periods), no echo beyond 4 m. */
typedef struct {
    double face;
    float reading;
    int until;
} sonar_t;

static float sonar_step(sonar_t *s, double gap)
{
    if (--s->until <= 0) {
        s->until = 10;
        const double mm = 1.03 * (gap + s->face) * 1000.0 + 14.0;
        s->reading = mm > 4000.0 ? NO_RANGE : (float)(floor(mm) / 1000.0);
    }
    return s->reading;
}

/* Balancing at the speed slowed to half for 6 s: no false stall. */
static void test_closed_loop_slowed(void)
{
    printf("closed_loop_slowed\n");
    rig_t rig;
    rig_init(&rig, 0.0);
    const double r = rig.plant.p.r_wheel;
    tb_wander_t w;
    tb_setpoint_t sp = {0};
    tb_wander_init(&w, 99);

    for (int i = 0; i < 400; i++) {
        rig_step(&rig, 0.0, 0.0);
    }
    while (rig.t < 8.0) {
        tb_wander_step(&w, &rig.loop.state, &rig.loop.target, &rig.cmd, w.stop_range + 0.001f,
                       NO_IR, (float)CONTROL_DT, &sp);
        rig_step(&rig, (double)sp.wheel_vel * r, (double)sp.yaw_rate);
    }
    printf("  %.3f m in 6 s\n", rig.plant.s.x);
    CHECK(w.phase == TB_WANDER_FORWARD && w.bumps == 0);
    const double slowed = 6.0 * (double)(w.slow_fraction * w.forward_vel) * r; /* 0.116 m/s */
    CHECK(rig.plant.s.x > 0.78 * slowed && rig.plant.s.x < 1.33 * slowed);
    CHECK(rig.loop.armed);
}

/* The range sensor sees the wall coming: it slows, stops short of it, and
 * goes round the cycle without touching it. The stall detector stays on.
 * Run on the default gains and on the reference ones (rig_reference_gains):
 * on those the wheels fall below the stall fraction as it slows, which is
 * what shows the detector does not fire then; the defaults track the slowing
 * more closely, and fall below it on some noise seeds only. */
static void range_stop(bool reference)
{
    printf("  %s gains\n", reference ? "reference" : "default");
    rig_t rig;
    rig_init(&rig, 0.0);
    if (reference) {
        rig_reference_gains(&rig);
    }
    const double r = rig.plant.p.r_wheel;
    const double wall = 1.6; /* where the front meets it, in axle x */
    sonar_t sonar = {.face = 0.04, .reading = NO_RANGE, .until = 0};
    tb_wander_t w;
    tb_setpoint_t sp = {0};
    tb_wander_init(&w, 4321);

    for (int i = 0; i < 400; i++) {
        rig_step(&rig, 0.0, 0.0);
    }
    double closest = wall, bump_x = 0.0, psi_start = 0.0, slowest = 1.0, under = 1.0;
    tb_wander_phase_t seen = w.phase;
    rig.max_tilt = 0.0;
    while (rig.t < 40.0 && !(seen == TB_WANDER_TURN_SETTLE && w.phase == TB_WANDER_FORWARD)) {
        seen = w.phase;
        const float range = sonar_step(&sonar, wall - rig.plant.s.x);
        tb_wander_step(&w, &rig.loop.state, &rig.loop.target, &rig.cmd, range, NO_IR,
                       (float)CONTROL_DT, &sp);
        if (seen == TB_WANDER_FORWARD && w.phase == TB_WANDER_BACKUP) {
            bump_x = rig.plant.s.x;
            printf("  stop at %.2f s, %.3f m short, read %.3f m, %.3f m/s\n", rig.t, wall - bump_x,
                   (double)range, rig.plant.s.x_dot);
        }
        if (w.phase == TB_WANDER_FORWARD && rig.plant.s.x > 1.2) {
            slowest = fmin(slowest, (double)sp.wheel_vel / (double)w.forward_vel);
        }
        if (w.bumps == 0 && rig.loop.target.wheel_vel >= 0.95f * w.cruise) {
            under = fmin(under, (double)(rig.loop.state.wheel_vel / w.cruise));
        }
        if (seen == TB_WANDER_BACKUP_SETTLE && w.phase == TB_WANDER_TURN) {
            psi_start = rig.plant.s.psi;
        }
        rig_step(&rig, (double)sp.wheel_vel * r, (double)sp.yaw_rate);
        closest = fmin(closest, wall - rig.plant.s.x);
    }
    printf("  closest %.3f m, set off %.3f m from the wall\n", closest, wall - rig.plant.s.x);
    printf("  slowing, the wheels fell to %.0f%% of the slowed speed\n", 100.0 * under);
    CHECK(w.bumps == 1 && w.range_bumps == 1 && w.stuck == 0);
    /* Slowing, the wheels fall below the stall fraction for longer than
     * stall_time, but the target is still falling. */
    CHECK(!reference || under < (double)w.stall_fraction);
    CHECK(slowest > 0.45 && slowest < 0.55); /* slowed to about half */
    CHECK(closest > 0.05);                   /* never touched */
    CHECK(wall - rig.plant.s.x > closest + 0.13);
    CHECK(rig.loop.armed);
    CHECK(rig.max_tilt < 15.0 * DEG);
    CHECK((rig.plant.s.psi - psi_start) * (double)w.turn_goal > 0.0);
}

static void test_closed_loop_range_stop(void)
{
    printf("closed_loop_range_stop\n");
    range_stop(false);
    range_stop(true);
}

/* A post off the left front corner, which the ultrasonic misses: the left
 * IR sensor sees it from `seen` short of it (once it has seen IR_SEEN_HITS of
 * 8 bursts, 15 ms apart, as fw/ir.c does), and the robot stops, backs up and
 * turns right. With no distance to slow by first, the ramp limit takes about
 * 0.17 m to stop it from 0.23 m/s, so it would still reach a post seen at
 * 0.15 m; nothing holds it back here. */
static void test_closed_loop_ir_stop(void)
{
    printf("closed_loop_ir_stop\n");
    rig_t rig;
    rig_init(&rig, 0.0);
    const double r = rig.plant.p.r_wheel;
    const double post = 1.6, seen = 0.15; /* in axle x */
    tb_wander_t w;
    tb_setpoint_t sp = {0};
    tb_wander_init(&w, 2468);
    w.stall_time = 1.0e3f; /* only the IR sensor may stop it */

    for (int i = 0; i < 400; i++) {
        rig_step(&rig, 0.0, 0.0);
    }
    double stop_x = 0.0, furthest = 0.0, psi_start = 0.0;
    int hits = 0, ms = 0;
    tb_wander_phase_t was = w.phase;
    rig.max_tilt = 0.0;
    while (rig.t < 40.0 && !(was == TB_WANDER_TURN_SETTLE && w.phase == TB_WANDER_FORWARD)) {
        was = w.phase;
        /* A burst every 15 ms; 5 ms per control period. */
        for (int k = 0; k < 5; k++) {
            if (++ms == 15) {
                ms = 0;
                hits = post - rig.plant.s.x <= seen ? hits + 1 : 0;
            }
        }
        const uint8_t ir = hits >= 5 && fabs(rig.plant.s.psi) < 0.5 ? TB_IR_LEFT : NO_IR;
        tb_wander_step(&w, &rig.loop.state, &rig.loop.target, &rig.cmd, NO_RANGE, ir,
                       (float)CONTROL_DT, &sp);
        if (was == TB_WANDER_FORWARD && w.phase == TB_WANDER_BACKUP) {
            stop_x = rig.plant.s.x;
            printf("  stop at %.2f s, %.3f m short, %.3f m/s\n", rig.t, post - stop_x,
                   rig.plant.s.x_dot);
        }
        if (was == TB_WANDER_BACKUP_SETTLE && w.phase == TB_WANDER_TURN) {
            psi_start = rig.plant.s.psi;
        }
        rig_step(&rig, (double)sp.wheel_vel * r, (double)sp.yaw_rate);
        furthest = fmax(furthest, rig.plant.s.x);
    }
    printf("  went %.3f m on after the stop, closest %.3f m\n", furthest - stop_x, post - furthest);
    CHECK(w.bumps == 1 && w.ir_bumps == 1 && w.side == 1);
    CHECK(post - stop_x < seen && post - stop_x > seen - 0.04); /* 5 bursts, 75 ms */
    CHECK(furthest - stop_x > 0.10 && furthest - stop_x < 0.25);
    CHECK(rig.loop.armed);
    CHECK(rig.max_tilt < 15.0 * DEG);
    CHECK(w.turn_goal < 0.0f && rig.plant.s.psi - psi_start < 0.0); /* turned right */
}

/* Free space, then a wall that stops the axle. One full cycle, with the
 * robot balancing throughout. No echo from the range sensor: the wall is
 * found by touch alone. */
static void test_closed_loop_cycle(void)
{
    printf("closed_loop_cycle\n");
    rig_t rig;
    rig_init(&rig, 0.0);
    const double r = rig.plant.p.r_wheel;
    tb_wander_t w;
    tb_setpoint_t sp = {0};
    tb_wander_init(&w, 12345);
    /* The wall here stops the axle and nothing holds up the body, where the
     * robot hitting a real wall leans on it. Hit at the robot's 0.23 m/s the
     * model rebounds and falls; at this speed it does not. */
    w.forward_vel = 0.15f / (float)r;

    for (int i = 0; i < 400; i++) { /* stand for 2 s */
        rig_step(&rig, 0.0, 0.0);
    }
    CHECK(rig.loop.armed);

    /* Open floor: 8 s without a false bump. */
    const double wall = 2.4;
    double worst_free_tilt = 0.0;
    while (rig.t < 10.0) {
        tb_wander_step(&w, &rig.loop.state, &rig.loop.target, &rig.cmd, NO_RANGE, NO_IR,
                       (float)CONTROL_DT, &sp);
        rig_step(&rig, (double)sp.wheel_vel * r, (double)sp.yaw_rate);
        worst_free_tilt = fmax(worst_free_tilt, fabs(rig.plant.s.theta));
    }
    CHECK(w.phase == TB_WANDER_FORWARD && w.bumps == 0);
    CHECK(rig.plant.s.x > 0.8 && rig.plant.s.x < wall);
    /* The robot leaned up to 8.8 degrees in the 2 s after setting off at
     * 0.23 m/s in its wander runs (data/wander-run*.csv). */
    CHECK(worst_free_tilt < 9.0 * DEG);

    /* Wall: the axle stops there. */
    double bump_x = 0.0, psi_start = 0.0;
    tb_wander_phase_t seen = w.phase;
    rig.max_tilt = 0.0;
    while (rig.t < 40.0 && !(seen == TB_WANDER_TURN_SETTLE && w.phase == TB_WANDER_FORWARD)) {
        seen = w.phase;
        tb_wander_step(&w, &rig.loop.state, &rig.loop.target, &rig.cmd, NO_RANGE, NO_IR,
                       (float)CONTROL_DT, &sp);
        if (seen == TB_WANDER_FORWARD && w.phase == TB_WANDER_BACKUP) {
            bump_x = rig.plant.s.x;
            printf("  bump at %.2f s, x %.3f m, tilt %.1f deg, wheel %.2f rad/s\n", rig.t, bump_x,
                   rig.plant.s.theta / DEG, (double)rig.loop.state.wheel_vel);
        }
        if (seen == TB_WANDER_BACKUP_SETTLE && w.phase == TB_WANDER_TURN) {
            psi_start = rig.plant.s.psi;
        }
        rig_step(&rig, (double)sp.wheel_vel * r, (double)sp.yaw_rate);
        if (rig.plant.s.x > wall) {
            rig.plant.s.x = wall;
            rig.plant.s.x_dot = fmin(rig.plant.s.x_dot, 0.0);
        }
    }
    CHECK(w.bumps == 1 && w.stuck == 0);
    CHECK(bump_x > wall - 0.05); /* detected on the bounce, just off the wall */
    /* Most of the back-up still held when it sets off again, after the
     * settles and the turn. The robot set off 14 to 28 cm back from the
     * furthest point in its wander runs, against a back-up of 23.5 cm. */
    const double back = wall - rig.plant.s.x;
    printf("  %.3f m from the wall when it sets off again\n", back);
    CHECK(back > (double)w.backup_dist * r - 0.06 && back < (double)w.backup_dist * r + 0.05);
    CHECK(rig.loop.armed);
    CHECK(rig.max_tilt < 30.0 * DEG);

    const double turned = rig.plant.s.psi - psi_start;
    printf("  goal %.1f deg, turned %.1f deg\n", (double)w.turn_goal / DEG, turned / DEG);
    CHECK(turned * (double)w.turn_goal > 0.0);
    CHECK(fabs(turned - (double)w.turn_goal) < 15.0 * DEG);
}

/* What happened on the robot: pressed against an obstacle, it cannot
 * roll forward to lean back, so it cannot back up. Here the axle cannot pass
 * a wall 5 cm ahead and, within a few mm of it, the body cannot lean back
 * past `hold`, as if its lower front were caught on something low; on the
 * robot it leaned 0 to -3 degrees while pinned. Runs from standing until it
 * sets off again after the first back-up, or 25 s. Gives the most forward
 * drive and speed integrator once the speed target has ramped to the
 * back-up's, the most integrator either way from the back-up's end until it
 * sets off, and the time from the ramp to the back-up being found stuck (-1
 * for never). With the stiction dither at `v_stick`: pinned, the wheels stay
 * stopped behind the target, so it runs, and the drive it gives includes the
 * dither's square wave. */
typedef struct {
    double drive, integral, after, stuck_after;
    bool armed, set_off;
    double max_tilt;
} pinned_t;

static pinned_t run_pinned(bool detect, double hold, float v_stick)
{
    rig_t rig;
    rig_init(&rig, 0.0);
    rig.ctrl[CTRL_PID].params[TB_PID_V_STICK] = v_stick;
    const double r = rig.plant.p.r_wheel;
    const double wall = 0.05;   /* axle x */
    const double catch = 0.005; /* the body is caught this close to it */
    tb_wander_t w;
    tb_setpoint_t sp = {0};
    pinned_t out = {.armed = true};
    tb_wander_init(&w, 12345);
    if (!detect) {
        w.stuck_time = 1.0e3f;
    }

    for (int i = 0; i < 400; i++) {
        rig_step(&rig, 0.0, 0.0);
    }
    rig.max_tilt = 0.0;
    double ramped_at = -1.0;
    int backups = 0;
    while (rig.t < 25.0) {
        const tb_wander_phase_t seen = w.phase;
        if (tb_wander_step(&w, &rig.loop.state, &rig.loop.target, &rig.cmd, NO_RANGE, NO_IR,
                           (float)CONTROL_DT, &sp)) {
            tb_loop_restart(&rig.loop);
        }
        if (seen == TB_WANDER_FORWARD && w.phase == TB_WANDER_BACKUP) {
            backups++;
        }
        if (seen == TB_WANDER_TURN_SETTLE && w.phase == TB_WANDER_FORWARD) {
            out.set_off = true;
            break;
        }
        rig_step(&rig, (double)sp.wheel_vel * r, (double)sp.yaw_rate);
        if (rig.plant.s.x > wall) {
            rig.plant.s.x = wall;
            rig.plant.s.x_dot = fmin(rig.plant.s.x_dot, 0.0);
        }
        if (rig.plant.s.x > wall - catch && rig.plant.s.theta < hold) {
            rig.plant.s.theta = hold;
            rig.plant.s.theta_dot = fmax(rig.plant.s.theta_dot, 0.0);
        }
        out.armed = out.armed && rig.loop.armed;

        const double integral = (double)rig.pid_ctx[CTRL_PID].vel_integral;
        if (w.phase == TB_WANDER_BACKUP && backups == 1) {
            if (ramped_at < 0.0 && rig.loop.target.wheel_vel <= -0.95f * w.backup_vel) {
                ramped_at = rig.t;
            }
            if (ramped_at >= 0.0) {
                out.drive = fmax(out.drive, 0.5 * (double)(rig.cmd.left + rig.cmd.right));
                out.integral = fmax(out.integral, integral);
            }
        } else if (backups == 1) {
            out.after = fmax(out.after, fabs(integral));
            if (out.stuck_after == 0.0) {
                out.stuck_after = w.stuck ? rig.t - ramped_at : -1.0;
            }
        }
    }
    out.max_tilt = rig.max_tilt;
    printf("  %s, hold %.0f deg, v_stick %.1f: drive up to %.2f V, integrator %.2f V backing "
           "up and %.2f V after; stuck %.2f s after the ramp\n",
           detect ? "detected" : "undetected", hold / DEG, (double)v_stick, out.drive,
           out.integral, out.after, out.stuck_after);
    return out;
}

static void test_closed_loop_pinned_backup(void)
{
    printf("closed_loop_pinned_backup\n");
    const double holds[] = {0.0, -1.0 * DEG};

    for (int k = 0; k < 2; k++) {
        /* Without the stuck detector the back-up runs to its time-out, the
         * integrator winds up to its limit and carries on into the settle
         * and the turn. On the default gains it is 2.0 to 2.5 V by the end
         * of the back-up (over 3 on the reference gains), and at the limit
         * after. */
        const pinned_t before = run_pinned(false, holds[k], 0.0f);
        CHECK(before.integral > 1.5 && before.after > 3.9);
        CHECK(before.stuck_after < 0.0);

        /* With it, the back-up ends about stuck_time after the target ramps,
         * and the restart leaves nothing wound up. Without the dither, whose
         * square wave would otherwise set the peak drive. */
        const pinned_t after = run_pinned(true, holds[k], 0.0f);
        CHECK(after.stuck_after > 0.9 && after.stuck_after < 1.3);
        CHECK(after.drive < 2.0);
        CHECK(after.drive < 0.7 * before.drive); /* 0.57 to 0.65 of it on the defaults */
        CHECK(after.integral < 1.0 && after.after < 1.0);
        CHECK(after.armed && after.set_off);
        CHECK(after.max_tilt < 20.0 * DEG);

        /* With the stiction dither. Held upright by the wall, the back-up is
         * still found stuck on time, with nothing wound up: the dither is
         * added after the integrator. Caught at -1 degree, its shaking at
         * times frees the body (under the default noise seed and 11), and
         * the robot then backs up instead; either way it stays up and
         * carries on. */
        const pinned_t dither = run_pinned(true, holds[k], 1.0f);
        if (k == 0) {
            CHECK(dither.stuck_after > 0.9 && dither.stuck_after < 1.3);
            CHECK(dither.integral < 1.0 && dither.after < 1.0);
        }
        CHECK(dither.armed && dither.set_off);
        CHECK(dither.max_tilt < 20.0 * DEG);
    }
}

/* Back-ups on three floors: a hard one, one where the motors' dry
 * friction is three times the fitted, and one with rolling resistance, a
 * drag at the floor of `roll_resist` of the robot's weight opposing the
 * motion either way. Each back-up follows a stop by range after 4 s
 * forward. Gives the steady cruise lean, by the estimator, the longest
 * back-up and the longest crawl: the speed target at or past
 * CRAWL_TARGET back and the wheels, smoothed as for backup_slow, slower than
 * CRAWL_WHEEL either way, as the robot crept on 2026-11-27. Also the peak
 * true lean after standing, with the stiction dither at `v_stick`. */
typedef struct {
    double cruise_tilt, longest, crawl, max_tilt;
    int backups;
    bool armed;
} floor_run_t;

static floor_run_t run_floor(double friction_scale, double roll_resist, float v_stick)
{
    rig_t rig;
    rig_init(&rig, 0.0);
    rig.loop.limits.v_max = 6.0f;
    rig.plant.p.vbat = 7.0;
    rig.plant.p.friction_v *= friction_scale;
    rig.plant.p.friction_s *= friction_scale;
    rig.plant.p.roll_resist = roll_resist;
    rig.ctrl[CTRL_PID].params[TB_PID_V_STICK] = v_stick;
    const double r = rig.plant.p.r_wheel;
    tb_wander_t w;
    tb_setpoint_t sp = {0};
    tb_wander_init(&w, 777);
    floor_run_t out = {0};
    double tilt_sum = 0.0, crawl = 0.0, started = 0.0;
    long cruising = 0;

    for (int i = 0; i < 400; i++) {
        rig_step(&rig, 0.0, 0.0);
    }
    rig.max_tilt = 0.0;
    while (rig.t < 120.0 && out.backups < 6 && rig.loop.armed) {
        const tb_wander_phase_t before = w.phase;
        const float range = w.phase == TB_WANDER_FORWARD && w.elapsed > 4.0f ? 0.15f : NO_RANGE;
        tb_wander_step(&w, &rig.loop.state, &rig.loop.target, &rig.cmd, range, NO_IR,
                       (float)CONTROL_DT, &sp);
        if (before != TB_WANDER_BACKUP && w.phase == TB_WANDER_BACKUP) {
            started = rig.t;
        } else if (before == TB_WANDER_BACKUP && w.phase != TB_WANDER_BACKUP) {
            out.longest = fmax(out.longest, rig.t - started);
            out.backups++;
        }
        const tb_state_t *st = &rig.loop.state;
        if (w.phase == TB_WANDER_FORWARD && rig.loop.target.wheel_vel >= w.forward_vel
            && fabsf(st->wheel_vel - w.forward_vel) < 1.0f) {
            tilt_sum += (double)st->tilt;
            cruising++;
        }
        if (w.phase == TB_WANDER_BACKUP && rig.loop.target.wheel_vel <= -CRAWL_TARGET
            && fabsf(w.backup_speed) < CRAWL_WHEEL) {
            crawl += CONTROL_DT;
            out.crawl = fmax(out.crawl, crawl);
        } else {
            crawl = 0.0;
        }
        rig_step(&rig, (double)sp.wheel_vel * r, (double)sp.yaw_rate);
    }
    out.cruise_tilt = cruising ? tilt_sum / (double)cruising : 0.0;
    out.armed = rig.loop.armed;
    out.max_tilt = rig.max_tilt;
    printf("  friction x%.0f, rolling resistance %.2f, v_stick %.1f: cruise lean %.2f deg, "
           "peak %.1f deg, %d back-ups, longest %.2f s, longest crawl %.2f s\n",
           friction_scale, roll_resist, (double)v_stick, out.cruise_tilt / DEG,
           out.max_tilt / DEG, out.backups, out.longest, out.crawl);
    return out;
}

/* What crept on 2026-11-27 (data/wander-untethered-ble-2026-11-27.csv) was most
 * likely the floor, not the motors. Cruising there, the robot leaned 4.4 degrees
 * forward against 1.0 to 2.6 in every other wander log, with the drive the
 * same to 0.1 V; backing up, it leaned 2 to 4 degrees back while it crept.
 * Dry friction in the motors needs more drive and no more lean; a drag at
 * the floor needs a lean into the motion and little more drive, and the
 * model with one creeps as the robot did. On a hard floor a back-up takes
 * under 3 s, and three times the friction does not slow it. */
static void test_closed_loop_floor_drag(void)
{
    printf("closed_loop_floor_drag\n");
    const float v_stick = 1.0f;
    const floor_run_t hard = run_floor(1.0, 0.0, v_stick);
    const floor_run_t hard_off = run_floor(1.0, 0.0, 0.0f);
    const floor_run_t sticky = run_floor(3.0, 0.0, v_stick);
    const floor_run_t drag = run_floor(1.0, 0.05, v_stick);
    const floor_run_t drag_off = run_floor(1.0, 0.05, 0.0f);

    CHECK(hard.armed && hard.backups == 6 && hard.longest < 3.5 && hard.crawl < 0.5);
    /* The stiction dither leaves the hard floor's back-ups and lean as they
     * were, to within 10%. */
    CHECK(fabs(hard.longest / hard_off.longest - 1.0) < 0.1);
    CHECK(fabs(hard.max_tilt / hard_off.max_tilt - 1.0) < 0.1);
    CHECK(sticky.armed && sticky.backups == 6 && sticky.longest < 3.5 && sticky.crawl < 0.5);
    CHECK(fabs(sticky.cruise_tilt - hard.cruise_tilt) < 1.0 * DEG);
    /* The robot leaned 3.0 degrees more than its median elsewhere; the model
     * leans 3.5 more. */
    const double lean = drag.cruise_tilt - hard.cruise_tilt;
    CHECK(lean > 2.5 * DEG && lean < 4.5 * DEG);
    /* Not fixed (#48): a back-up there crawls for over a second, and the
     * longest runs to the 6 s time-out. The robot crept for 1 to 2.6 s and
     * 8 of its 12 back-ups ran to the time-out, so the model's drag is if
     * anything too gentle. The stiction dither does not help: this drag
     * lasts while the wheels roll, and only a lean into the motion carries
     * it, which a square wave that averages to nothing does not give. A fix
     * should make every back-up here end in under 3.5 s with no crawl over
     * 1 s, and leave the hard floor as it is. */
    CHECK(drag_off.armed && drag_off.backups == 6 && drag_off.longest > 4.0
          && drag_off.crawl > 0.7);
    CHECK(drag.armed && drag.backups == 6 && drag.longest > 4.0 && drag.crawl > 0.7);
}

/* A wander setting off on carpet: the wheels must break `roll_stick` of the
 * robot's weight to start rolling and roll_resist 0.05 once they do (zero for
 * a hard floor), at a motor limit of `v_max` and the speed ramp `accel`,
 * after 2 s standing, its turns chosen by `seed`. Gives the distance covered
 * in its first 8 s, m; adds the largest true lean in its first 3 s, rad, to
 * *tilt_sum, and counts a fall in *falls. */
static double carpet_wander(double roll_stick, float v_stick, float v_max, float accel,
                            uint32_t seed, double *tilt_sum, int *falls)
{
    rig_t rig;
    rig_init(&rig, 0.0);
    rig.loop.limits.v_max = v_max;
    rig.loop.limits.wheel_accel_max = accel;
    rig.plant.p.vbat = 7.9;
    if (roll_stick > 0.0) {
        rig.plant.p.roll_resist = 0.05;
        rig.plant.p.roll_stick = roll_stick;
    }
    rig.ctrl[CTRL_PID].params[TB_PID_V_STICK] = v_stick;
    tb_wander_t w;
    tb_setpoint_t sp = {0};
    tb_wander_init(&w, seed);
    for (int i = 0; i < 400; i++) {
        rig_step(&rig, 0.0, 0.0);
    }
    const double t0 = rig.t, x0 = rig.plant.s.x;
    double max_tilt = 0.0;
    while (rig.t < t0 + 8.0 && rig.loop.armed) {
        tb_wander_step(&w, &rig.loop.state, &rig.loop.target, &rig.cmd, NO_RANGE, NO_IR,
                       (float)CONTROL_DT, &sp);
        rig_step(&rig, (double)sp.wheel_vel * rig.plant.p.r_wheel, (double)sp.yaw_rate);
        if (rig.t - t0 < 3.0) {
            max_tilt = fmax(max_tilt, fabs(rig.plant.s.theta));
        }
    }
    *tilt_sum += max_tilt;
    *falls += !rig.loop.armed;
    return rig.plant.s.x - x0;
}

/* Wander set-offs at the default ramp on the button run's limit, and at a
 * third of it at 7.5 V, each with four choices of turns: the total distance
 * in their first 8 s, how many went over 1 m, the mean peak lean and the
 * falls. */
typedef struct {
    double travel, lean;
    int falls, moved;
} set_offs_t;

static set_offs_t carpet_set_offs(double roll_stick, float v_stick)
{
    static const uint32_t seeds[] = {777, 1, 2, 3};
    const float accels[] = {3.0f * 1.545f, 1.0f * 1.545f};
    const float limits[] = {6.0f, 7.5f};
    set_offs_t out = {0};
    double tilt_sum = 0.0;
    for (int k = 0; k < 2; k++) {
        for (int j = 0; j < 4; j++) {
            const double x = carpet_wander(roll_stick, v_stick, limits[k], accels[k], seeds[j],
                                           &tilt_sum, &out.falls);
            out.travel += x;
            out.moved += x > 1.0;
        }
    }
    out.lean = tilt_sum / 8.0;
    printf("  roll_stick %.2f, v_stick %.1f: %.2f m in all, %d of 8 over 1 m, mean peak lean "
           "%.1f deg, %d falls\n", roll_stick, (double)v_stick, out.travel, out.moved,
           out.lean / DEG, out.falls);
    return out;
}

/* On carpet a wander's set-off can hold the wheels still for over a second
 * while the lean grows. On the model's carpet, which needs 0.12 of the
 * robot's weight to start the wheels, the stiction dither gets set-offs
 * going; on a hard floor they are the same to within 10%. */
static void test_closed_loop_carpet_set_off(void)
{
    printf("closed_loop_carpet_set_off\n");
    const set_offs_t hard = carpet_set_offs(0.0, 1.0f);
    const set_offs_t hard_off = carpet_set_offs(0.0, 0.0f);
    CHECK(hard.falls == 0 && hard_off.falls == 0);
    CHECK(fabs(hard.travel / hard_off.travel - 1.0) < 0.1);
    CHECK(fabs(hard.lean / hard_off.lean - 1.0) < 0.1);

    const set_offs_t carpet = carpet_set_offs(0.12, 1.0f);
    const set_offs_t carpet_off = carpet_set_offs(0.12, 0.0f);
    CHECK(carpet.falls == 0);
    CHECK(carpet.travel > 2.0 * carpet_off.travel && carpet.moved > carpet_off.moved);
    CHECK(carpet.lean < carpet_off.lean);
}

int main(void)
{
    test_turn_choices();
    test_phase_sequence();
    test_blocked_backup_and_turn_time_out();
    test_stuck_backup();
    test_slow_backup_end();
    test_detects_recorded_bumps();
    test_recorded_range_stops();
    test_recorded_sides();
    test_recorded_backups();
    test_recorded_floor_drag();
    test_turns_away_from_the_side_hit();
    test_drive_sides_a_bump();
    test_ir_sees_the_side();
    test_ir_sides_other_bumps();
    test_range_slows_and_stops();
    test_stall_while_slowed();
    test_no_stall_while_slowing();
    test_closed_loop_cycle();
    test_closed_loop_slowed();
    test_closed_loop_range_stop();
    test_closed_loop_ir_stop();
    test_closed_loop_pinned_backup();
    test_closed_loop_floor_drag();
    test_closed_loop_carpet_set_off();

    printf("%s\n", failures ? "FAILED" : "all wander tests passed");
    return failures ? 1 : 0;
}
