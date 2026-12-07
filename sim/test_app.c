/*
 * The ElegooKit phone app (core/app.h): its bare bytes told from host
 * lines, what each button maps to, and the lie-down in closed loop against
 * the plant model, which must end resting back on the back stand
 * with no forward fall.
 */
#include <stdio.h>
#include <string.h>

#include "../core/app.h"
#include "../core/status.h"
#include "rig.h"

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            failures++;                                                      \
        }                                                                    \
    } while (0)

#define PERIOD_MS 5U /* one control period */

/* The firmware's receive path (fw/main.c, poll_commands and app_step) over
 * a script of bytes, each `gap_ms` after the last, then 200 ms of quiet:
 * the app commands acted on, in order, into `acted`, and the lines, joined
 * by '|', into `lines`. */
typedef struct {
    char acted[32];
    char lines[64];
} rx_result_t;

static void receive(const char *bytes, uint16_t gap_ms, bool checked, rx_result_t *r)
{
    tb_app_rx_t rx = {0};
    char text[32];
    uint8_t length = 0;
    size_t acted = 0;
    uint16_t since = 0;

    memset(r, 0, sizeof *r);
    for (const char *b = bytes;; since = (uint16_t)(since + PERIOD_MS)) {
        /* Bytes due by now arrive before this period's step, as in the
         * firmware's busy loop. */
        while (*b && since >= gap_ms) {
            since = (uint16_t)(since - gap_ms);
            const char c = *b++;
            if (c == '\n') {
                tb_app_rx_line(&rx);
                text[length] = '\0';
                if (length) {
                    strcat(r->lines, r->lines[0] ? "|" : "");
                    strcat(r->lines, text);
                }
                length = 0;
            } else {
                const char app = tb_app_rx_byte(&rx, c, length == 0, checked);
                if (app) {
                    r->acted[acted++] = app;
                } else if (length < sizeof text - 1U) {
                    text[length++] = c;
                }
            }
        }
        const char app = tb_app_rx_step(&rx, PERIOD_MS);
        if (app) {
            r->acted[acted++] = app;
            length = 0;
        }
        if (!*b && since >= 200U) {
            break;
        }
    }
}

/* A lone app byte with nothing after it for 50 ms is the app's; one with its
 * line ending, or the rest of a line, right after it is a line. */
static void test_bare_byte_or_line(void)
{
    rx_result_t r;

    printf("bare_byte_or_line\n");
    receive("f", 1, false, &r);
    CHECK(strcmp(r.acted, "f") == 0 && r.lines[0] == '\0');
    receive("f\n", 1, false, &r);
    CHECK(r.acted[0] == '\0' && strcmp(r.lines, "f") == 0);
    receive("b 30\n", 1, false, &r);
    CHECK(r.acted[0] == '\0' && strcmp(r.lines, "b 30") == 0);
    receive("x\n", 1, false, &r); /* not an app byte */
    CHECK(r.acted[0] == '\0' && strcmp(r.lines, "x") == 0);
    receive("x", 1, false, &r); /* nor is it the app's without an ending */
    CHECK(r.acted[0] == '\0' && r.lines[0] == '\0');

    /* The line ending just inside the wait, and just past it. */
    receive("s\n", 45, false, &r);
    CHECK(r.acted[0] == '\0' && strcmp(r.lines, "s") == 0);
    receive("s\n", 55, false, &r);
    CHECK(strcmp(r.acted, "s") == 0 && r.lines[0] == '\0');

    /* App bytes a while apart are each the app's. */
    receive("f2s", 100, false, &r);
    CHECK(strcmp(r.acted, "f2s") == 0 && r.lines[0] == '\0');
    /* A held button repeated faster than the wait still drives, each repeat
     * acting on the one before; the last acts once the repeats stop. */
    receive("ffff", 20, false, &r);
    CHECK(strcmp(r.acted, "ffff") == 0 && r.lines[0] == '\0');
    /* Two different app bytes close together are a line. */
    receive("b5\n", 20, false, &r);
    CHECK(r.acted[0] == '\0' && strcmp(r.lines, "b5") == 0);
}

/* With the watchdog on, as a Bluetooth host has it, nothing is the app's: a
 * lone byte waits for its line ending, however late. */
static void test_watchdog_on_is_all_lines(void)
{
    rx_result_t r;

    printf("watchdog_on_is_all_lines\n");
    receive("f", 1, true, &r);
    CHECK(r.acted[0] == '\0');
    receive("s\n", 500, true, &r);
    CHECK(r.acted[0] == '\0' && strcmp(r.lines, "s") == 0);
    receive("ff\n", 20, true, &r);
    CHECK(r.acted[0] == '\0' && strcmp(r.lines, "ff") == 0);
}

static void test_button_map(void)
{
    static const struct {
        char byte;
        tb_app_action_t action;
    } map[] = {
        {'f', TB_APP_DRIVE},   {'b', TB_APP_DRIVE},  {'l', TB_APP_DRIVE},
        {'i', TB_APP_DRIVE},   {'s', TB_APP_RELEASE}, {'1', TB_APP_FOLLOW},
        {'2', TB_APP_WANDER},  {'5', TB_APP_BALANCE}, {'4', TB_APP_LIE},
        {'6', TB_APP_LEDS},    {'7', TB_APP_LEDS},   {'8', TB_APP_LEDS},
        {'9', TB_APP_LEDS},    {'0', TB_APP_IGNORE}, {'3', TB_APP_IGNORE},
        {'x', TB_APP_NONE},    {'h', TB_APP_NONE},   {'d', TB_APP_NONE},
        {'z', TB_APP_NONE},    {'*', TB_APP_NONE},   {'\r', TB_APP_NONE},
    };

    printf("button_map\n");
    for (unsigned i = 0; i < sizeof map / sizeof map[0]; i++) {
        if (tb_app_action(map[i].byte) != map[i].action) {
            printf("  byte '%c'\n", map[i].byte);
            CHECK(false);
        }
    }

    float speed, turn;
    tb_app_drive('f', &speed, &turn);
    CHECK(speed == 0.2f && turn == 0.0f);
    tb_app_drive('b', &speed, &turn);
    CHECK(speed == -0.2f && turn == 0.0f);
    tb_app_drive('l', &speed, &turn);
    CHECK(speed == 0.0f && turn == 1.0f); /* left is positive */
    tb_app_drive('i', &speed, &turn);
    CHECK(speed == 0.0f && turn == -1.0f);
}

/* The `c` levels: 9 off, 7 and 8 a step, held to the range, 6 the default. */
static void test_led_levels(void)
{
    const uint8_t top = TB_STATUS_LEVELS - 1U;

    printf("led_levels\n");
    CHECK(tb_app_led_level('9', 3) == 0);
    CHECK(tb_app_led_level('7', 3) == 2);
    CHECK(tb_app_led_level('7', 0) == 0);
    CHECK(tb_app_led_level('8', 3) == top);
    CHECK(tb_app_led_level('8', top) == top);
    CHECK(tb_app_led_level('8', 0) == 1);
    CHECK(tb_app_led_level('6', 0) == TB_STATUS_LEVEL_DEFAULT);
    CHECK(tb_app_led_level('6', top) == TB_STATUS_LEVEL_DEFAULT);
}

/* ---- Lie-down against the plant ---------------------------------------- */

typedef struct {
    double speed;   /* m/s, driven for 2 s before the lie-down */
    double behind;  /* the back stand's lean behind the balance angle, deg */
    double offset;  /* the centre of mass's offset (sim/plant.h), and the trim, deg */
    double vbat;    /* V */
    float v_max;    /* the firmware's limit, V */
    double roll;    /* the floor's drag (sim/plant.h) */
} lie_case_t;

/* The firmware's limits (fw/main.c) at `v_max`, with the trim at the
 * balance angle, as captured at the start of a run. */
static void lie_limits(rig_t *rig, const lie_case_t *c)
{
    tb_limits_t *lim = &rig->loop.limits;
    lim->tilt_rearm = (float)(8.0 * DEG);
    lim->v_max = c->v_max;
    lim->rest_min = TB_REST_MIN;
    lim->rest_max = TB_REST_MAX;
    lim->rest_rate = TB_REST_RATE;
    lim->rest_time = TB_REST_TIME;
    lim->standup_time = TB_STANDUP_TIME;
    lim->standup_v_min = TB_STANDUP_V_MIN;
    lim->standup_clear = TB_STANDUP_CLEAR;
    lim->standup_clear_vel = TB_STANDUP_CLEAR_VEL;
    lim->trim = (float)(c->offset * DEG);
    lim->trim_max = TB_TRIM_MAX;
    lim->capture_time = TB_CAPTURE_TIME;
}

/* What a fresh run does from the stand. */
typedef enum { WAITS, CAPTURES, STANDS, OTHER } start_t;

/* Lying still on the stand, a fresh run as the app's `5` starts one from
 * idle (fw/main.c, start_balance: the loop restarted, capturing) at a 6 V
 * limit, for 4 s. Returns STANDS if it stood up and balances at the trim,
 * CAPTURES if it armed without standing up with the trim the lean on the
 * stand, WAITS if it stayed disarmed and did not try, and OTHER
 * otherwise. */
static start_t starts_after(rig_t *rig, const lie_case_t *c, double rest)
{
    const tb_limits_t limits = rig->loop.limits;
    bool stood = false, tried = false;

    tb_loop_init(&rig->loop, &rig->est, rig->table, CTRL_COUNT, &limits);
    rig->loop.limits.v_max = 6.0f;
    rig->loop.capture = true;
    for (int k = 0; k < 800; k++) {
        const bool was_standing = rig->loop.standup > 0.0f;
        rig_step(rig, 0.0, 0.0);
        tried |= rig->loop.standup > 0.0f;
        stood |= was_standing && tb_loop_upright(&rig->loop);
        if (!tried && rig->loop.armed) {
            break; /* captured: what it does leaning on the stand is not checked */
        }
    }
    if (stood && rig->loop.armed && fabs(rig->plant.s.theta - c->offset * DEG) < 3.0 * DEG) {
        return STANDS;
    }
    if (!tried && rig->loop.armed && fabs((double)rig->loop.limits.trim - rest) < 1.5 * DEG) {
        return CAPTURES;
    }
    return rig->loop.armed || tried ? OTHER : WAITS;
}

/* Balances, drives at `speed` for 2 s, then lies down as the firmware does:
 * the loop's command through tb_lie_step, held to the voltage limit, until it
 * is done or the loop disarms; then the motors are off while it comes to
 * rest. The back stand is where the robot rests: 35 deg behind its
 * balance angle with the stand clipped on, which shifts the centre of mass
 * 20 deg back, and since it was lengthened 10 behind a balance
 * angle of 17, at 7 deg read. The trim is the balance angle. A fresh run
 * from there, with that trim saved, stands up from a stand inside the
 * stand-up window from it, and waits beyond it; with a trim of 0, none
 * saved, it captures the lean on a stand within 30 deg read, as every
 * stand here is but 35 deg behind, which is beyond the window too: there it
 * waits to be held. */
static void test_lies_down_backward(void)
{
    static const lie_case_t cases[] = {
        {0.0, 35.0, 20.0, 7.8, 6.0f, 0.0},   {0.1, 35.0, 20.0, 7.8, 6.0f, 0.0},
        {-0.1, 35.0, 20.0, 7.8, 6.0f, 0.0},  {0.2, 35.0, 20.0, 7.8, 6.0f, 0.0},
        {-0.2, 35.0, 20.0, 7.8, 6.0f, 0.0},  {0.46, 35.0, 20.0, 7.8, 6.0f, 0.0},
        {-0.46, 35.0, 20.0, 7.8, 6.0f, 0.0}, {0.0, 35.0, 20.0, 6.2, 3.0f, 0.0},
        {0.2, 35.0, 20.0, 6.2, 6.0f, 0.0},   {0.2, 35.0, 20.0, 7.8, 6.0f, 0.05},
        {-0.2, 35.0, 20.0, 7.8, 6.0f, 0.05}, {0.0, 35.0, 0.0, 7.8, 6.0f, 0.0},
        {0.0, 32.0, 20.0, 7.8, 6.0f, 0.0},   {0.0, 40.0, 20.0, 7.8, 6.0f, 0.0},
        {-0.2, 40.0, 20.0, 7.8, 6.0f, 0.0},  {0.2, 40.0, 20.0, 7.8, 6.0f, 0.05},
        {0.0, 24.0, 20.0, 7.8, 6.0f, 0.0},   {-0.2, 24.0, 20.0, 7.8, 6.0f, 0.0},
        {0.0, 18.0, 0.0, 7.8, 6.0f, 0.0},    {0.1, 18.0, 0.0, 7.8, 6.0f, 0.0},
        {-0.1, 18.0, 0.0, 7.8, 6.0f, 0.0},   {0.2, 18.0, 0.0, 7.8, 6.0f, 0.0},
        {-0.2, 18.0, 0.0, 7.8, 6.0f, 0.0},   {0.46, 18.0, 0.0, 7.8, 6.0f, 0.0},
        {-0.46, 18.0, 0.0, 7.8, 6.0f, 0.0},  {0.0, 13.0, 0.0, 7.8, 6.0f, 0.0},
        {0.0, 18.0, 0.0, 6.2, 3.0f, 0.0},    {-0.2, 18.0, 0.0, 6.2, 6.0f, 0.0},
        {0.2, 20.0, 0.0, 7.8, 6.0f, 0.05},   {-0.2, 20.0, 0.0, 7.8, 6.0f, 0.05},
        /* The lengthened back stand. */
        {0.0, 10.0, 17.0, 7.8, 6.0f, 0.0},   {0.2, 10.0, 17.0, 7.8, 6.0f, 0.0},
        {-0.2, 10.0, 17.0, 7.8, 6.0f, 0.0},  {0.0, 10.0, 17.0, 6.2, 6.0f, 0.0},
        {0.2, 10.0, 17.0, 7.8, 6.0f, 0.05},  {0.0, 13.0, 20.0, 7.8, 6.0f, 0.0},
    };

    printf("lies_down_backward\n");
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        const lie_case_t *c = &cases[i];
        const double rest = (c->offset - c->behind) * DEG; /* true tilt on the stand */
        rig_t rig;

        rig_init(&rig, c->offset);
        rig.plant.p.vbat = c->vbat;
        rig.plant.p.roll_resist = c->roll;
        rig.plant.p.com_offset = c->offset * DEG;
        lie_limits(&rig, c);
        for (int k = 0; k < 400; k++) {
            rig_step(&rig, 0.0, 0.0);
        }
        for (int k = 0; k < 400; k++) {
            rig_step(&rig, c->speed, 0.0);
        }
        CHECK(rig.loop.armed);
        rig.plant.p.rest_back = -rest;

        tb_lie_t lie;
        tb_lie_init(&lie);
        const double start = rig.t;
        double from = (double)NAN, most = 0.0, volts = 0.0; /* true tilt from the tip on */
        bool lying = true;
        while (lying && rig.loop.armed && rig.t - start < 10.0) {
            tb_sensors_t sensors;
            tb_command_t balance;
            const tb_setpoint_t sp = {0};

            rig_sense(&rig, &sensors);
            tb_loop_step(&rig.loop, &sensors, &sp, (float)CONTROL_DT, &balance);
            lying = tb_lie_step(&lie, &rig.loop.state, &balance, (float)CONTROL_DT, &rig.cmd);
            if (!lying) {
                rig.cmd = (tb_command_t){0};
            }
            rig.cmd.left = tb_clampf(rig.cmd.left, -c->v_max, c->v_max);
            rig.cmd.right = tb_clampf(rig.cmd.right, -c->v_max, c->v_max);
            if (lie.phase != TB_LIE_SETTLE) {
                if (isnan(from)) {
                    from = most = rig.plant.s.theta;
                }
                most = fmax(most, rig.plant.s.theta);
                volts = fmax(volts, fabs((double)rig.cmd.left));
            }
            plant_step(&rig.plant, &rig.cmd, CONTROL_DT, PLANT_H);
            rig.t += CONTROL_DT;
        }
        /* Done within 6 s, still armed, so no fall past the cutoff. It tips
         * from within 3 deg of the balance angle, never leaning further
         * forward than it started, beyond a rock of 0.25 deg, at no more than
         * the lie-down's voltage. On the default gains (#21) the rock is up
         * to 0.104 deg (seed 99 on the CI runner; 0.0003 deg elsewhere). */
        const double took = rig.t - start;
        const bool armed = rig.loop.armed;
        /* The run has stopped: the motors are off while it comes to rest. */
        for (int k = 0; k < 400; k++) {
            rig.cmd = (tb_command_t){0};
            plant_step(&rig.plant, &rig.cmd, CONTROL_DT, PLANT_H);
            most = fmax(most, rig.plant.s.theta);
        }
        const bool ok = !lying && armed && took < 6.0 && rig.plant.touching
            && fabs(rig.plant.s.theta - rest) < 1e-6 && fabs(rig.plant.s.theta_dot) < 1e-6
            && fabs(from - c->offset * DEG) < 3.0 * DEG && most < from + 0.25 * DEG
            && volts <= (double)TB_LIE_VOLTS + 1e-6;
        /* With a trim saved, from inside the stand-up window it stands up
         * at 6 V, and from 32 deg back or more it does not try
         * (sim/test_trim.c, back_stand_reach), and waits to be held. With
         * none, within 30 deg read it captures there. */
        const bool saved = c->offset != 0.0;
        const start_t want = !saved && fabs(rest) < (double)TB_TRIM_MAX ? CAPTURES
            : c->behind * DEG <= (double)TB_REST_MAX ? STANDS : WAITS;
        const start_t got = starts_after(&rig, c, rest);
        if (!ok || got != want) {
            printf("  %.2f m/s, stand %.0f deg back, offset %.0f deg, %.1f V, limit %.0f V, "
                   "drag %.2f: lying %d armed %d after %.2f s, tilt %.1f deg, tipped from "
                   "%.1f deg, most %.1f deg, %.2f V, start %d (want %d)\n",
                   c->speed, c->behind, c->offset, c->vbat, (double)c->v_max, c->roll, lying,
                   armed, took, rest / DEG, from / DEG, most / DEG, volts, (int)got, (int)want);
        }
        CHECK(ok);
        CHECK(got == want);
    }
}

/* Held still by something, it never settles, so it never tips: it goes on
 * balancing under the loop's command. */
static void test_waits_to_settle(void)
{
    tb_lie_t lie;
    const tb_state_t moving = {.wheel_vel = 3.0f};
    const tb_state_t leaning = {.tilt = 5.0f * 0.017453293f};
    const tb_command_t balance = {1.25f, -0.5f};
    tb_command_t out;

    printf("waits_to_settle\n");
    tb_lie_init(&lie);
    for (int k = 0; k < 2000; k++) {
        CHECK(tb_lie_step(&lie, k % 2 ? &moving : &leaning, &balance, 0.005f, &out));
        CHECK(out.left == balance.left && out.right == balance.right);
    }
    CHECK(lie.phase == TB_LIE_SETTLE);
}

int main(void)
{
    test_bare_byte_or_line();
    test_watchdog_on_is_all_lines();
    test_button_map();
    test_led_levels();
    test_lies_down_backward();
    test_waits_to_settle();

    if (failures) {
        printf("%d check(s) failed\n", failures);
        return 1;
    }
    printf("all app tests passed\n");
    return 0;
}
