/*
 * Tests of the status LEDs' colours, battery warning and frame pacing
 * (core/status.c).
 */
#include <stdio.h>
#include <string.h>

#include "../core/status.h"

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            failures++;                                                      \
        }                                                                    \
    } while (0)

#define FULL (TB_STATUS_LEVELS - 1U)
#define DT 0.005f

enum { REAR_RIGHT, REAR_LEFT, FRONT_LEFT, FRONT_RIGHT };

/* Pixel `i` of a frame, back in R, G, B order. */
static int is(const uint8_t *frame, unsigned i, int r, int g, int b)
{
    return frame[3 * i] == g && frame[3 * i + 1] == r && frame[3 * i + 2] == b;
}

static int front(const uint8_t *frame, int r, int g, int b)
{
    return is(frame, FRONT_LEFT, r, g, b) && is(frame, FRONT_RIGHT, r, g, b);
}

static int rear(const uint8_t *frame, int r, int g, int b)
{
    return is(frame, REAR_LEFT, r, g, b) && is(frame, REAR_RIGHT, r, g, b);
}

static int all(const uint8_t *frame, int r, int g, int b)
{
    for (unsigned i = 0; i < TB_STATUS_PIXELS; i++) {
        if (!is(frame, i, r, g, b)) {
            return 0;
        }
    }
    return 1;
}

/* The colours at the top level: 100 of 255, so 255 reads 100 and 64 25. */
static void test_state_colours(void)
{
    printf("state_colours\n");
    uint8_t f[TB_STATUS_BYTES];
    tb_status_in_t in = {0};

    tb_status_frame(&in, FULL, f);
    CHECK(front(f, 0, 100, 0) && rear(f, 100, 100, 100)); /* idle, balance selected */

    in = (tb_status_in_t){.mode = 1};
    tb_status_frame(&in, FULL, f);
    CHECK(all(f, 100, 0, 100)); /* motor test: magenta */

    in = (tb_status_in_t){.mode = 2};
    tb_status_frame(&in, FULL, f);
    CHECK(all(f, 0, 100, 100)); /* balancing, not yet upright: cyan */

    in.armed = true;
    tb_status_frame(&in, FULL, f);
    CHECK(all(f, 0, 100, 0)); /* balancing: green */

    in.run = TB_MODE_FOLLOW;
    tb_status_frame(&in, FULL, f);
    CHECK(all(f, 47, 0, 100)); /* following: violet */

    in.backing_up = true; /* no reversing lights but a wander's */
    tb_status_frame(&in, FULL, f);
    CHECK(all(f, 47, 0, 100));

    in.backing_up = false;
    in.run = TB_MODE_WANDER;
    tb_status_frame(&in, FULL, f);
    CHECK(all(f, 0, 0, 100)); /* wandering: blue */

    in.backing_up = true;
    tb_status_frame(&in, FULL, f);
    CHECK(is(f, FRONT_LEFT, 0, 0, 100) && is(f, FRONT_RIGHT, 0, 0, 100));
    CHECK(is(f, REAR_LEFT, 100, 100, 100) && is(f, REAR_RIGHT, 100, 100, 100));

    in.event = TB_EVENT_LINK_LOST;
    tb_status_frame(&in, FULL, f);
    CHECK(all(f, 100, 78, 0)); /* yellow, with no reversing lights */

    in.event = TB_EVENT_FALLEN;
    tb_status_frame(&in, FULL, f);
    CHECK(all(f, 100, 0, 0)); /* red */

    in.event = TB_EVENT_STOPPED;
    tb_status_frame(&in, FULL, f);
    CHECK(all(f, 100, 25, 0)); /* orange */
}

/* Stopped, the front pair shows the selected mode and the rear pair white;
 * running, all four show the mode running. */
static void test_stopped_and_running(void)
{
    printf("stopped_and_running\n");
    static const int colour[TB_MODES][3] = {{0, 100, 0}, {0, 0, 100}, {47, 0, 100}};
    uint8_t f[TB_STATUS_BYTES];

    for (int m = 0; m < (int)TB_MODES; m++) {
        const int *c = colour[m];
        tb_status_in_t in = {.selected = (tb_mode_t)m};

        tb_status_frame(&in, FULL, f);
        CHECK(front(f, c[0], c[1], c[2]) && rear(f, 100, 100, 100));

        /* The selection says nothing while running: the mode running does. */
        in = (tb_status_in_t){.mode = 2, .armed = true, .run = (tb_mode_t)m,
                              .selected = (tb_mode_t)((m + 1) % (int)TB_MODES)};
        tb_status_frame(&in, FULL, f);
        CHECK(all(f, c[0], c[1], c[2]));

        /* Not upright yet: cyan, whatever the mode. */
        in.armed = false;
        tb_status_frame(&in, FULL, f);
        CHECK(all(f, 0, 100, 100));

        /* Stopped with a battery warning: the selection in front, the rear
         * pair red. */
        in = (tb_status_in_t){.selected = (tb_mode_t)m, .battery_low = true};
        tb_status_frame(&in, FULL, f);
        CHECK(front(f, c[0], c[1], c[2]) && rear(f, 100, 0, 0));

        /* A latched event: no selection shown. */
        in = (tb_status_in_t){.selected = (tb_mode_t)m, .event = TB_EVENT_LINK_LOST};
        tb_status_frame(&in, FULL, f);
        CHECK(all(f, 100, 78, 0));
        in.event = TB_EVENT_STOPPED;
        tb_status_frame(&in, FULL, f);
        CHECK(all(f, 100, 25, 0));

        /* A battery warning still turns the rear pair red. */
        in = (tb_status_in_t){.selected = (tb_mode_t)m, .battery_low = true};
        tb_status_frame(&in, FULL, f);
        CHECK(front(f, c[0], c[1], c[2]) && rear(f, 100, 0, 0));
    }

    /* A selection out of range reads as balance. */
    tb_status_in_t in = {.selected = TB_MODES};
    tb_status_frame(&in, FULL, f);
    CHECK(front(f, 0, 100, 0));
}

static void test_battery_overlay(void)
{
    printf("battery_overlay\n");
    uint8_t f[TB_STATUS_BYTES];
    tb_status_in_t in = {.mode = 2, .armed = true, .run = TB_MODE_WANDER,
                         .backing_up = true,
                         .battery_low = true};

    tb_status_frame(&in, FULL, f);
    CHECK(is(f, FRONT_LEFT, 0, 0, 100) && is(f, FRONT_RIGHT, 0, 0, 100));
    CHECK(is(f, REAR_LEFT, 100, 0, 0) && is(f, REAR_RIGHT, 100, 0, 0)); /* over reversing */

    in.event = TB_EVENT_LINK_LOST;
    tb_status_frame(&in, FULL, f);
    CHECK(is(f, FRONT_LEFT, 100, 78, 0) && is(f, REAR_LEFT, 100, 0, 0));

    in.event = TB_EVENT_FALLEN; /* already all red */
    tb_status_frame(&in, FULL, f);
    CHECK(all(f, 100, 0, 0));

    in.event = TB_EVENT_STOPPED; /* says more than the warning does */
    tb_status_frame(&in, FULL, f);
    CHECK(all(f, 100, 25, 0));

    in = (tb_status_in_t){.battery_low = true}; /* idle */
    tb_status_frame(&in, FULL, f);
    CHECK(is(f, FRONT_LEFT, 0, 100, 0) && is(f, REAR_RIGHT, 100, 0, 0));
}

static void test_brightness_and_fixed(void)
{
    printf("brightness_and_fixed\n");
    uint8_t f[TB_STATUS_BYTES];
    tb_status_in_t in = {.mode = 2, .armed = true, .event = TB_EVENT_FALLEN};

    tb_status_frame(&in, 0, f);
    CHECK(all(f, 0, 0, 0)); /* off */
    tb_status_frame(&in, 1, f);
    CHECK(all(f, 10, 0, 0));
    tb_status_frame(&in, TB_STATUS_LEVEL_DEFAULT, f);
    CHECK(all(f, 50, 0, 0));
    tb_status_frame(&in, 200, f); /* out of range reads as the brightest */
    CHECK(all(f, 100, 0, 0));

    in.fixed = true;
    in.fixed_rgb[0] = 255;
    in.fixed_rgb[1] = 128;
    in.fixed_rgb[2] = 51;
    in.battery_low = true; /* a fixed colour shows on all four regardless */
    tb_status_frame(&in, FULL, f);
    CHECK(all(f, 100, 50, 20));
    tb_status_frame(&in, 0, f);
    CHECK(all(f, 0, 0, 0));
}

static int warns_after(tb_battery_watch_t *w, float vbat, float limit_s)
{
    for (int i = 1; i * DT <= limit_s; i++) {
        tb_battery_watch_step(w, vbat, DT);
        if (w->low) {
            return i;
        }
    }
    return -1;
}

static void test_battery_watch(void)
{
    printf("battery_watch\n");
    tb_battery_watch_t w = {0};

    CHECK(warns_after(&w, 7.4f, 10.0f) == -1);
    CHECK(warns_after(&w, 4.15f, 10.0f) == -1); /* USB alone: no pack, no warning */

    /* Dips under load shorter than the hold time never warn. */
    for (int k = 0; k < 20; k++) {
        CHECK(warns_after(&w, 6.3f, 1.5f) == -1);
        tb_battery_watch_step(&w, 6.7f, DT);
    }
    CHECK(!w.low);

    const int n = warns_after(&w, 6.3f, 10.0f);
    CHECK(n >= 399 && n <= 401); /* 2 s */

    /* Latched: recovering under a lighter load does not clear it. */
    CHECK(warns_after(&w, 7.0f, 10.0f) == 1);
    /* Switching the pack off does. */
    tb_battery_watch_step(&w, 4.15f, DT);
    CHECK(!w.low);
    CHECK(warns_after(&w, 7.4f, 10.0f) == -1);
}

static void test_pace(void)
{
    printf("pace\n");
    tb_status_pace_t p = {0};
    uint8_t a[TB_STATUS_BYTES] = {0}, b[TB_STATUS_BYTES] = {0};

    b[1] = 50;
    CHECK(tb_status_pace(&p, a)); /* the first frame always goes, even all off */
    CHECK(!tb_status_pace(&p, a));

    /* A change goes out no sooner than TB_STATUS_MIN_CALLS calls after the
     * last frame, and then only once. */
    int sent_at = -1;
    for (int i = 3; i <= 12; i++) { /* calls 1 and 2 were above */
        if (tb_status_pace(&p, b)) {
            CHECK(sent_at == -1);
            sent_at = i;
        }
    }
    CHECK(sent_at == 1 + (int)TB_STATUS_MIN_CALLS);
    CHECK(memcmp(p.shown, b, sizeof b) == 0);

    /* A change that comes and goes while held back is never sent. */
    CHECK(!tb_status_pace(&p, b));
    tb_status_pace_t q = p;
    q.wait = 2;
    CHECK(!tb_status_pace(&q, a));
    CHECK(!tb_status_pace(&q, b));
    CHECK(!tb_status_pace(&q, b));
}

/* A long press's start waiting: all four white at full brightness,
 * whatever the level, the fixed colour or an event, and off between. */
static void test_start_blink_frame(void)
{
    printf("start_blink_frame\n");
    uint8_t f[TB_STATUS_BYTES];
    tb_status_in_t in = {.waiting = true, .blink = true, .battery_low = true,
                         .event = TB_EVENT_STOPPED, .fixed = true, .fixed_rgb = {1, 2, 3}};

    for (uint8_t level = 0; level < TB_STATUS_LEVELS; level++) {
        tb_status_frame(&in, level, f);
        CHECK(all(f, 100, 100, 100));
    }
    in.refused = true; /* a refused start: red */
    for (uint8_t level = 0; level < TB_STATUS_LEVELS; level++) {
        tb_status_frame(&in, level, f);
        CHECK(all(f, 100, 0, 0));
    }
    in.blink = false;
    tb_status_frame(&in, FULL, f);
    CHECK(all(f, 0, 0, 0));
    in.refused = false;
    tb_status_frame(&in, FULL, f);
    CHECK(all(f, 0, 0, 0));
    in.waiting = false; /* back to the status: stopped, orange */
    in.fixed = false;
    tb_status_frame(&in, FULL, f);
    CHECK(all(f, 100, 25, 0));
}

/* The blinks through the pacing, as the firmware sends them: a call every
 * ultrasonic period of 10 control periods (50 ms), the press at any phase
 * of it. Every change, the blinks, the offs between and the status again,
 * goes out, each within one ultrasonic period of its change: six for a
 * start (three white), four for a refused one (two red). */
static void start_blink_pace(bool refused)
{
    const unsigned period = 10U, dt_ms = 5U; /* control periods, and their ms */
    const int blinks = refused ? (int)TB_REFUSE_BLINKS : (int)TB_START_BLINKS;

    for (unsigned phase = 0; phase < period; phase++) {
        tb_status_pace_t p = {0};
        tb_start_t s = {0};
        tb_status_in_t in = {0};
        uint8_t f[TB_STATUS_BYTES], last[TB_STATUS_BYTES] = {0};
        int sent = 0, lit = 0, offs = 0, late = 0;
        int changed_at = -1;

        for (int t = -400; t < 400; t++) {
            if (t == 0) {
                tb_start_press(&s, refused);
            } else if (t > 0) {
                tb_start_step(&s, (uint16_t)dt_ms);
            }
            in.waiting = s.left_ms != 0;
            in.blink = tb_start_blink(&s);
            in.refused = s.refused;
            tb_status_frame(&in, 1, f);
            if (memcmp(f, last, sizeof f) != 0) {
                memcpy(last, f, sizeof f);
                changed_at = t;
            }
            if ((unsigned)(t + 400) % period == phase && tb_status_pace(&p, f)) {
                if (t >= 0) {
                    sent++;
                    lit += refused ? all(f, 100, 0, 0) : all(f, 100, 100, 100);
                    offs += all(f, 0, 0, 0);
                    late += t - changed_at >= (int)period;
                }
            }
        }
        CHECK(sent == 2 * blinks && lit == blinks && offs == blinks - 1 && late == 0);
    }
}

static void test_start_blink_pace(void)
{
    printf("start_blink_pace\n");
    start_blink_pace(false);
    start_blink_pace(true);
}

int main(void)
{
    test_state_colours();
    test_stopped_and_running();
    test_battery_overlay();
    test_brightness_and_fixed();
    test_battery_watch();
    test_pace();
    test_start_blink_frame();
    test_start_blink_pace();
    if (failures) {
        printf("%d check(s) failed\n", failures);
        return 1;
    }
    printf("all status tests passed\n");
    return 0;
}
