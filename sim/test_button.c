/*
 * Tests of the mode button's debounce and press length (core/button.c),
 * sampled at the control rate as the firmware does, and of its press map.
 */
#include <stdio.h>

#include "../core/button.h"

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            failures++;                                                      \
        }                                                                    \
    } while (0)

#define DT_MS 5U /* 200 Hz */

typedef struct {
    int shorts, longs;
    int last_at; /* sample of the latest event, counted from 1 */
} seen_t;

/* Holds the level for `ms`, counting the events. `*t` counts samples. */
static void hold(tb_button_t *b, bool pressed, unsigned ms, seen_t *seen, int *t)
{
    for (unsigned k = 0; k < ms / DT_MS; k++) {
        const tb_button_event_t e = tb_button_step(b, pressed, DT_MS);
        ++*t;
        if (e == TB_BUTTON_SHORT) {
            seen->shorts++;
            seen->last_at = *t;
        } else if (e == TB_BUTTON_LONG) {
            seen->longs++;
            seen->last_at = *t;
        }
    }
}

static void test_short_press(void)
{
    printf("short_press\n");
    tb_button_t b = {0};
    seen_t s = {0};
    int t = 0;

    hold(&b, false, 1000, &s, &t);
    CHECK(s.shorts == 0 && s.longs == 0); /* released: nothing */

    hold(&b, true, 300, &s, &t);
    CHECK(s.shorts == 0 && s.longs == 0); /* nothing until it is let go */
    CHECK(b.down);
    hold(&b, false, 45, &s, &t);
    CHECK(s.shorts == 0); /* still within the debounce */
    hold(&b, false, 5, &s, &t);
    CHECK(s.shorts == 1 && s.longs == 0);
    CHECK(s.last_at == t); /* 50 ms after the release */
    hold(&b, false, 1000, &s, &t);
    CHECK(s.shorts == 1);

    /* Two presses in a row are two steps. */
    hold(&b, true, 100, &s, &t);
    hold(&b, false, 100, &s, &t);
    CHECK(s.shorts == 2);
}

static void test_debounce(void)
{
    printf("debounce\n");
    tb_button_t b = {0};
    seen_t s = {0};
    int t = 0;

    /* Pulses under 50 ms are noise, however many. */
    for (int k = 0; k < 50; k++) {
        hold(&b, true, 45, &s, &t);
        hold(&b, false, 45, &s, &t);
    }
    CHECK(s.shorts == 0 && s.longs == 0 && !b.down);

    /* A bouncing contact on the way down and up gives one press. */
    for (int k = 0; k < 5; k++) {
        hold(&b, true, 5, &s, &t);
        hold(&b, false, 5, &s, &t);
    }
    hold(&b, true, 200, &s, &t);
    for (int k = 0; k < 5; k++) {
        hold(&b, false, 10, &s, &t);
        hold(&b, true, 5, &s, &t);
    }
    CHECK(s.shorts == 0 && b.down);
    hold(&b, false, 200, &s, &t);
    CHECK(s.shorts == 1 && s.longs == 0);

    /* The shortest press that counts: 50 ms down. */
    hold(&b, true, 50, &s, &t);
    hold(&b, false, 50, &s, &t);
    CHECK(s.shorts == 2);
}

static void test_long_press(void)
{
    printf("long_press\n");
    tb_button_t b = {0};
    seen_t s = {0};
    int t = 0;

    hold(&b, true, 2045, &s, &t);
    CHECK(s.longs == 0); /* 50 ms to settle, then 1995 ms held */
    hold(&b, true, 5, &s, &t);
    CHECK(s.longs == 1 && s.shorts == 0 && s.last_at == t); /* while still down */
    hold(&b, true, 5000, &s, &t);
    CHECK(s.longs == 1); /* once per press */
    hold(&b, false, 200, &s, &t);
    CHECK(s.longs == 1 && s.shorts == 0); /* and its release says nothing */

    /* Just short of long is short. */
    hold(&b, true, 2040, &s, &t);
    hold(&b, false, 200, &s, &t);
    CHECK(s.longs == 1 && s.shorts == 1);

    /* A long press after a long press. */
    hold(&b, true, 2100, &s, &t);
    hold(&b, false, 200, &s, &t);
    CHECK(s.longs == 2 && s.shorts == 1);
}

static void test_held_at_power_up(void)
{
    printf("held_at_power_up\n");
    tb_button_t b = {0};
    seen_t s = {0};
    int t = 0;

    /* Held from the first sample: a press like any other. */
    hold(&b, true, 500, &s, &t);
    hold(&b, false, 100, &s, &t);
    CHECK(s.shorts == 1 && s.longs == 0);
}

/* A step longer than either limit still holds the timers to them. */
static void test_long_step(void)
{
    printf("long_step\n");
    tb_button_t b = {0};

    CHECK(tb_button_step(&b, true, 60) == TB_BUTTON_NONE);
    CHECK(b.down && b.steady_ms == TB_BUTTON_DEBOUNCE_MS);
    CHECK(tb_button_step(&b, true, 3000) == TB_BUTTON_LONG);
    CHECK(b.held_ms == TB_BUTTON_LONG_MS);
    CHECK(tb_button_step(&b, false, 60) == TB_BUTTON_NONE);
    CHECK(!b.down);
}

/* Stopped, a short press selects the next mode, round the three. */
static void test_short_stopped(void)
{
    printf("short_stopped\n");
    tb_mode_t sel = TB_MODE_BALANCE;

    CHECK(tb_button_press(TB_BUTTON_SHORT, false, TB_MODE_FOLLOW, &sel) == TB_PRESS_SELECT);
    CHECK(sel == TB_MODE_WANDER); /* `current` is ignored when stopped */
    CHECK(tb_button_press(TB_BUTTON_SHORT, false, TB_MODE_BALANCE, &sel) == TB_PRESS_SELECT);
    CHECK(sel == TB_MODE_FOLLOW);
    CHECK(tb_button_press(TB_BUTTON_SHORT, false, TB_MODE_BALANCE, &sel) == TB_PRESS_SELECT);
    CHECK(sel == TB_MODE_BALANCE);
}

/* Running, a short press switches to the mode after the one running, never
 * stops, and selects it. */
static void test_short_running(void)
{
    printf("short_running\n");
    static const tb_mode_t next[TB_MODES] = {TB_MODE_WANDER, TB_MODE_FOLLOW, TB_MODE_BALANCE};

    for (int cur = 0; cur < (int)TB_MODES; cur++) {
        for (int was = 0; was < (int)TB_MODES; was++) {
            tb_mode_t sel = (tb_mode_t)was;
            CHECK(tb_button_press(TB_BUTTON_SHORT, true, (tb_mode_t)cur, &sel)
                  == TB_PRESS_SWITCH);
            CHECK(sel == next[cur]);
        }
    }
}

/* A long press starts the selected mode when stopped and stops when
 * running, never changing the selection. */
static void test_long_map(void)
{
    printf("long_map\n");
    for (int m = 0; m < (int)TB_MODES; m++) {
        tb_mode_t sel = (tb_mode_t)m;
        CHECK(tb_button_press(TB_BUTTON_LONG, false, TB_MODE_BALANCE, &sel) == TB_PRESS_START);
        CHECK(sel == (tb_mode_t)m);
        CHECK(tb_button_press(TB_BUTTON_LONG, true, TB_MODE_FOLLOW, &sel) == TB_PRESS_STOP);
        CHECK(sel == (tb_mode_t)m);
        CHECK(tb_button_press(TB_BUTTON_NONE, true, TB_MODE_FOLLOW, &sel) == TB_PRESS_NOTHING);
        CHECK(tb_button_press(TB_BUTTON_NONE, false, TB_MODE_FOLLOW, &sel) == TB_PRESS_NOTHING);
        CHECK(sel == (tb_mode_t)m);
    }
}

/* Power-up: the saved byte selects the mode; erased EEPROM, or anything but
 * a mode, is balance. A mode saved reads back as itself. */
static void test_saved_mode(void)
{
    printf("saved_mode\n");
    CHECK(tb_mode_from_byte(0xFF) == TB_MODE_BALANCE); /* erased */
    CHECK(tb_mode_from_byte(0) == TB_MODE_BALANCE);
    CHECK(tb_mode_from_byte(1) == TB_MODE_WANDER);
    CHECK(tb_mode_from_byte(2) == TB_MODE_FOLLOW);
    for (unsigned b = TB_MODES; b <= 0xFF; b++) {
        CHECK(tb_mode_from_byte((uint8_t)b) == TB_MODE_BALANCE);
    }
    for (int m = 0; m < (int)TB_MODES; m++) {
        CHECK(tb_mode_from_byte((uint8_t)m) == (tb_mode_t)m);
    }
}

/* From power-up through the debounce: two short presses and a long one,
 * stopped, start a follow. */
static void test_presses_to_start(void)
{
    printf("presses_to_start\n");
    tb_button_t b = {0};
    tb_mode_t sel = tb_mode_from_byte(0xFF);
    int selects = 0, starts = 0;
    const struct {
        bool pressed;
        unsigned ms;
    } steps[] = {{false, 500}, {true, 200}, {false, 300}, {true, 200}, {false, 300},
                 {true, 2100}, {false, 300}};

    for (unsigned k = 0; k < sizeof steps / sizeof steps[0]; k++) {
        for (unsigned j = 0; j < steps[k].ms / DT_MS; j++) {
            const tb_press_t p =
                tb_button_press(tb_button_step(&b, steps[k].pressed, DT_MS), false, sel, &sel);
            selects += p == TB_PRESS_SELECT;
            starts += p == TB_PRESS_START;
        }
    }
    CHECK(selects == 2 && starts == 1 && sel == TB_MODE_FOLLOW);
}

/* A long press's start: three blinks over TB_START_MS, the run
 * starting only once they end; when refused, two red ones over
 * TB_REFUSE_MS and no start. */
static void test_start_blinks(void)
{
    printf("start_blinks\n");
    tb_start_t s = {0};
    int ons = 0, starts = 0, started_at = -1;
    bool was = false;

    CHECK(!tb_start_blink(&s) && !tb_start_step(&s, DT_MS)); /* zeroed: none */
    CHECK(tb_start_press(&s, false));
    CHECK(tb_start_blink(&s) && !s.refused); /* white at once */
    for (int t = 1; t <= 400; t++) { /* 2 s of control periods */
        const bool blink = tb_start_blink(&s);
        ons += blink && !was;
        was = blink;
        if (tb_start_step(&s, DT_MS)) {
            starts++;
            started_at = t;
        }
    }
    CHECK(ons == (int)TB_START_BLINKS && starts == 1);
    CHECK(started_at * (int)DT_MS == (int)TB_START_MS && TB_START_MS == 1000U);
    CHECK(!s.left_ms && !tb_start_blink(&s));

    /* Each blink on and off for TB_START_BLINK_MS. */
    tb_start_t p = {0};
    tb_start_press(&p, false);
    for (unsigned ms = 0; ms < TB_START_MS; ms += DT_MS) {
        CHECK(tb_start_blink(&p) == ((ms / TB_START_BLINK_MS) % 2U == 0U));
        tb_start_step(&p, DT_MS);
    }

    /* Refused: two blinks, each on and off for TB_START_BLINK_MS, and no
     * start. */
    tb_start_t r = {0};
    int red_ons = 0, ended_at = -1;
    was = false;
    CHECK(!tb_start_press(&r, true));
    CHECK(r.refused && tb_start_blink(&r)); /* red at once */
    for (int t = 0; t < 400; t++) {
        const unsigned ms = (unsigned)t * DT_MS;
        const bool blink = tb_start_blink(&r);
        CHECK(blink == (ms < TB_REFUSE_MS && (ms / TB_START_BLINK_MS) % 2U == 0U));
        red_ons += blink && !was;
        was = blink;
        CHECK(!tb_start_step(&r, DT_MS));
        if (!r.left_ms && ended_at < 0) {
            ended_at = t + 1;
        }
    }
    CHECK(red_ons == (int)TB_REFUSE_BLINKS && TB_REFUSE_BLINKS == 2U);
    CHECK(ended_at * (int)DT_MS == (int)TB_REFUSE_MS && TB_REFUSE_MS == 600U);

    /* A start accepted during a refused one's blinks: white, and it starts. */
    tb_start_t a = {0};
    tb_start_press(&a, true);
    tb_start_step(&a, 300U);
    CHECK(tb_start_press(&a, false) && !a.refused && a.left_ms == TB_START_MS);
    CHECK(!tb_start_step(&a, 995U) && tb_start_step(&a, 5U));

    /* Stopped while blinking (the firmware zeroes `left_ms`): no start. */
    tb_start_t c = {0};
    tb_start_press(&c, false);
    tb_start_step(&c, 500U);
    c.left_ms = 0;
    CHECK(!tb_start_blink(&c) && !tb_start_step(&c, 600U));

    /* A long press that stops a run acts in the period it is reported. */
    tb_button_t b = {0};
    tb_mode_t sel = TB_MODE_BALANCE;
    tb_press_t first = TB_PRESS_NOTHING;
    int t = 0;
    while (first == TB_PRESS_NOTHING && t < 1000) {
        first = tb_button_press(tb_button_step(&b, true, DT_MS), true, TB_MODE_WANDER, &sel);
        t++;
    }
    CHECK(first == TB_PRESS_STOP && t * DT_MS == TB_BUTTON_DEBOUNCE_MS + TB_BUTTON_LONG_MS);
}

int main(void)
{
    test_short_press();
    test_debounce();
    test_long_press();
    test_held_at_power_up();
    test_long_step();
    test_short_stopped();
    test_short_running();
    test_long_map();
    test_saved_mode();
    test_presses_to_start();
    test_start_blinks();
    if (failures) {
        printf("%d check(s) failed\n", failures);
        return 1;
    }
    printf("all button tests passed\n");
    return 0;
}
