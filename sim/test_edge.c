/*
 * Tests of the encoder glitch filter (core/edge.h), as fw/encoder.c uses it:
 * every change of the line raises an interrupt, which reads the line's level
 * and the time and asks whether the edge counts. A line is modelled as the
 * times at which it changes; each change is an interrupt reading the level
 * just set.
 */
#include <stdio.h>

#include "../core/edge.h"

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            failures++;                                                      \
        }                                                                    \
    } while (0)

/* A line starting at `level`, at time `start`, changing at each of the `n`
 * times in `at` (microseconds after `start`): the edges counted. */
static int count(uint8_t level, uint32_t start, const uint32_t *at, int n)
{
    tb_edge_t e;
    int counted = 0;

    tb_edge_init(&e, level, start);
    for (int i = 0; i < n; i++) {
        level ^= 1U;
        counted += tb_edge_accept(&e, level, start + at[i]);
    }
    return counted;
}

/* Clean edges every `spacing` us. */
static int clean(int n, uint32_t spacing, uint32_t start)
{
    uint32_t at[4000];

    for (int i = 0; i < n; i++) {
        at[i] = (uint32_t)(i + 1) * spacing;
    }
    return count(1, start, at, n);
}

/* Every real edge counts, from the fastest wheel (about 33 rad/s free on a
 * full pack: one edge per 330 us; core/edge.h) down to a crawl, the first
 * one included. */
static void test_clean_edges_all_count(void)
{
    printf("clean_edges_all_count\n");
    CHECK(clean(2000, 330, 0) == 2000);
    CHECK(clean(2000, TB_EDGE_MIN_US, 0) == 2000);
    CHECK(clean(100, 100000, 0) == 100);
    CHECK(clean(3, 1, 0) == 1); /* closer than any wheel: only the first */
}

/* Across the 2^32 us wrap of tick_now(), about 71 minutes in. */
static void test_counts_across_the_clock_wrap(void)
{
    printf("counts_across_the_clock_wrap\n");
    CHECK(clean(2000, 330, 0xFFFFFFFFUL - 100000UL) == 2000);
}

/* A burst of ringing with the wheel still: `changes` changes `gap` us apart.
 * An even number leaves the line where it was. */
static int burst(uint8_t level, int changes, uint32_t gap)
{
    uint32_t at[64];

    for (int i = 0; i < changes; i++) {
        at[i] = 1000U + (uint32_t)i * gap;
    }
    return count(level, 0, at, changes);
}

/* The stalled-wheel test on the robot counted up to 31 edges per motor
 * switch. Filtered, a burst counts once for each TB_EDGE_MIN_US it lasts,
 * started: once, if it is shorter than that. */
static void test_a_burst_counts_once_per_window(void)
{
    printf("a_burst_counts_once_per_window\n");
    const uint32_t gaps[] = {2, 4, 10};
    for (int g = 0; g < 3; g++) {
        for (int changes = 2; changes <= 62; changes += 2) {
            const uint32_t lasts = (uint32_t)(changes - 1) * gaps[g];
            const int most = 1 + (int)(lasts / TB_EDGE_MIN_US);
            CHECK(burst(1, changes, gaps[g]) <= most);
            CHECK(burst(0, changes, gaps[g]) <= most);
            if (lasts < TB_EDGE_MIN_US) {
                CHECK(burst(1, changes, gaps[g]) <= 1);
            }
        }
    }
}

/* Twenty switching bursts with the wheel still, 200 ms apart: at most one
 * count each, against up to 31 unfiltered. */
static void test_repeated_bursts_stay_bounded(void)
{
    printf("repeated_bursts_stay_bounded\n");
    uint32_t at[20 * 30];
    int n = 0;

    for (int b = 0; b < 20; b++) {
        for (int i = 0; i < 30; i++) {
            at[n++] = 1000U + (uint32_t)b * 200000U + (uint32_t)i * 2U;
        }
    }
    const int counted = count(1, 0, at, n);
    printf("  %d counted from %d changes in 20 bursts\n", counted, n);
    CHECK(counted <= 20);
}

/* A real edge that rings as it settles counts once. */
static void test_a_ringing_edge_counts_once(void)
{
    printf("a_ringing_edge_counts_once\n");
    uint32_t at[2000];
    int n = 0;

    for (int k = 0; k < 200; k++) {
        const uint32_t edge = (uint32_t)(k + 1) * 400U;
        for (int i = 0; i < 7; i++) { /* the edge, then three bounces back and forth */
            at[n++] = edge + (uint32_t)i * 3U;
        }
    }
    CHECK(count(1, 0, at, n) == 200);
}

/* A burst between real edges at 400 us costs at most one edge on the count
 * at any moment, and none by the next real edge: the count follows the
 * line's level. */
static void test_a_burst_among_real_edges_is_taken_back(void)
{
    printf("a_burst_among_real_edges_is_taken_back\n");
    for (int changes = 1; changes <= 31; changes++) {
        uint32_t at[64];
        int n = 0;
        for (int k = 1; k <= 10; k++) {
            at[n++] = (uint32_t)k * 400U;
        }
        for (int i = 0; i < changes; i++) { /* between the 10th and 11th edges */
            at[n++] = 4100U + (uint32_t)i * 2U;
        }
        for (int k = 11; k <= 20; k++) {
            at[n++] = (uint32_t)k * 400U;
        }
        const int counted = count(1, 0, at, n);
        /* An odd burst leaves the line changed: one real change, which the
         * next real edge then undoes; so 20 real edges count 19 to 21 times. */
        CHECK(counted >= 19 && counted <= 21);
    }
}

int main(void)
{
    test_clean_edges_all_count();
    test_counts_across_the_clock_wrap();
    test_a_burst_counts_once_per_window();
    test_repeated_bursts_stay_bounded();
    test_a_ringing_edge_counts_once();
    test_a_burst_among_real_edges_is_taken_back();

    printf("%s\n", failures ? "FAILED" : "all edge tests passed");
    return failures ? 1 : 0;
}
