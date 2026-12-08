/*
 * Glitch filter for a single-channel wheel encoder (#25). Switching a motor
 * on or off rang the encoder lines: with both wheels held still, up to 31
 * edges per switch were counted, and the balance loop, whose drive changes
 * sign several times a second, read the robot as travelling when it was not.
 *
 * An edge counts only if the line reads a different level from the last edge
 * that counted, and at least TB_EDGE_MIN_US after it. No real edge is that
 * close: free-running on a full pack, a wheel turns at most about
 * 8.4 V / 0.257 V s/rad (motor_k, measured: sim/plant.h) = 33 rad/s, an edge
 * every 330 us at 576 per turn, 1.3 times the window; balancing and driving,
 * the wheels stay under about 20 rad/s, an edge every 545 us or more. A burst of ringing counts at most once: the first edge that
 * reads a changed level. The count follows the line's level, so an edge
 * counted in error is taken back by the real edge after it, which then reads
 * the level already held and does not count.
 *
 * Plain C with no hardware dependencies, so the host tests use it as the
 * firmware's interrupt handlers do (fw/encoder.c).
 */
#ifndef TB_EDGE_H
#define TB_EDGE_H

#include <stdbool.h>
#include <stdint.h>

/* 150 us left most of the counts in place: with the wheels held still, 0.22
 * rad left and 0.33 rad right in one switching test, against 0.00 and 0.13
 * at 250 us (#25). The bursts last between the two. */
#define TB_EDGE_MIN_US 250U

typedef struct {
    uint32_t last_us; /* when the last counted edge came, us */
    uint8_t level;    /* the line's level then, 0 or 1 */
} tb_edge_t;

/* Starts from the line's present `level`, ready to count the next change. */
static inline void tb_edge_init(tb_edge_t *e, uint8_t level, uint32_t now_us)
{
    e->level = level ? 1U : 0U;
    e->last_us = now_us - TB_EDGE_MIN_US;
}

/* An edge interrupt, the line now at `level`, at `now_us` (wrapping at 2^32):
 * whether it counts. */
static inline bool tb_edge_accept(tb_edge_t *e, uint8_t level, uint32_t now_us)
{
    const uint8_t now_level = level ? 1U : 0U;

    if (now_level == e->level || now_us - e->last_us < TB_EDGE_MIN_US) {
        return false;
    }
    e->level = now_level;
    e->last_us = now_us;
    return true;
}

#endif
