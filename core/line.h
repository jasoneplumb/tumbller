/*
 * Host command lines: the checksum that tells a line garbled on the way
 * in from a real command, and the split of a line into its command letter
 * and integer arguments. What each command does is the firmware's
 * (fw/main.c); this is here so it can be tested on the host.
 *
 * A line may end in `*HH`: the XOR of every byte before the `*`, as two
 * upper-case hex digits (NMEA's checksum), e.g. `h*68`. A line whose
 * checksum does not match is rejected, and so is one with no checksum when
 * one is required: the firmware requires it while the link watchdog is on
 * (`h MS`), which a host on a link that can garble (Bluetooth) always turns
 * on first. With it off, a terminal at the USB port can type plain lines.
 *
 * The XOR catches any one damaged, lost or added byte, and a lost line
 * ending, which joins two lines into one (sim/test_line.c); it misses two
 * errors in the same bit of different bytes.
 */
#ifndef TB_LINE_H
#define TB_LINE_H

#include <stdbool.h>
#include <stdint.h>

#define TB_LINE_ARGS 3 /* the most arguments any command takes */

typedef struct {
    char name;                  /* the command letter, the line's first byte */
    int8_t count;               /* arguments read; -1 if the rest is not integers */
    int32_t arg[TB_LINE_ARGS];  /* those not read are zero */
} tb_line_t;

/* Checks `text` and cuts off its checksum in place. False to reject it: a
 * checksum that does not match or is not two upper-case hex digits, none when
 * `required`, or nothing before it. */
bool tb_line_check(char *text, bool required);

/* Splits a checked line into its command letter and up to TB_LINE_ARGS
 * decimal integers. Anything else after the letter, or more integers than
 * that, gives a count of -1, so a mistyped argument is never taken for a
 * missing one. */
void tb_line_parse(const char *text, tb_line_t *out);

#endif
