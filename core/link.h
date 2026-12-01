/*
 * Link watchdog: notices when a host that asked for it has gone quiet, so a
 * wireless link that drops cannot leave the robot driving. Bluetooth's own
 * supervision timeout (2 to 18 s on Apple hosts) is far too slow for that.
 *
 * Off until the host sets a timeout, so runs with no host (the mode
 * button's) never see it. What to stop when the link is lost is the caller's.
 */
#ifndef TB_LINK_H
#define TB_LINK_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t timeout; /* control periods of quiet allowed; 0 = off */
    uint16_t quiet;   /* control periods since a line last arrived */
    bool lost;        /* declared lost, until a line arrives */
} tb_link_t;

/* Sets the timeout, 0 for off; also counts as a line arriving. */
void tb_link_init(tb_link_t *l, uint16_t timeout);
/* A complete line arrived. */
void tb_link_heard(tb_link_t *l);
/* One control period. True only in the period the link is declared lost:
 * the `timeout`th in a row with no line. */
bool tb_link_step(tb_link_t *l);

/*
 * Link rate. The Bluetooth module runs at 9600 and cannot be changed
 * from the board, so a cable-free run needs the serial link at 9600; USB logs
 * want 115200. The choice is kept in EEPROM as one byte. Only a magic value
 * means the slow rate, so erased EEPROM (0xFF), or anything else, reads as
 * the fast one: a robot is never left at a rate nobody asked for.
 */
#define TB_LINK_FAST_BAUD 115200UL
#define TB_LINK_SLOW_BAUD 9600UL
#define TB_LINK_SLOW_FLAG 0x96U
/* 9600 baud carries about 960 bytes a second and a report line is about 100,
 * so at most 5 reports a second leave room for replies: at 200 Hz, one every
 * 40 control periods or more. */
#define TB_LINK_SLOW_MIN_REPORT_TICKS 40U

/* The byte to store for a rate. */
uint8_t tb_link_rate_byte(bool slow);
/* The rate a stored byte selects. */
uint32_t tb_link_baud(uint8_t stored);
/* Whether a report period, in control periods, fits the link at `baud`. */
bool tb_link_report_fits(uint32_t baud, uint16_t ticks);

#endif
