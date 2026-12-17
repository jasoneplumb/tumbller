/*
 * Tumbller firmware: runs the control core at 200 Hz and takes line commands
 * over the serial port. It starts idle with the motor driver in standby.
 *
 * Commands (one per line, decimal integers), each optionally ending in a
 * checksum, `*HH` (core/line.h): the XOR of the line's bytes before the `*`,
 * as two upper-case hex digits, e.g. `h*68`. While the link watchdog is on
 * (`h MS`, below) the checksum is required. A line whose checksum does not
 * match, or that has none when one is required, is answered `err sum` and
 * changes nothing: it does not stop or end anything, and does not feed the
 * watchdog. The report's `le` counts those lines and the over-long
 * ones, which are dropped with no reply. With the watchdog off, as at
 * power-up, a terminal at the USB port can type plain lines.
 *   b [SECONDS]    balance: motors enable once the robot is held still
 *                  within 6 deg of a saved trim (with none, within 30 deg),
 *                  taking the trim from there, or it stands up by itself
 *                  from a stand (both below); with
 *                  SECONDS (max 600), stop by itself after that long
 *   s              stop: back to idle, motors in standby
 *   m L R MS       open-loop test: L and R millivolts for MS ms (5..3000);
 *                  the voltages are held to the `v` limit. Sending it again
 *                  during a test replaces the voltages and the time left.
 *   d MM_S MRAD_S [MS]
 *                  drive while balancing: forward speed in mm/s (up to 460
 *                  either way) and turn rate in mrad/s (up to 1000, positive
 *                  to the left), for MS ms (5..5000, default 1000). Both
 *                  return to zero when the time runs out, so a host that
 *                  goes quiet stops the robot; send it again to keep going.
 *                  Refused unless the robot is upright and balancing, and
 *                  cancelled if it tips past the cutoff. The robot has been
 *                  driven at 0.46 m/s and turned at 1 rad/s.
 *   a MRAD_S2      limit on how fast the speed command may change, in
 *                  mrad/s^2 of wheel rotation (500..20000, default 4636).
 *                  Above the default is for experiments: at 15450 a
 *                  0.46 m/s drive tipped the robot over.
 *   x              wander (core/wander.h): drive forward at 0.23 m/s,
 *                  slowing to half from 50 cm short of an obstacle the
 *                  ultrasonic sensor sees, until 20 cm short of it, a side
 *                  IR sensor sees something, or a bump; back up about 9 in,
 *                  turn a random 95..175 deg away from the side that was hit
 *                  (by the yaw rate's snap, or the drive the yaw loop adds
 *                  against it) or seen (either way when that was neither
 *                  side or both),
 *                  repeat. A back-up whose wheels stay well behind its speed
 *                  target for 1 s, pinned against something, ends where it
 *                  is with `wander: back-up stuck`, and the speed loop
 *                  starts afresh before the robot settles and turns. One
 *                  that crawls to a near stop within 5 cm of its end ends
 *                  there. Refused
 *                  unless the robot is upright and balancing. A fall, the
 *                  balance time limit, the link watchdog (`h`), any
 *                  command line but `h`, `x` included, or a press of the
 *                  mode button (below; a short press switches to follow)
 *                  ends it.
 *   f [MM]         follow (core/follow.h): keep the ultrasonic reading at MM
 *                  (150..400, default 200) from an object ahead, driving
 *                  toward it or backing away, at up to `d`'s 460 mm/s and
 *                  `a`'s ramp, closing no faster than it could stop from by
 *                  100 mm. Turns toward the side IR sensor that sees
 *                  something, when only one does. Readings outside 30..500
 *                  mm are nothing; with no range it holds where it can
 *                  stop, `x=7` once neither sensor has seen anything for
 *                  1 s, until something is back in range, and never
 *                  wanders. Refused unless the
 *                  robot is upright and balancing. Ends as wander does: a
 *                  fall, the time limit, the link watchdog, any command
 *                  line but `h`, `f` included, or a press of the mode
 *                  button (a short press switches to balance).
 *   l              print the flight record (core/record.h): the last 8 s,
 *                  at 10 Hz, of the latest balance run, kept across
 *                  power-off. A fall freezes it 0.5 s later; otherwise the
 *                  end of the run does. One `rec` line per sample, after a
 *                  header giving why the run ended. Only while idle.
 *   g              measure the gyro offsets; the robot must be still
 *   v MV           per-motor voltage limit in millivolts
 *   p INDEX MILLI  set a gain of the active controller to MILLI / 1000, in
 *                  the order of core/control.h; 7 is the stiction dither in
 *                  V (default 1000, 0 for none, at most STICK_MAX_MV)
 *   r TICKS        report every TICKS control periods (4..200; 40..200, at
 *                  most 5 a second, when the link runs at 9600)
 *   n 0|1          link rate, kept across power-off: 0 for 115200 (the
 *                  default, and what erased EEPROM gives), 1 for 9600, the
 *                  rate of the Bluetooth module, which cannot be changed from
 *                  the board. Takes effect at the next power-up;
 *                  the boot line says which rate is in use (`link=`). Both
 *                  the USB port and Bluetooth then run at that rate.
 *                  Flashing is unaffected: the bootloader runs at 115200
 *                  before this firmware starts. Only while idle.
 *   w              stall the loop on purpose, to test the watchdog reset
 *   k [CODE]       talk to the Bluetooth module (DX-BT16, on the same pins
 *                  as the USB serial port) in its AT command mode. At each of
 *                  9600, 19200, 38400, 57600 and 115200 baud in turn, sends
 *                  `AT+VERSION` and `AT+BAUD`, or with CODE (1..5) only
 *                  `AT+BAUD<CODE>`, and prints whatever comes back within
 *                  0.3 s as `bt <baud> <command>: <reply>`, then `bt done`.
 *                  Non-printing bytes show as \xHH; `(none)` is no reply.
 *                  Nothing is assumed about what the module says: the rate
 *                  that answers is the one it runs at. On the robot it answers
 *                  `+BAUD=0` at 9600 only now and then, and no set command
 *                  has taken effect. The module takes AT commands
 *                  only while no Bluetooth host is connected (its blue LED
 *                  off), so send this over USB. Only while idle; takes about
 *                  3 s, with no reports and other lines ignored meanwhile.
 *   h MS           link watchdog, for a host on a link that can drop
 *                  (Bluetooth): with MS (100..5000), once no complete line has
 *                  arrived for MS ms, a drive, wander, follow or motor test
 *                  ends and `link lost, driving stopped` is printed.
 *                  Balancing goes on. `h 0` turns it off, as it is at
 *                  power-up, so runs with no host (the mode button) never
 *                  see it.
 *                  While it is on, every line needs its checksum (above),
 *                  `h 0` included; a power cycle also turns it off.
 *   h              heartbeat: does nothing, and has no reply. Unlike every
 *                  other line it does not end a wander or a follow, so a
 *                  host can send it to keep the watchdog fed. Any line that is not rejected
 *                  feeds it.
 *   c [LEVEL | R G B]
 *                  status LEDs (below): with no argument, show the status,
 *                  as at power-up; with LEVEL (0..4), set the brightness,
 *                  0 for off, kept across power-off (default 3); with R G B
 *                  (0..255 each), show that colour on all four LEDs instead
 *                  of the status, at the set brightness.
 *   z              lie down backward onto the back stand (core/app.h), as
 *                  the phone app's `4`: balancing upright, settle under the
 *                  balance controller (wheels under 1.5 rad/s and tilt
 *                  within 3 deg of the trim for 0.5 s), drive both wheels
 *                  forward at 3 V until the tilt reaches 6 deg behind the
 *                  trim (at most 0.5 s), brake for 1 s, or until 30 deg
 *                  behind, while it falls onto the stand, then stop:
 *                  `lay down`. Balancing
 *                  but not upright, it stops at once (`stopped`); refused
 *                  (`err z`) unless balancing. Any command line but `h`, or
 *                  a short press of the mode button, while it settles ends
 *                  it and it goes on balancing; once tipping it goes on to
 *                  the stand: `d`, `x` and `f` are refused (`err d` and so
 *                  on), and the app's joystick, `1`, `2` and `5` ignored.
 *   t DEG          set the balance trim (below) to DEG (-30..30, whole
 *                  degrees; `t 0` clears it), kept across power-off. Only
 *                  while idle (`err t`). The report's `t0=` gives it, idle
 *                  too; a print command did not fit in flash.
 * Any other line that passes its checksum check stops, like `s`, and is
 * answered `stopped`; `u`, the untethered start (since removed), is one of
 * them.
 *
 * Phone app (ElegooKit; core/app.h): while the link watchdog is off, a
 * byte from the app's set that starts a line, with nothing after it for
 * 50 ms, is the app's button, not a line (the same byte again within that
 * time, a held button repeating, acts on the first). `f`/`b` drive at
 * 0.2 m/s and `l`/`i` turn at 1 rad/s, as `d` for 1 s, upright only; `s`,
 * the app's release, stops that drive and keeps balancing, leaving a wander
 * or a follow running; `1` follows, `2` wanders and `5` balances (stands
 * up): from idle they start a balance at a 6 V limit, as the mode button's
 * long press does, then follow or wander at once if upright, else once
 * upright for 2 s (`app: start wander`, `app: wandering`; `app: err imu`,
 * `app: err battery`). An app wander or follow ends after 5 minutes,
 * balancing on (`app: time limit, driving stopped`): the app has no
 * heartbeat. `4` lies down, as `z`; `9`, `7`, `8` and `6` set the LED
 * brightness off, a step dimmer, a step brighter and the default, kept as
 * `c LEVEL` is; `0` and `3` do nothing.
 *
 * Mode button (S2 on D10, core/button.h), for runs with no host. Its modes
 * are balance, wander and follow, in that order round; one is selected,
 * kept across power-off (balance from erased EEPROM). Stopped, a short press
 * selects the next mode (`button: mode wander`) and a long press (held 2 s,
 * acting while still held) starts the selected one (`button: start wander`)
 * after blinking all four LEDs white three times over 1 s, so the
 * hand that steadied the robot is off it first; any press meanwhile stops
 * it (`button: stop`), as does a command line or an app button but `s`
 * and the LED ones, silently. A start the IMU or battery refuses
 * (`button: err battery`) blinks them red twice instead and starts
 * nothing. Then
 * a balance at a 6 V limit with no time limit, as `b`, then for wander or
 * follow, once upright for 2 s, that as `x` or `f` (`button: wandering`,
 * `button: following`). Power-up is always stopped, with the last mode
 * selected, even on a robot whose EEPROM still holds `u 1` from before it was
 * removed.
 * Running (a balance run), a short press switches to the mode after the one running
 * without stopping and selects it (`button: switch follow`): a wander or a
 * follow ends at once and the next starts after 2 s upright, at the voltage
 * limit the run had (the operator's for `b`, `x` or `f`); a long press stops
 * at once (`button: stop`). A fall ends a wander or a follow; set upright,
 * a button run starts it again 2 s later. A motor test is not a mode: any
 * press ends it. A start refused prints `button: err imu` or `button: err battery`.
 * Presses under 50 ms are ignored as noise, as are all presses during `k`.
 * Like a command line, a press clears a red or orange LED state; a command
 * line other than `h` ends a button run's mode, leaving it balancing.
 *
 * Balance trim (core/control.h): the tilt read at which the robot
 * balances, 0 unless its centre of mass is off its axis, as with the back
 * stand on (about +20 deg). Every angle in this list is measured from it: the
 * set-point, the 35 deg cutoff, the 8 deg re-arm window, the stand-up's
 * window and `stood up`, wander's propped lean and the lie-down's; past
 * 55 deg read it also disarms, as past the cutoff, whatever the trim. A
 * balance run started from idle (`b`, the button's long press, the app's
 * `1`, `2` and `5`) arms, the first time, where it is held still (tilt rate
 * under 0.1 rad/s) for 0.5 s, and the trim becomes the tilt read there;
 * until then it does not arm in the 8 deg window. With a trim saved (not 0),
 * that is only within 6 deg of it (and 30 deg read): further, it is resting
 * on a stand, and stands up from there (below), as from the lengthened back
 * stand at 7 deg read, 10 to 13 deg behind the trim. With none saved,
 * it is anywhere within 30 deg read, so a robot lying still on a
 * stand there captures that lean, arms leaning on the stand, and does not
 * stand up. While balancing upright
 * within 8 deg of it, with no drive, wander, follow or lie-down (or leaning
 * still on that stand), the trim follows the mean tilt read (10 s time
 * constant, within 30 deg); a stop writes it to EEPROM if it moved more than
 * 1 deg and it is still armed, and not stopped by the saturation stop, but
 * only with a trim saved when the run started: with none, the capture may
 * be a stand's lean, so it is never kept, and `t DEG` saves the first.
 *
 * Standing up: balancing but not armed, a robot lying still (tilt rate under
 * 0.1 rad/s) for 1 s at a lean of 6 to 25 deg read, forward or back, as on a
 * stand, drives itself up with the balance controller and balances from
 * there, printing `standing up`, then `stood up` once within 8 deg. It needs
 * a voltage limit (`v`) of 6 V or more and a battery reading as high; at the
 * default 3 V it waits to be held upright, as before. It has 0.4 s to come
 * up; if it does not, or it tips past the cutoff, the motors stop with
 * `stand-up failed`, which counts as a fall, and it does not try again until
 * held upright or the next run. Nor does it after any fall or fault: a
 * robot that fell may come to rest in the window, and is not on a stand.
 * While it stands up it is armed (`a=1`) but not upright: `d`, `x` and `f`
 * are refused, a button run's wander or follow waits, the LEDs stay cyan,
 * and the saturation stop does not count.
 * Once up, it moves about 11 cm (3.5 rad of wheel travel) away from the
 * stand, back after rising from a forward lean and forward after a backward
 * one, at up to 0.1 m/s and `a`'s ramp (`s=` shows it), and holds there, so
 * the swings of balancing do not bump a stand left in place. A `d`,
 * `x` or `f` meanwhile takes over and drops the rest of the move. A robot
 * leaning on its stand by less than 8 deg arms there as if held upright, and
 * neither stands up nor moves off, unless a run from idle with a trim saved
 * is capturing: then from 6 deg it stands up, and is up at once. These leans
 * are from the trim: the window is 6 to 25 deg from it. With no trim saved,
 * a run from idle captures first (above), so it stands up only from a lean
 * beyond 30 deg read: from no stand at all.
 *
 * A balance run also stops by itself if a motor is held at the voltage limit
 * for SATURATION_STOP_S: the robot is out of control, or has been picked up
 * and is spinning its wheels. Periods when the tilt rate runs against the
 * drive by over 0.2 rad/s (TB_SAT_CATCH_RATE), as when it catches a lean on
 * carpet, pause the count: cutting the motors then drops a robot that
 * would have caught itself.
 *
 * The four RGB LEDs (core/status.h) show the state: idle, the selected mode's
 * colour on the front pair and white on the rear; magenta motor test, cyan
 * balancing but not yet upright, standing up included, and once upright,
 * all four green balancing, blue wandering and violet following, a button
 * run in its mode's colour before its drive starts, with the rear pair white
 * while a wander backs up,
 * yellow link lost until a line arrives, red fallen until set upright,
 * orange stopped by a low battery or a saturated drive, and white blinks,
 * at full brightness whatever `c`, while a long press's start waits, or
 * red ones, twice, when it is refused.
 * Red and orange last until the next command line, `h` aside. A battery
 * reading below 6.5 V for 2 s turns the rear pair red until the pack is
 * switched off. A frame goes out only on a change, at most 5 a second, just
 * before an ultrasonic trigger.
 *
 * Report line:
 *   M=<mode> a=<armed> t=<tilt> t0=<trim> w=<wheel speed> s=<speed target>
 *   y=<yaw rate> u=<left>,<right> p=<left>,<right> b=<battery> f=<faults>
 *   e=<IMU errors> us=<loop time> o=<overruns> x=<wander phase> d=<distance>
 *   ir=<left>,<right> le=<rejected lines>
 * with mode 0 idle, 1 test, 2 balance; tilt, measured from the trim, and the
 * trim in 0.01 deg (the tilt read is their sum; so is the flight record's
 * tilt with the trim); wheel speed, its
 * target after the ramp limit, and yaw rate in 0.01 rad/s; u the motor
 * voltages in mV; p each wheel's angle relative to the body in mrad; battery
 * in mV; loop time in microseconds; wander phase 0 when neither wandering
 * nor following, else 1 forward, 2 back up, 3 settle, 4 turn, 5 settle, or
 * 6 following and 7 following with nothing in sight, so holding; distance
 * ahead from the ultrasonic sensor in mm, 0 when there was no echo in range;
 * ir how many of the last 8 bursts of each side IR sensor were hits
 * (fw/ir.c), 5 or more being an obstacle on that side; rejected lines the
 * command lines refused since power-up, for a bad or missing checksum or for
 * being too long (above).
 */
#include <avr/eeprom.h>
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <avr/wdt.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "hal.h"
#include "../core/robot.h"
#include "../core/record.h"
#include "../core/wander.h"
#include "../core/follow.h"
#include "../core/link.h"
#include "../core/status.h"
#include "../core/button.h"
#include "../core/line.h"
#include "../core/app.h"

#define CONTROL_DT (1.0f / (float)HAL_TICK_HZ)
#define DEG (3.14159265f / 180.0f)

#define TEST_MIN_MS (1000 / (int32_t)HAL_TICK_HZ) /* one control period */
#define TEST_MAX_MS 3000
#define DRIVE_DEFAULT_MS 1000
#define DRIVE_MAX_MS 5000
#define DRIVE_MAX_MM_S 460 /* 300 when wheel speeds were read 1.545 times low */
#define DRIVE_MAX_MRAD_S 1000
#define V_MAX_DEFAULT 3.0f /* V; raised with the `v` command once it behaves */
/* A two-cell pack below this is either flat or switched off (USB alone reads
 * about 4.15 V). Motors are not driven. */
#define BATTERY_MIN 6.0f
/* No logged run held the limit for over 0.04 s while in control, until a
 * catch on carpet held it for 0.5 s, which no longer counts. */
#define SATURATION_STOP_S 0.5f
/* Above follow's stop_range (100 mm), or it could not keep pace there. */
#define FOLLOW_MIN_MM 150
#define FOLLOW_MAX_MM 400
#define LINK_MIN_MS 100
#define LINK_MAX_MS 5000

typedef enum { MODE_IDLE, MODE_TEST, MODE_BALANCE } run_mode_t;

/* EEPROM byte 0 held the untethered start's flag (`u`, since removed). It
 * is left unused, not reused: a robot may still hold the old flag there,
 * and nothing reads it. */
/* Link rate (`n`, core/link.h): one byte, read once at power-up. */
#define LINK_RATE_ADDR ((uint8_t *)1)
/* LED brightness (`c LEVEL`); anything out of range, erased EEPROM included,
 * reads as the default. */
#define LED_LEVEL_ADDR ((uint8_t *)2)
/* The mode button's selected mode (core/button.h), written on a change only;
 * anything but a mode, erased EEPROM included, reads as balance. */
#define MODE_ADDR ((uint8_t *)3)
/* The balance trim (`t`, core/control.h: tb_trim_byte), written by `t` and
 * at the end of a run as tb_trim_save says; erased EEPROM reads as 0. */
#define TRIM_ADDR ((uint8_t *)4)
/* Upright before a button or app run's wander or follow drives, so the push
 * of the press has settled first. */
#define AUTO_DRIVE_TICKS (2U * HAL_TICK_HZ)
/* A wander or a follow the app started ends after this long, leaving the
 * robot balancing: the app sends no heartbeat, so nothing else ends one when
 * the phone goes away. 5 minutes, at 200 Hz, fits 16 bits. */
#define APP_RUN_TICKS (300U * HAL_TICK_HZ)
/* V: the limit every balance run on the robot has used. Runs started with no
 * host, by the mode button, raise the limit to this:
 * at the 3 V default the push of a finger on the button saturates the drive
 * (seen on the robot, 2026-11-27). */
#define HOSTLESS_V_MAX 6.0f

/* The largest stiction dither `p 7` accepts, mV: it is a square wave of that
 * many volts on both motors whenever a set-off finds the wheels held. */
#define STICK_MAX_MV 1500

/* Flight record in EEPROM: a header (valid marker, why the run ended, sample
 * count) and the samples, oldest first. The marker is cleared before the
 * rest is written and set last, so a save cut short reads as no record. */
#define RECORD_HEADER_ADDR 8U
#define RECORD_SAMPLES_ADDR 16U
#define RECORD_VALID 0xA7
#define RECORD_TAIL 5U /* samples kept after a fall */
/* Control periods per printed sample: 50 a second, or at 9600 (`n 1`) the
 * report pace, since a 52-byte `rec` line 50 times a second is nearly three
 * times what 9600 baud carries. */
#define RECORD_DUMP_TICKS 4U

typedef enum { REC_OFF, REC_ON, REC_TAIL, REC_SAVE } record_state_t;
/* Why a run ended, as printed by `l`. */
typedef enum { END_TIME = 1, END_BATTERY, END_COMMAND, END_FALL, END_SATURATED } run_end_t;

static const tb_limits_t default_limits = {
    .tilt_cutoff = 35.0f * DEG,
    .tilt_rearm = 8.0f * DEG,
    .tilt_switch = 10.0f * DEG,
    .v_max = V_MAX_DEFAULT,
    /* Set as 3 when wheel speeds were read 1.545 times low; this is what the
     * robot actually did, and what every run so far used. */
    .wheel_accel_max = 3.0f * 1.545f,
    .rest_min = TB_REST_MIN,
    .rest_max = TB_REST_MAX,
    .rest_rate = TB_REST_RATE,
    .rest_time = TB_REST_TIME,
    .standup_time = TB_STANDUP_TIME,
    .standup_v_min = TB_STANDUP_V_MIN,
    .standup_clear = TB_STANDUP_CLEAR,
    .standup_clear_vel = TB_STANDUP_CLEAR_VEL,
    .trim_max = TB_TRIM_MAX,
    .capture_time = TB_CAPTURE_TIME,
};

static tb_est_complementary_t est_ctx;
static tb_estimator_t est;
static tb_pid_t pid_ctx;
static tb_controller_t pid;
static const tb_controller_t *const controllers[] = {&pid};
static tb_loop_t loop;

static run_mode_t mode;
static bool imu_ok;
static float test_left, test_right; /* V */
static uint16_t test_ticks;
static uint32_t balance_ticks; /* remaining, when time-limited; 0 = no limit */
static tb_setpoint_t setpoint;
static uint16_t drive_ticks;   /* control periods until the setpoint returns to zero */
static tb_wander_t wander;
static bool wandering;         /* wander sets the setpoint each period */
static tb_follow_t follow;
static bool following;         /* follow sets the setpoint each period; never with wander */
static uint8_t report_ticks = HAL_TICK_HZ / 5U;
static float saved_v_max; /* V: the operator's limit, while a hostless run raised it */
static bool v_max_raised;
static tb_record_t record;
static record_state_t record_state;
static uint8_t record_end;      /* run_end_t */
static uint8_t record_ticks;    /* control periods since the last sample */
static uint8_t record_tail;     /* samples still to take after a fall */
static uint16_t record_saved;   /* bytes of the save written so far */
static bool record_was_armed;
static uint8_t dump_next, dump_count, dump_ticks; /* dump_count 0 when not dumping */
static tb_link_t host_link; /* off at power-up */
static uint32_t lines_rejected; /* since power-up: the report's `le` */
static uint32_t link_baud;  /* read from EEPROM at power-up (`n`) */
static tb_status_event_t status_event; /* latched for the LEDs */
static bool status_was_armed;          /* balancing and armed last period */
static tb_battery_watch_t battery_watch;
static tb_status_pace_t led_pace;
static uint8_t led_level;
static bool led_fixed;   /* `c R G B` */
static uint8_t led_rgb[3];
static tb_button_t button; /* the mode button, released at power-up */
static tb_start_t start;   /* a long press's start, waiting for its blinks */
static tb_mode_t selected_mode; /* read from EEPROM at power-up */
/* A balance run, by the button or the app, whose mode's wander or follow
 * starts by itself once upright (auto_run_step). */
static bool auto_run;
static tb_mode_t auto_mode;
static uint16_t auto_ticks; /* upright periods before its drive starts, else 0 */
static uint16_t app_ticks;  /* left of an app wander or follow, else 0 */
static tb_app_rx_t app_rx;
static bool lying;          /* lying down (`z`, the app's `4`) */
static int8_t trim_saved;   /* the trim in EEPROM, in its quarter degrees */
static tb_lie_t lie;
/* The command line being received. */
static char rx_text[32];
static uint8_t rx_length;

/* Bluetooth module exchange (`k`). Each step is one AT command at one rate.
 * Between steps the firmware returns to the link rate (`n`) to print the
 * reply. */
#define BT_LISTEN_TICKS (3U * HAL_TICK_HZ / 10U) /* 0.3 s for each reply */
#define BT_REPLY_MAX 32U

typedef enum { BT_OFF, BT_SEND, BT_LISTEN, BT_PRINT } bt_state_t;

static const uint32_t bt_rates[] = {9600UL, 19200UL, 38400UL, 57600UL, 115200UL};
#define BT_RATES (sizeof bt_rates / sizeof bt_rates[0])
static bt_state_t bt_state;
static uint8_t bt_code;   /* 0: query; else the AT+BAUD code to set */
static uint8_t bt_step;   /* rate index times commands per rate, plus command */
static uint8_t bt_ticks;  /* control periods left to listen */
static char bt_reply[BT_REPLY_MAX];
static uint8_t bt_reply_len;
static bool bt_reply_cut; /* more arrived than bt_reply holds */

/* ---- Output helpers ------------------------------------------------------ */

static void write_i32(int32_t value)
{
    char digits[12];
    uint8_t i = sizeof digits - 1;
    uint32_t rest = value < 0 ? (uint32_t)(-(value + 1)) + 1U : (uint32_t)value;

    digits[i] = '\0';
    do {
        digits[--i] = (char)('0' + rest % 10U);
        rest /= 10U;
    } while (rest);
    if (value < 0) {
        digits[--i] = '-';
    }
    uart_write(&digits[i]);
}

/* `label` is in program memory. */
static void write_field(const char *label, int32_t value)
{
    uart_write_P(label);
    write_i32(value);
}

/* Non-finite values print as 0; the fault counter shows that they occurred. */
static int32_t scaled(float value, float scale)
{
    return isfinite(value) ? lroundf(value * scale) : 0;
}

/* The report line's `x`: 1 to 5 the wander phase, 6 following, 7 following
 * with nothing in sight, so holding; 0 for neither. The flight record keeps
 * it too, in 3 bits. */
static uint8_t behaviour_phase(void)
{
    if (wandering) {
        return (uint8_t)(wander.phase + 1);
    }
    if (following) {
        return follow.holding ? 7U : 6U;
    }
    return 0U;
}

/* ---- Flight record ------------------------------------------------------ */

static void record_start(void)
{
    /* This run's save would overwrite what a dump is still reading. */
    if (dump_count) {
        dump_count = 0;
        uart_write_P(PSTR("rec cancelled\r\n"));
    }
    tb_record_clear(&record); /* abandons a save still in progress */
    record_state = REC_ON;
    record_ticks = 0;
    record_was_armed = false;
}

static void record_save(void)
{
    record_state = REC_SAVE;
    record_saved = 0;
}

/* The end of a run freezes its record, or after a fall or a saturated
 * drive starts the tail, to show what followed. */
static void record_run_ended(run_end_t why)
{
    if (record_state == REC_ON) {
        record_end = why;
        if (why == END_FALL || why == END_SATURATED) {
            record_state = REC_TAIL;
            record_tail = RECORD_TAIL;
        } else {
            record_save();
        }
    } else if (record_state == REC_TAIL) {
        record_save(); /* the fall is what it records */
    }
}

/* Byte `i` of the save: the header with its marker cleared, the samples,
 * then the marker. Returns false when the save is complete. */
static bool record_save_byte(uint16_t i, uint16_t *addr, uint8_t *value)
{
    const uint16_t bytes = (uint16_t)record.count * sizeof(tb_record_sample_t);

    if (i == 0) {
        *addr = RECORD_HEADER_ADDR;
        *value = 0;
    } else if (i == 1) {
        *addr = RECORD_HEADER_ADDR + 1U;
        *value = record_end;
    } else if (i == 2) {
        *addr = RECORD_HEADER_ADDR + 2U;
        *value = record.count;
    } else if (i < 3U + bytes) {
        const uint16_t k = i - 3U;
        const uint8_t *sample = (const uint8_t *)tb_record_at(&record, (uint8_t)(k / sizeof(tb_record_sample_t)));
        *addr = RECORD_SAMPLES_ADDR + k;
        *value = sample[k % sizeof(tb_record_sample_t)];
    } else if (i == 3U + bytes) {
        *addr = RECORD_HEADER_ADDR;
        *value = RECORD_VALID;
    } else {
        return false;
    }
    return true;
}

/* One control period: sample at TB_RECORD_HZ, notice a fall, or write the
 * next byte of a save when the EEPROM is free, so the loop never waits. */
static void record_step(float left, float right)
{
    switch (record_state) {
    case REC_OFF:
        break;
    case REC_ON:
    case REC_TAIL:
        if (++record_ticks >= HAL_TICK_HZ / TB_RECORD_HZ) {
            record_ticks = 0;
            const tb_record_sample_t s = tb_record_encode(
                &loop.state, 0.5f * (left + right), behaviour_phase(), loop.armed,
                (uint8_t)mode);
            tb_record_push(&record, &s);
            if (record_state == REC_TAIL && --record_tail == 0) {
                record_save();
                break;
            }
        }
        /* A fall while balancing, with the run still going. */
        if (record_state == REC_ON && mode == MODE_BALANCE) {
            if (record_was_armed && !loop.armed) {
                record_run_ended(END_FALL);
            }
            record_was_armed = loop.armed;
        }
        break;
    case REC_SAVE:
        if (eeprom_is_ready()) {
            uint16_t addr;
            uint8_t value;
            if (record_save_byte(record_saved, &addr, &value)) {
                eeprom_write_byte((uint8_t *)addr, value);
                record_saved++;
            } else {
                record_state = REC_OFF;
                uart_write_P(PSTR("record saved\r\n"));
            }
        }
        break;
    }
}

/* Prints the next sample of a dump, every few periods so the transmit buffer
 * never overflows. */
static void dump_step(void)
{
    const uint8_t period = tb_link_report_fits(link_baud, RECORD_DUMP_TICKS)
                               ? RECORD_DUMP_TICKS
                               : TB_LINK_SLOW_MIN_REPORT_TICKS;

    if (dump_count == 0 || ++dump_ticks < period) {
        return;
    }
    dump_ticks = 0;

    tb_record_sample_t s;
    eeprom_read_block(&s, (const void *)(RECORD_SAMPLES_ADDR + (uint16_t)dump_next * sizeof s), sizeof s);
    write_field(PSTR("rec i="), dump_next);
    write_field(PSTR(" t="), tb_record_tilt_cdeg(&s));
    write_field(PSTR(" w="), tb_record_wheel_crad_s(&s));
    write_field(PSTR(" y="), tb_record_yaw_crad_s(&s));
    write_field(PSTR(" u="), tb_record_drive_mv(&s));
    write_field(PSTR(" x="), tb_record_wander(&s));
    write_field(PSTR(" a="), tb_record_armed(&s));
    write_field(PSTR(" M="), tb_record_mode(&s));
    uart_write_P(PSTR("\r\n"));
    if (++dump_next == dump_count) {
        dump_count = 0;
        uart_write_P(PSTR("rec end\r\n"));
    }
}

/* ---- Bluetooth module ---------------------------------------------------- */

static uint8_t bt_commands_per_rate(void)
{
    return bt_code ? 1U : 2U;
}

/* The command of the current step, without its line ending. */
static void bt_command(char out[12])
{
    const uint8_t which = bt_step % bt_commands_per_rate();

    if (bt_code) {
        strcpy_P(out, PSTR("AT+BAUD0"));
        out[7] = (char)('0' + bt_code);
    } else {
        strcpy_P(out, which == 0 ? PSTR("AT+VERSION") : PSTR("AT+BAUD"));
    }
}

static void bt_start(uint8_t code)
{
    bt_code = code;
    bt_step = 0;
    bt_state = BT_SEND;
}

/* A byte received while the exchange runs: kept while listening for a reply,
 * otherwise dropped, since at the wrong rate it is noise. */
static void bt_receive(uint8_t byte)
{
    if (bt_state != BT_LISTEN) {
        return;
    }
    if (bt_reply_len < BT_REPLY_MAX) {
        bt_reply[bt_reply_len++] = (char)byte;
    } else {
        bt_reply_cut = true;
    }
}

static uint8_t hex_digit(uint8_t value)
{
    return value < 10U ? (uint8_t)('0' + value) : (uint8_t)('A' + value - 10U);
}

static void bt_print_reply(void)
{
    if (bt_reply_len == 0) {
        uart_write_P(PSTR("(none)"));
    }
    for (uint8_t i = 0; i < bt_reply_len; i++) {
        const uint8_t c = (uint8_t)bt_reply[i];
        if (c >= 0x20U && c < 0x7FU && c != '\\') {
            uart_put(c);
        } else {
            uart_write_P(PSTR("\\x"));
            uart_put(hex_digit(c >> 4));
            uart_put(hex_digit(c & 0x0FU));
        }
    }
    if (bt_reply_cut) {
        uart_write_P(PSTR("..."));
    }
}

/* One control period of the exchange. Each wait is a state polled once a
 * period, so the loop never blocks: the rate changes only once everything
 * queued at the old one has gone. */
static void bt_step_period(void)
{
    if (bt_state == BT_OFF) {
        return;
    }

    const uint32_t rate = bt_rates[bt_step / bt_commands_per_rate()];
    char command[12];

    switch (bt_state) {
    case BT_OFF:
        break;
    case BT_SEND:
        if (uart_tx_idle()) {
            uart_set_baud(rate);
            bt_command(command);
            uart_write(command);
            uart_write_P(PSTR("\r\n"));
            bt_reply_len = 0;
            bt_reply_cut = false;
            bt_ticks = BT_LISTEN_TICKS;
            bt_state = BT_LISTEN;
        }
        break;
    case BT_LISTEN:
        if (--bt_ticks == 0) {
            bt_state = BT_PRINT;
        }
        break;
    case BT_PRINT:
        if (uart_tx_idle()) {
            uart_set_baud(link_baud);
            bt_command(command);
            write_field(PSTR("bt "), (int32_t)rate);
            uart_write_P(PSTR(" "));
            uart_write(command);
            uart_write_P(PSTR(": "));
            bt_print_reply();
            uart_write_P(PSTR("\r\n"));
            if (++bt_step == BT_RATES * bt_commands_per_rate()) {
                bt_state = BT_OFF;
                uart_write_P(PSTR("bt done\r\n"));
            } else {
                bt_state = BT_SEND;
            }
        }
        break;
    }
}

/* ---- Status LEDs --------------------------------------------------------- */

static void status_raise(tb_status_event_t event)
{
    if (event > status_event) {
        status_event = event;
    }
}

/* The mode running: what drives, else a button or app run's mode, else
 * balance (`b`). */
static tb_mode_t running_mode(void)
{
    if (wandering) {
        return TB_MODE_WANDER;
    }
    if (following) {
        return TB_MODE_FOLLOW;
    }
    return auto_run ? auto_mode : TB_MODE_BALANCE;
}

/* At most once per ultrasonic period, just before its trigger. */
static void leds_step(void)
{
    const tb_status_in_t in = {
        .mode = (uint8_t)mode,
        .armed = tb_loop_upright(&loop),
        .run = running_mode(),
        .selected = selected_mode,
        .backing_up = wandering && (wander.phase == TB_WANDER_BACKUP
                                    || wander.phase == TB_WANDER_BACKUP_SETTLE),
        .battery_low = battery_watch.low,
        .event = status_event,
        .waiting = start.left_ms != 0,
        .blink = tb_start_blink(&start),
        .refused = start.refused,
        .fixed = led_fixed,
        .fixed_rgb = {led_rgb[0], led_rgb[1], led_rgb[2]},
    };
    uint8_t frame[TB_STATUS_BYTES];

    tb_status_frame(&in, led_level, frame);
    if (tb_status_pace(&led_pace, frame)) {
        leds_show(frame, sizeof frame);
    }
}

/* ---- Commands ------------------------------------------------------------ */

/* A run with no host raises the voltage limit to HOSTLESS_V_MAX; stop() puts
 * back the limit the operator had set. Raising twice keeps the first saved
 * value, and a `v` command during the run keeps the new one. */
static void raise_v_max(void)
{
    if (!v_max_raised) {
        saved_v_max = loop.limits.v_max;
        v_max_raised = true;
    }
    loop.limits.v_max = HOSTLESS_V_MAX;
}

static void restore_v_max(void)
{
    if (v_max_raised) {
        loop.limits.v_max = saved_v_max;
        v_max_raised = false;
    }
}

/* Keeps the trim (`t`) in EEPROM. Writing blocks for a few ms, so only with
 * the motors off. */
static void save_trim(void)
{
    const uint8_t byte = tb_trim_byte(loop.limits.trim);

    eeprom_update_byte(TRIM_ADDR, byte);
    trim_saved = (int8_t)~byte;
}

static void stop(run_end_t why)
{
    restore_v_max();
    record_run_ended(why);
    loop.capture = false; /* idle: nothing captures */
    mode = MODE_IDLE;
    motor_enable(false);
    setpoint = (tb_setpoint_t){0};
    drive_ticks = 0;
    wandering = false;
    following = false;
    auto_run = false;
    app_ticks = 0;
    lying = false;
    /* The motors are off by now. Only a run still armed at the end keeps
     * its trim: one that fell or saturated does not, and the next run starts
     * from the saved one (start_balance). With none saved it is not
     * kept either, as it may be a stand's lean. */
    if (loop.armed && why != END_SATURATED && tb_trim_save(trim_saved, loop.limits.trim)) {
        save_trim();
    }
}

/* Ends a drive, a wander, a follow or a motor test, printing `why` and
 * `, driving stopped`. Balancing goes on, since a robot left to fall is worse
 * than one standing still, and so does a lie-down, which ends by itself. */
static void end_driving(const char *why)
{
    if (mode == MODE_TEST) {
        mode = MODE_IDLE;
    }
    setpoint = (tb_setpoint_t){0};
    drive_ticks = 0;
    wandering = false;
    following = false;
    auto_run = false;
    app_ticks = 0;
    uart_write_P(why);
    uart_write_P(PSTR(", driving stopped\r\n"));
}

/* The host that turned on the link watchdog has gone quiet. */
static void link_lost(void)
{
    status_raise(TB_EVENT_LINK_LOST);
    end_driving(PSTR("link lost"));
}

/* Mixes the time with the gyro's noise bits, which differ from one start to
 * the next. */
static uint32_t random_seed(const tb_sensors_t *sensors)
{
    uint32_t pitch, yaw;

    memcpy(&pitch, &sensors->gyro_pitch, sizeof pitch);
    memcpy(&yaw, &sensors->gyro_yaw, sizeof yaw);
    return (tick_now() << 14) ^ pitch ^ (yaw << 7) ^ (yaw >> 9);
}

static bool battery_ok(const tb_sensors_t *sensors)
{
    return sensors->vbat >= BATTERY_MIN;
}

/* Balance mode from a clean estimator and controller, disarmed; `seconds` 0
 * means no time limit. The caller checks the IMU and battery. */
static void start_balance(uint32_t seconds)
{
    const tb_limits_t limits = loop.limits;
    /* A `b` while balancing goes on from where it is, as before. */
    const bool balancing = mode == MODE_BALANCE && loop.armed;

    balance_ticks = seconds * HAL_TICK_HZ;
    tb_loop_init(&loop, &est, controllers, 1, &limits);
    if (!balancing) {
        /* Arms where it is held still, taking the trim, or stands up, told
         * apart by the saved trim: not one a run that fell or
         * saturated left, stopped or not. */
        loop.capture = true;
        loop.limits.trim = tb_trim_from_byte((uint8_t)~(uint8_t)trim_saved);
    }
    setpoint = (tb_setpoint_t){0};
    drive_ticks = 0;
    lying = false;
    mode = MODE_BALANCE;
    record_start();
}

/* The caller checks the robot is balancing and armed. */
static void start_wander(const tb_sensors_t *sensors)
{
    tb_wander_init(&wander, random_seed(sensors));
    drive_ticks = 0;
    wandering = true;
}

/* `target_range` in m, 0 for the default. The caller checks the robot is
 * balancing and armed. */
static void start_follow(float target_range)
{
    tb_follow_init(&follow, target_range, &loop.state);
    drive_ticks = 0;
    following = true;
}

/* What every command line but `h` does first: it answers whatever the LEDs
 * said, and ends a wander, a follow or a button or app run's mode, leaving a
 * plain balance. A lie-down still settling ends too; once it has started to
 * tip it goes on to the stand. */
static void operator_acted(void)
{
    status_event = TB_EVENT_NONE;
    auto_run = false;
    app_ticks = 0;
    start.left_ms = 0; /* a button start still blinking */
    if (lying && lie.phase == TB_LIE_SETTLE) {
        lying = false;
    }
    if (wandering || following) {
        wandering = false;
        following = false;
        setpoint = (tb_setpoint_t){0};
    }
}

/* What `d`, `x`, `f` and the app's joystick, wander and follow need:
 * balancing upright, and not lying down. Called after operator_acted, which
 * ends a lie-down still settling, so only one already tipping refuses them:
 * the stop at its end would cancel them. */
static bool can_drive(void)
{
    return mode == MODE_BALANCE && tb_loop_upright(&loop) && !lying;
}

/* Lie down on the back stand (`z`, the app's `4`; core/app.h): balancing
 * upright, it settles, tips back and brakes, then stops with `lay down`.
 * Balancing but not upright (not yet armed, fallen or standing up), the
 * motors just stop, which leaves it on or by its stand. Returns the reply. */
static const char *lie_down(void)
{
    if (mode != MODE_BALANCE) {
        return PSTR("err z");
    }
    operator_acted(); /* a lie-down already tipping goes on */
    if (lying) {
        return PSTR("ok");
    }
    setpoint = (tb_setpoint_t){0};
    drive_ticks = 0;
    if (!tb_loop_upright(&loop)) {
        stop(END_COMMAND);
        return PSTR("stopped");
    }
    tb_lie_init(&lie);
    lying = true;
    return PSTR("ok");
}

static void handle_line(const tb_line_t *line, const tb_sensors_t *sensors)
{
    int32_t arg[TB_LINE_ARGS];
    const int8_t count = line->count;
    const char *reply = PSTR("ok"); /* in flash */

    if (line->name == 'h' && count == 0) {
        return; /* heartbeat: it has fed the watchdog, and that is all */
    }
    memcpy(arg, line->arg, sizeof arg); /* `d` fills in its default time */
    operator_acted(); /* `x` and `f` then start a fresh one */

    switch (line->name) {
    case 'b':
        if (!imu_ok) {
            reply = PSTR("err imu");
        } else if (!battery_ok(sensors)) {
            reply = PSTR("err battery");
        } else if (count < 0 || count > 1 || (count == 1 && (arg[0] <= 0 || arg[0] > 600))) {
            reply = PSTR("err b");
        } else {
            /* No argument leaves arg[0] at zero: no time limit. */
            start_balance((uint32_t)arg[0]);
        }
        break;
    case 'd':
        if (count == 2) {
            arg[2] = DRIVE_DEFAULT_MS;
        }
        if (!can_drive() || count < 2
            || labs(arg[0]) > DRIVE_MAX_MM_S || labs(arg[1]) > DRIVE_MAX_MRAD_S
            || arg[2] < TEST_MIN_MS || arg[2] > DRIVE_MAX_MS) {
            reply = PSTR("err d");
        } else {
            setpoint.wheel_vel = (float)arg[0] * 0.001f / (float)TB_WHEEL_RADIUS;
            setpoint.yaw_rate = (float)arg[1] * 0.001f;
            drive_ticks = (uint16_t)(arg[2] * (int32_t)HAL_TICK_HZ / 1000);
        }
        break;
    case 'x':
        if (!can_drive() || count != 0) {
            reply = PSTR("err x");
        } else {
            start_wander(sensors);
        }
        break;
    case 'f':
        /* No argument leaves arg[0] at zero: the default range. */
        if (!can_drive() || count < 0 || count > 1
            || (count == 1 && (arg[0] < FOLLOW_MIN_MM || arg[0] > FOLLOW_MAX_MM))) {
            reply = PSTR("err f");
        } else {
            start_follow((float)arg[0] * 0.001f);
        }
        break;
    case 'l':
        if (mode != MODE_IDLE || record_state == REC_SAVE || count != 0) {
            reply = PSTR("err l");
        } else if (eeprom_read_byte((const uint8_t *)RECORD_HEADER_ADDR) != RECORD_VALID) {
            reply = PSTR("rec none");
        } else {
            const uint8_t n = eeprom_read_byte((const uint8_t *)(RECORD_HEADER_ADDR + 2U));
            write_field(PSTR("rec end="), eeprom_read_byte((const uint8_t *)(RECORD_HEADER_ADDR + 1U)));
            write_field(PSTR(" n="), n);
            write_field(PSTR(" hz="), TB_RECORD_HZ);
            uart_write_P(PSTR("\r\n"));
            dump_next = 0;
            dump_ticks = 0;
            dump_count = n <= TB_RECORD_LEN ? n : 0;
            reply = n ? PSTR("ok") : PSTR("rec end");
        }
        break;
    case 'n':
        if (mode != MODE_IDLE || count != 1 || (arg[0] != 0 && arg[0] != 1)) {
            reply = PSTR("err n");
        } else {
            eeprom_update_byte(LINK_RATE_ADDR, tb_link_rate_byte(arg[0] == 1));
        }
        break;
    case 'a':
        if (count != 1 || arg[0] < 500 || arg[0] > 20000) {
            reply = PSTR("err a");
        } else {
            loop.limits.wheel_accel_max = (float)arg[0] * 0.001f;
        }
        break;
    case 'm':
        if (mode == MODE_BALANCE || count != 3
            || arg[2] < TEST_MIN_MS || arg[2] > TEST_MAX_MS) {
            reply = PSTR("err m");
        } else if (!battery_ok(sensors)) {
            reply = PSTR("err battery");
        } else {
            test_left = (float)arg[0] * 0.001f;
            test_right = (float)arg[1] * 0.001f;
            test_ticks = (uint16_t)(arg[2] * (int32_t)HAL_TICK_HZ / 1000);
            mode = MODE_TEST;
        }
        break;
    case 'g':
        if (mode != MODE_IDLE || count != 0) {
            reply = PSTR("err g");
        } else {
            sensors_calibrate();
        }
        break;
    case 'v':
        if (count != 1 || arg[0] <= 0 || arg[0] > 12000) {
            reply = PSTR("err v");
        } else {
            loop.limits.v_max = (float)arg[0] * 0.001f;
            v_max_raised = false; /* the operator's limit now, kept after the run */
        }
        break;
    case 'p':
        if (count != 2 || arg[0] < 0 || arg[0] >= pid.param_count
            || (arg[0] == TB_PID_V_STICK && arg[1] > STICK_MAX_MV)) {
            reply = PSTR("err p");
        } else {
            pid.params[arg[0]] = (float)arg[1] * 0.001f;
        }
        break;
    case 'r':
        if (count != 1 || arg[0] < 4 || arg[0] > 200
            || !tb_link_report_fits(link_baud, (uint16_t)arg[0])) {
            reply = PSTR("err r");
        } else {
            report_ticks = (uint8_t)arg[0];
        }
        break;
    case 'k':
        /* Anything else printing meanwhile would go out at the wrong rate. */
        if (mode != MODE_IDLE || record_state != REC_OFF || dump_count
            || sensors_calibration() == CAL_BUSY || count < 0 || count > 1
            || (count == 1 && (arg[0] < 1 || arg[0] > 5))) {
            reply = PSTR("err k");
        } else {
            bt_start((uint8_t)arg[0]);
        }
        break;
    case 'h':
        if (count != 1 || (arg[0] != 0 && (arg[0] < LINK_MIN_MS || arg[0] > LINK_MAX_MS))) {
            reply = PSTR("err h");
        } else {
            tb_link_init(&host_link, (uint16_t)(arg[0] * (int32_t)HAL_TICK_HZ / 1000));
        }
        break;
    case 'c':
        if (count == 0) {
            led_fixed = false;
        } else if (count == 1 && arg[0] >= 0 && arg[0] < (int32_t)TB_STATUS_LEVELS) {
            led_level = (uint8_t)arg[0];
            eeprom_update_byte(LED_LEVEL_ADDR, led_level);
        } else if (count == 3 && arg[0] >= 0 && arg[0] <= 255 && arg[1] >= 0
                   && arg[1] <= 255 && arg[2] >= 0 && arg[2] <= 255) {
            led_fixed = true;
            for (uint8_t i = 0; i < 3U; i++) {
                led_rgb[i] = (uint8_t)arg[i];
            }
        } else {
            reply = PSTR("err c");
        }
        break;
    case 'z':
        reply = count == 0 ? lie_down() : PSTR("err z");
        break;
    case 't':
        if (mode != MODE_IDLE || count != 1 || labs(arg[0]) > 30) {
            reply = PSTR("err t");
        } else {
            loop.limits.trim = (float)arg[0] * DEG;
            save_trim();
        }
        break;
    case 'w':
        /* Bench test: with the motors driven, the watchdog should reset the
         * processor within 60 ms and the wheels should go free. */
        for (;;) {
        }
    default:
        stop(END_COMMAND);
        reply = PSTR("stopped");
        break;
    }
    uart_write_P(reply);
    uart_write_P(PSTR("\r\n"));
}

static void app_command(char byte, const tb_sensors_t *sensors);

/* Collects received bytes into lines. Over-long lines are discarded whole,
 * and lines that fail their checksum (core/line.h) are answered `err sum`;
 * both count as rejected, and change nothing else: they neither run, nor
 * feed the link watchdog, nor clear its LED state. While the Bluetooth
 * module exchange runs, every byte goes to it instead, and a partly received
 * line is dropped. A lone byte from the phone app is its command
 * (app_step). */
static void poll_commands(const tb_sensors_t *sensors)
{
    int16_t byte;

    while ((byte = uart_get()) >= 0) {
        if (bt_state != BT_OFF) {
            bt_receive((uint8_t)byte);
            rx_length = 0;
            tb_app_rx_line(&app_rx);
        } else if (byte == '\r' || byte == '\n') {
            tb_app_rx_line(&app_rx);
            if (rx_length >= sizeof rx_text) {
                lines_rejected++;
            } else if (rx_length > 0) {
                rx_text[rx_length] = '\0';
                /* Checksums are required while the watchdog is on (`h MS`). */
                if (!tb_line_check(rx_text, host_link.timeout != 0)) {
                    lines_rejected++;
                    uart_write_P(PSTR("err sum\r\n"));
                } else {
                    tb_line_t line;

                    tb_line_parse(rx_text, &line);
                    tb_link_heard(&host_link);
                    if (status_event == TB_EVENT_LINK_LOST) {
                        status_event = TB_EVENT_NONE;
                    }
                    handle_line(&line, sensors);
                }
            }
            rx_length = 0;
        } else {
            /* A lone byte may be the phone app's (core/app.h), but only
             * while the watchdog is off. */
            const char app = tb_app_rx_byte(&app_rx, (char)byte, rx_length == 0,
                                            host_link.timeout != 0);
            if (app) {
                app_command(app, sensors);
            } else if (rx_length < sizeof rx_text) {
                rx_text[rx_length++] = (char)byte;
            }
        }
    }
}

/* One control period: a lone app byte that has waited out TB_APP_QUIET_MS
 * is the app's, and leaves the line. */
static void app_step(const tb_sensors_t *sensors)
{
    const char app = tb_app_rx_step(&app_rx, 1000U / HAL_TICK_HZ);

    if (app) {
        rx_length = 0;
        app_command(app, sensors);
    }
}

/* ---- Mode button ----------------------------------------------------------- */

/* Prints `what` and the name of `m`, ending the line. */
static void write_mode(const char *what, tb_mode_t m)
{
    uart_write_P(what);
    uart_write_P(m == TB_MODE_WANDER   ? PSTR("wander\r\n")
                 : m == TB_MODE_FOLLOW ? PSTR("follow\r\n")
                                       : PSTR("balance\r\n"));
}

/* True, with the reason printed after `who`, when the IMU or battery
 * refuses a run. */
static bool start_refused(const tb_sensors_t *sensors, const char *who)
{
    const char *refused = !imu_ok                ? PSTR("err imu\r\n")
                          : !battery_ok(sensors) ? PSTR("err battery\r\n")
                                                 : NULL;

    if (refused) {
        uart_write_P(who);
        uart_write_P(refused);
    }
    return refused != NULL;
}

/* A balance run at HOSTLESS_V_MAX with no time limit, as `b`. */
static void hostless_run(void)
{
    raise_v_max();
    start_balance(0);
}

/* hostless_run for the app; false when start_refused. */
static bool hostless_balance(const tb_sensors_t *sensors, const char *who)
{
    if (start_refused(sensors, who)) {
        return false;
    }
    hostless_run();
    return true;
}

/* The press map (core/button.h). Running is a balance run or a motor test.
 * A motor test is not one of the modes, so any press ends it. A switch ends
 * a wander or a follow at once and carries the run on as a button run:
 * auto_run_step starts the new mode's drive. */
static void button_press(tb_button_event_t event, const tb_sensors_t *sensors)
{
    const tb_mode_t was = selected_mode;
    tb_press_t press;

    /* A motor test is not a mode, nor is a start still blinking; a refused
     * one's red blinks change nothing. */
    if ((mode == MODE_TEST || (start.left_ms && !start.refused)) && event != TB_BUTTON_NONE) {
        press = TB_PRESS_STOP;
    } else {
        press = tb_button_press(event, mode != MODE_IDLE, running_mode(), &selected_mode);
    }

    if (press == TB_PRESS_NOTHING) {
        return;
    }
    status_event = TB_EVENT_NONE; /* like a command line */
    switch (press) {
    case TB_PRESS_SELECT:
        write_mode(PSTR("button: mode "), selected_mode);
        break;
    case TB_PRESS_SWITCH:
        /* Only from a balance run, a motor test being a stop. The limit
         * stays as it was: raised for a button run, the operator's for `b`,
         * `x` or `f`. */
        operator_acted(); /* ends a wander, a follow or a lie-down settling */
        setpoint = (tb_setpoint_t){0};
        drive_ticks = 0;
        auto_run = true;
        auto_mode = selected_mode;
        auto_ticks = 0; /* a fresh settle, even between two drives not yet started */
        write_mode(PSTR("button: switch "), selected_mode);
        break;
    case TB_PRESS_START:
        /* The run starts once the white blinks end (button_step); a
         * refused one blinks red and starts nothing. */
        if (tb_start_press(&start, start_refused(sensors, PSTR("button: ")))) {
            write_mode(PSTR("button: start "), selected_mode);
        }
        break;
    case TB_PRESS_STOP:
        start.left_ms = 0;
        if (mode != MODE_IDLE) {
            stop(END_COMMAND);
        }
        uart_write_P(PSTR("button: stop\r\n"));
        break;
    case TB_PRESS_NOTHING:
        break;
    }
    if (selected_mode != was) {
        eeprom_update_byte(MODE_ADDR, (uint8_t)selected_mode);
    }
}

/* One control period. Presses are ignored during the Bluetooth module
 * exchange (`k`), whose rate anything printed would go out at; a start
 * waiting for its blinks cannot be under way then, the `k` line having
 * stopped it. */
static void button_step(const tb_sensors_t *sensors)
{
    const tb_button_event_t event = tb_button_step(&button, button_down(), 1000U / HAL_TICK_HZ);

    if (bt_state == BT_OFF) {
        button_press(event, sensors);
    }
    /* Checked at the press; a battery low since then stops the run at once. */
    if (tb_start_step(&start, 1000U / HAL_TICK_HZ)) {
        hostless_run();
        auto_run = true;
        auto_mode = selected_mode;
    }
}

/* One control period of a button or app run: a wander or a follow starts
 * once the robot has been upright for AUTO_DRIVE_TICKS with neither running,
 * so after a switch, after standing up or being held upright, and after
 * being set upright from a fall, which ends either. An app run's ends after
 * APP_RUN_TICKS. */
static void auto_run_step(const tb_sensors_t *sensors)
{
    const char *who = app_ticks ? PSTR("app: ") : PSTR("button: ");

    if (app_ticks && --app_ticks == 0) {
        end_driving(PSTR("app: time limit"));
    }
    if (!auto_run || mode != MODE_BALANCE || auto_mode == TB_MODE_BALANCE
        || !tb_loop_upright(&loop) || wandering || following) {
        auto_ticks = 0;
        return;
    }
    if (++auto_ticks < AUTO_DRIVE_TICKS) {
        return;
    }
    auto_ticks = 0;
    uart_write_P(who);
    if (auto_mode == TB_MODE_WANDER) {
        start_wander(sensors);
        uart_write_P(PSTR("wandering\r\n"));
    } else {
        start_follow(0.0f);
        uart_write_P(PSTR("following\r\n"));
    }
}

/* ---- Phone app ------------------------------------------------------------- */

/* The app's wander, follow and stand-up buttons: from idle, or a motor test,
 * a balance run at HOSTLESS_V_MAX, as the mode button's, which arms once held
 * still at the saved trim or stands up from a stand (with no trim saved,
 * arms once held still within 30 deg, on a stand too). Then a wander or a follow starts at once
 * if the robot is upright, else once upright for AUTO_DRIVE_TICKS, and again
 * after a fall, as a button run's does, and ends after APP_RUN_TICKS. Already
 * balancing, it keeps the run's voltage limit. */
static void app_start(tb_mode_t m, const tb_sensors_t *sensors)
{
    operator_acted();
    if (lying) {
        return; /* tipping onto the stand, which a drive cannot follow */
    }
    if (mode != MODE_BALANCE && !hostless_balance(sensors, PSTR("app: "))) {
        return;
    }
    auto_run = true;
    auto_mode = m;
    auto_ticks = 0;
    if (m != TB_MODE_BALANCE) {
        app_ticks = APP_RUN_TICKS;
        if (tb_loop_upright(&loop)) {
            auto_ticks = AUTO_DRIVE_TICKS - 1U; /* auto_run_step starts it this period */
        }
    }
    write_mode(PSTR("app: start "), m);
}

/* One of the app's bytes (core/app.h). Nothing is printed but the starts. */
static void app_command(char byte, const tb_sensors_t *sensors)
{
    float speed, turn;

    switch (tb_app_action(byte)) {
    case TB_APP_DRIVE:
        /* As a `d` line for its default time: the dead-man limit covers a
         * lost release. Like a refused `d`, it still ends a wander, a
         * follow, a button or app run's mode and a lie-down settling. */
        operator_acted();
        if (can_drive()) {
            tb_app_drive(byte, &speed, &turn);
            setpoint.wheel_vel = speed / (float)TB_WHEEL_RADIUS;
            setpoint.yaw_rate = turn;
            drive_ticks = (uint16_t)(DRIVE_DEFAULT_MS * (int32_t)HAL_TICK_HZ / 1000);
        }
        break;
    case TB_APP_RELEASE:
        /* Ends the joystick's drive only: a wander or a follow goes on. */
        if (!wandering && !following) {
            setpoint = (tb_setpoint_t){0};
            drive_ticks = 0;
        }
        break;
    case TB_APP_FOLLOW:
        app_start(TB_MODE_FOLLOW, sensors);
        break;
    case TB_APP_WANDER:
        app_start(TB_MODE_WANDER, sensors);
        break;
    case TB_APP_BALANCE:
        app_start(TB_MODE_BALANCE, sensors);
        break;
    case TB_APP_LIE:
        /* Stops a button start still blinking: idle, lie_down returns
         * before its operator_acted. */
        start.left_ms = 0;
        (void)lie_down();
        break;
    case TB_APP_LEDS:
        led_level = tb_app_led_level(byte, led_level);
        eeprom_update_byte(LED_LEVEL_ADDR, led_level);
        break;
    case TB_APP_NONE:
    case TB_APP_IGNORE:
        break;
    }
}

/* ---- Main loop ------------------------------------------------------------ */

static int16_t to_duty(float volts, float vbat)
{
    return (int16_t)lroundf(volts / vbat * (float)MOTOR_DUTY_MAX);
}

int main(void)
{
    /* A watchdog left running by a reset would otherwise reset us again. */
    MCUSR = 0;
    wdt_disable();

    motor_init();
    leds_init();
    led_level = eeprom_read_byte(LED_LEVEL_ADDR);
    if (led_level >= TB_STATUS_LEVELS) {
        led_level = TB_STATUS_LEVEL_DEFAULT;
    }
    link_baud = tb_link_baud(eeprom_read_byte(LINK_RATE_ADDR));
    selected_mode = tb_mode_from_byte(eeprom_read_byte(MODE_ADDR));
    uart_init(link_baud);
    tick_init();
    encoder_init();
    battery_init();
    sensors_init();
    ultrasonic_init(); /* after encoder_init: see hal.h */
    ir_init();
    button_init();
    sei();

    uint8_t who_am_i = 0;
    imu_ok = imu_init(&who_am_i);

    tb_est_complementary_init(&est_ctx, &est);
    tb_pid_init(&pid_ctx, &pid, "pid");
    tb_loop_init(&loop, &est, controllers, 1, &default_limits);
    loop.limits.trim = tb_trim_from_byte(eeprom_read_byte(TRIM_ADDR));
    /* From the trim, not the byte: a byte beyond TB_TRIM_MAX reads as none
     * saved, and so must count as none for tb_trim_save. */
    trim_saved = (int8_t)~tb_trim_byte(loop.limits.trim);

    uart_write_P(PSTR("\r\ntumbller imu="));
    uart_write_P(imu_ok ? PSTR("ok") : PSTR("FAILED"));
    write_field(PSTR(" link="), (int32_t)link_baud);
    uart_write_P(PSTR("\r\n"));

    tb_sensors_t sensors = {0};
    tb_command_t command = {0};
    float applied_left = 0.0f, applied_right = 0.0f; /* V, over the last period */
    uint32_t imu_errors = 0, overruns = 0;
    uint16_t slowest_loop = 0; /* us */
    uint8_t until_report = report_ticks;
    cal_status_t cal_seen = CAL_IDLE;

    battery_millivolts(); /* start the first conversion */
    tick_take();          /* discard the ticks that passed during start-up */

    /* From here a stalled loop resets the processor, which floats the
     * standby pin and so releases the motors. */
    wdt_enable(WDTO_60MS);

    for (;;) {
        wdt_reset();
        poll_commands(&sensors);

        const uint8_t elapsed = tick_take();
        if (elapsed == 0) {
            continue;
        }
        overruns += elapsed - 1U;

        /* The module exchange ignores lines, and runs only while idle. */
        if (bt_state == BT_OFF && tb_link_step(&host_link)) {
            link_lost();
        }

        if (!sensors_read(applied_left, applied_right, &sensors)) {
            imu_errors++;
        }
        const tb_command_t applied = {applied_left, applied_right};
        const float range = (float)ultrasonic_mm() * 0.001f; /* m */
        const uint8_t ir = ir_seen();
        if (wandering
            && tb_wander_step(&wander, &loop.state, &loop.target, &applied, range, ir,
                              CONTROL_DT, &setpoint)) {
            tb_loop_restart(&loop);
            uart_write_P(PSTR("wander: back-up stuck\r\n"));
        }
        if (following) {
            tb_follow_step(&follow, &loop.state, range, ir, CONTROL_DT, &setpoint);
        }
        button_step(&sensors); /* like a command line, before the loop runs */
        if (bt_state == BT_OFF) {
            app_step(&sensors);
        }
        const bool was_standing = loop.standup > 0.0f;
        loop.track = mode == MODE_BALANCE && !drive_ticks && !wandering && !following && !lying;
        tb_loop_step(&loop, &sensors, &setpoint, CONTROL_DT, &command);
        if (mode == MODE_BALANCE && was_standing != (loop.standup > 0.0f)) {
            uart_write_P(!was_standing ? PSTR("standing up\r\n")
                         : loop.armed  ? PSTR("stood up\r\n")
                                       : PSTR("stand-up failed\r\n"));
        }
        /* Disarmed while balancing is a fall; armed again, set upright. */
        if (mode == MODE_BALANCE && loop.armed && status_event == TB_EVENT_FALLEN) {
            status_event = TB_EVENT_NONE;
        } else if (mode == MODE_BALANCE && status_was_armed && !loop.armed) {
            status_raise(TB_EVENT_FALLEN);
        }
        status_was_armed = mode == MODE_BALANCE && loop.armed;
        tb_battery_watch_step(&battery_watch, sensors.vbat, CONTROL_DT);
        /* A drive command lasts only as long as it says: this period was
         * still driven. A fall cancels it or a wander, so the robot does not
         * resume either when set upright again. */
        if ((drive_ticks && --drive_ticks == 0) || !loop.armed) {
            setpoint = (tb_setpoint_t){0};
            drive_ticks = 0;
            wandering = wandering && loop.armed;
            following = following && loop.armed;
            lying = lying && loop.armed; /* fell: an ordinary fall */
        }
        /* A lie-down settles under the balance loop's command, then tips and
         * brakes with its own (core/app.h). */
        tb_command_t lie_command = command;
        const bool lay_down = lying && !tb_lie_step(&lie, &loop.state, &command, CONTROL_DT, &lie_command);

        float left = 0.0f, right = 0.0f;
        bool drive = false;

        if (mode != MODE_IDLE && !battery_ok(&sensors)) {
            stop(END_BATTERY);
            status_raise(TB_EVENT_STOPPED);
            uart_write_P(PSTR("battery low, stopped\r\n"));
        } else if (mode == MODE_TEST) {
            left = test_left;
            right = test_right;
            drive = true;
            if (--test_ticks == 0) {
                mode = MODE_IDLE; /* this last period is still driven */
            }
        } else if (mode == MODE_BALANCE && balance_ticks && --balance_ticks == 0) {
            stop(END_TIME);
            uart_write_P(PSTR("time limit, stopped\r\n"));
        } else if (lay_down) {
            stop(END_COMMAND);
            uart_write_P(PSTR("lay down\r\n"));
        } else if (lying && lie.phase != TB_LIE_SETTLE) {
            /* Tipping, the balance loop's drive is at its limit: not a fault. */
            left = lie_command.left;
            right = lie_command.right;
            drive = true;
        } else if (mode == MODE_BALANCE && loop.saturated >= SATURATION_STOP_S) {
            stop(END_SATURATED);
            status_raise(TB_EVENT_STOPPED);
            uart_write_P(PSTR("drive saturated, stopped\r\n"));
        } else if (mode == MODE_BALANCE && loop.armed) {
            left = command.left;
            right = command.right;
            drive = true;
        }
        auto_run_step(&sensors);

        if (drive) {
            /* The voltage limit holds for every path that drives the motors. */
            const float limit = loop.limits.v_max;

            left = tb_clampf(left, -limit, limit);
            right = tb_clampf(right, -limit, limit);

            const int16_t duty_left = to_duty(left, sensors.vbat);
            const int16_t duty_right = to_duty(right, sensors.vbat);

            motor_set(duty_left, duty_right);
            motor_enable(true);
            applied_left = left;
            applied_right = right;
        } else {
            motor_enable(false);
            applied_left = applied_right = 0.0f;
        }

        if (ultrasonic_quiet()) {
            leds_step(); /* before the trigger, so no echo is under way */
        }
        ultrasonic_poll();
        record_step(applied_left, applied_right);
        dump_step();
        bt_step_period();

        const cal_status_t cal = sensors_calibration();
        if (cal != cal_seen) {
            cal_seen = cal;
            if (cal == CAL_DONE) {
                uart_write_P(PSTR("gyro offsets updated\r\n"));
            } else if (cal == CAL_MOVED) {
                uart_write_P(PSTR("gyro offsets kept: robot moved\r\n"));
            }
        }

        const uint16_t taken = tick_period_us();
        if (taken > slowest_loop) {
            slowest_loop = taken;
        }

        /* No reports during the module exchange: they would go out at its
         * rate, and to the module as commands. */
        if (bt_state == BT_OFF && --until_report == 0) {
            until_report = report_ticks;
            write_field(PSTR("M="), mode);
            write_field(PSTR(" a="), loop.armed);
            write_field(PSTR(" t="), scaled(loop.state.tilt, 100.0f / DEG));
            write_field(PSTR(" t0="), scaled(loop.limits.trim, 100.0f / DEG));
            write_field(PSTR(" w="), scaled(loop.state.wheel_vel, 100.0f));
            write_field(PSTR(" s="), scaled(loop.target.wheel_vel, 100.0f));
            write_field(PSTR(" y="), scaled(loop.state.yaw_rate, 100.0f));
            write_field(PSTR(" u="), scaled(left, 1000.0f));
            write_field(PSTR(","), scaled(right, 1000.0f));
            write_field(PSTR(" p="), scaled(sensors.enc_left, 1000.0f));
            write_field(PSTR(","), scaled(sensors.enc_right, 1000.0f));
            write_field(PSTR(" b="), scaled(sensors.vbat, 1000.0f));
            write_field(PSTR(" f="), loop.faults);
            write_field(PSTR(" e="), (int32_t)imu_errors);
            write_field(PSTR(" us="), slowest_loop);
            write_field(PSTR(" o="), (int32_t)overruns);
            write_field(PSTR(" x="), behaviour_phase());
            write_field(PSTR(" d="), ultrasonic_mm());
            uint8_t ir_left, ir_right;
            ir_hits(&ir_left, &ir_right);
            write_field(PSTR(" ir="), ir_left);
            write_field(PSTR(","), ir_right);
            write_field(PSTR(" le="), (int32_t)lines_rejected);
            uart_write_P(PSTR("\r\n"));
            slowest_loop = 0;
        }
    }
}
