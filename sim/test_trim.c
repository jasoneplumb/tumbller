/*
 * Balance trim (core/control.h): a run started with the robot held
 * still captures the tilt read there as the trim, and every angle is then
 * measured from it; balancing steadily refines it. The plant's centre of
 * mass is put off the body's axis (sim/plant.h, `com_offset`), as a stand
 * clipped on the back puts it, and each check runs with no offset and with
 * one of 20 degrees: it arms, balances, wanders, stands up and falls the
 * same way about each.
 */
#include <math.h>
#include <stdio.h>

#include "../core/app.h"
#include "../core/wander.h"
#include "rig.h"

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            failures++;                                                      \
        }                                                                    \
    } while (0)

static const double offsets[] = {0.0, 20.0};
/* Where a robot picked up was lying, deg: on its front, beyond any stand. */
#define LYING 80.0
#define OFFSETS (sizeof offsets / sizeof offsets[0])

/* The firmware's limits (fw/main.c) at a 6 V limit, as a button or app run
 * has, with the run just started: `capture` set. */
static void trim_rig(rig_t *rig, double offset_deg, double tilt0_deg, double trim_deg)
{
    rig_init(rig, tilt0_deg);
    rig->plant.p.com_offset = offset_deg * DEG;
    tb_limits_t *lim = &rig->loop.limits;
    lim->tilt_rearm = (float)(8.0 * DEG);
    lim->v_max = 6.0f;
    lim->rest_min = TB_REST_MIN;
    lim->rest_max = TB_REST_MAX;
    lim->rest_rate = TB_REST_RATE;
    lim->rest_time = TB_REST_TIME;
    lim->standup_time = TB_STANDUP_TIME;
    lim->standup_v_min = TB_STANDUP_V_MIN;
    lim->standup_clear = TB_STANDUP_CLEAR;
    lim->standup_clear_vel = TB_STANDUP_CLEAR_VEL;
    lim->trim = (float)(trim_deg * DEG);
    lim->trim_max = TB_TRIM_MAX;
    lim->capture_time = TB_CAPTURE_TIME;
    rig->loop.capture = true;
    rig_step(rig, 0.0, 0.0); /* the run starts where it lies */
}

/* One period as the firmware runs it while balancing: the trim tracks
 * while nothing drives. */
static void balance_step(rig_t *rig, double speed, double yaw_rate)
{
    rig->loop.track = speed == 0.0 && yaw_rate == 0.0;
    rig_step(rig, speed, yaw_rate);
}

/* A hand moves the body from where it is to `tilt_deg` at 1.5 rad/s, then
 * holds it there, swaying it at `sway` rad/s (the sign flipping every
 * 0.2 s), until the loop arms or `seconds` pass. Returns when it armed, s
 * from when the body got there, or a negative value. */
static double hold(rig_t *rig, double tilt_deg, double sway, double seconds)
{
    const double target = tilt_deg * DEG;
    const double step = 1.5 * CONTROL_DT;

    while (fabs(rig->plant.s.theta - target) > step && !rig->loop.armed) {
        const double dir = rig->plant.s.theta < target ? 1.0 : -1.0;
        rig->plant.s.theta_dot = dir * 1.5; /* the plant moves it */
        rig->plant.s.x_dot = 0.0;
        balance_step(rig, 0.0, 0.0);
    }
    const double start = rig->t;
    while (rig->t - start < seconds && !rig->loop.armed) {
        const double phase = fmod(rig->t - start, 0.4) < 0.2 ? 1.0 : -1.0;
        rig->plant.s.theta = target + sway * (fmod(rig->t - start, 0.2) - 0.1) * phase;
        rig->plant.s.theta_dot = sway * phase;
        rig->plant.s.x_dot = 0.0;
        balance_step(rig, 0.0, 0.0);
    }
    return rig->loop.armed ? rig->t - start : -1.0;
}

/* A stand the body rests on at `rest_deg` read: forward of the balance angle
 * `offset_deg` a front one, behind it a back one, which may hold the body
 * past upright (sim/plant.h). */
static void stand_at(rig_t *rig, double offset_deg, double rest_deg)
{
    if (rest_deg > offset_deg) {
        rig->plant.p.rest_front = rest_deg * DEG;
    } else {
        rig->plant.p.rest_back = -rest_deg * DEG;
    }
}

/* Left lying where it is until the loop arms, or 2 s into the run. Returns
 * whether a stand-up started. */
static bool lies_until_armed(rig_t *rig)
{
    bool tried = false;

    while (rig->t < 2.0 && !rig->loop.armed) {
        rig_step(rig, 0.0, 0.0);
        tried |= rig->loop.standup > 0.0f;
    }
    return tried;
}

/* Lying on a stand with a run started, at `offset_deg` balance angle and a
 * trim kept from before: it stands up without capturing first, keeps the
 * trim through the rise and the move off the stand, and 3 s on balances at
 * the balance angle; by 30 s the trim has moved to it. */
static bool stands_up(rig_t *rig, double offset_deg, double trim_deg)
{
    bool stood = false, kept = true, captured = false;
    double settled = 0.0;
    float trim = rig->loop.limits.trim;

    while (rig->t < 30.0) {
        const bool was_standing = rig->loop.standup > 0.0f;
        const bool was_armed = rig->loop.armed;
        balance_step(rig, 0.0, 0.0);
        captured |= !was_armed && rig->loop.armed && !(rig->loop.standup > 0.0f) && !stood
            && !was_standing;
        stood |= was_standing && tb_loop_upright(&rig->loop);
        /* No tracking while it stands up or moves off the stand. */
        if (rig->loop.standup > 0.0f || rig->loop.clear != 0.0f) {
            kept = kept && rig->loop.limits.trim == trim;
        }
        trim = rig->loop.limits.trim;
        if (fabs(rig->t - 5.0) < 0.5 * CONTROL_DT) {
            settled = rig->plant.s.theta;
        }
    }
    const bool ok = stood && kept && !captured && rig->loop.armed && !rig->loop.standup_spent
        && fabs(settled - offset_deg * DEG) < 3.0 * DEG
        && fabs((double)rig->loop.limits.trim - offset_deg * DEG) < 1.0 * DEG
        && fabs(rig->plant.s.theta - offset_deg * DEG) < 3.0 * DEG;
    if (!ok) {
        printf("  trim %+.0f: stood %d, kept %d, captured %d, armed %d, at 5 s %.1f deg, "
               "trim %.1f deg, tilt %.1f deg\n", trim_deg, stood, kept, captured,
               rig->loop.armed, settled / DEG, (double)rig->loop.limits.trim / DEG,
               rig->plant.s.theta / DEG);
    }
    return ok;
}

/* ---- The byte it is kept in ------------------------------------------------ */

static void test_trim_byte(void)
{
    printf("trim_byte\n");
    CHECK(tb_trim_byte(0.0f) == 0xFF);
    CHECK(tb_trim_from_byte(0xFF) == 0.0f); /* erased EEPROM */
    for (int deg = -30; deg <= 30; deg++) {
        const float trim = (float)deg * 0.017453293f + 0.001f;
        CHECK(fabsf(tb_trim_from_byte(tb_trim_byte(trim)) - trim) <= 0.125f * 0.017453293f);
    }
    CHECK(fabsf(tb_trim_from_byte(tb_trim_byte(TB_TRIM_MAX)) - TB_TRIM_MAX) < 1e-6f);
    CHECK(fabsf(tb_trim_from_byte(tb_trim_byte(-TB_TRIM_MAX)) + TB_TRIM_MAX) < 1e-6f);
    /* Beyond the limit, as a stray byte might be, reads as none. */
    CHECK(tb_trim_from_byte((uint8_t)~(uint8_t)121) == 0.0f);
    CHECK(tb_trim_from_byte((uint8_t)~(uint8_t)(int8_t)-128) == 0.0f);
}

/* ---- Capture ---------------------------------------------------------------- */

/* Picked up from lying on its front and held still 2 deg off the balance
 * angle, with a trim of 0 kept from before (for the offset, the stand-up
 * window from it):
 * it arms after capture_time and not before, with the trim the tilt read,
 * and balances there for 30 s. Meanwhile the trim moves to the balance
 * angle, and the robot holds its place. */
static void test_captures_and_balances(void)
{
    printf("captures_and_balances\n");
    for (unsigned o = 0; o < OFFSETS; o++) {
        rig_t rig;
        trim_rig(&rig, offsets[o], LYING, 0.0);
        const double armed = hold(&rig, offsets[o] + 2.0, 0.0, 2.0);
        const float captured = rig.loop.limits.trim;
        const double x0 = rig.plant.s.x;
        double mean = 0.0, worst = 0.0;
        int n = 0;

        while (rig.t < 32.0) {
            balance_step(&rig, 0.0, 0.0);
            if (rig.t > 22.0) {
                mean += rig.plant.s.theta;
                n++;
            }
            worst = fmax(worst, fabs(rig.plant.s.theta - offsets[o] * DEG));
        }
        mean /= n;
        const bool ok = armed >= (double)TB_CAPTURE_TIME && armed < (double)TB_CAPTURE_TIME + 0.02
            && fabs((double)captured - (offsets[o] + 2.0) * DEG) < 1.5 * DEG && rig.loop.armed
            && !rig.loop.capture && rig.loop.faults == 0
            && fabs((double)rig.loop.limits.trim - offsets[o] * DEG) < 1.0 * DEG
            && fabs(mean - offsets[o] * DEG) < 1.0 * DEG && worst < 6.0 * DEG
            && fabs(rig.plant.s.x - x0) < 0.3;
        if (!ok) {
            printf("  offset %.0f: armed %.3f s, captured %.2f deg, trim %.2f deg, mean %.2f deg, "
                   "worst %.1f deg off, moved %.2f m\n", offsets[o], armed,
                   (double)captured / DEG, (double)rig.loop.limits.trim / DEG, mean / DEG,
                   worst / DEG, rig.plant.s.x - x0);
        }
        CHECK(ok);
    }
}

/* Swayed by hand at 0.3 rad/s, faster than rest_rate, it does not arm, even
 * inside the re-arm window: while it may capture, it waits to be still. */
static void test_waits_until_still(void)
{
    printf("waits_until_still\n");
    for (unsigned o = 0; o < OFFSETS; o++) {
        rig_t rig;
        trim_rig(&rig, offsets[o], LYING, offsets[o]);
        CHECK(hold(&rig, offsets[o], 0.3, 3.0) < 0.0);
        CHECK(rig.loop.capture);
        /* Then still: it arms. */
        CHECK(hold(&rig, offsets[o], 0.0, 1.0) > 0.0);
    }
}

/* Held still where the run started, as on the robot when it is held at its
 * balance angle and the button long-pressed: within TB_REST_MIN (6 deg) of a
 * saved trim, or with no trim saved anywhere within trim_max read,
 * it captures there and balances. The robot's balance angle with the
 * lengthened back stand is about 17 deg, its trim saved as 20 or 17. */
static void test_captures_where_started(void)
{
    /* {centre of mass offset, where held, trim kept from before}, deg */
    static const double cases[][3] = {
        {17.0, 17.0, 17.0}, {17.0, 17.0, 20.0}, {17.0, 21.0, 17.0}, {17.0, 15.0, 20.0},
        {20.0, 17.0, 20.0}, {0.0, 3.0, 0.0}, {0.0, -4.0, 0.0},
        /* No trim saved. */
        {17.0, 17.0, 0.0}, {20.0, 20.0, 0.0}, {20.0, 23.0, 0.0},
    };

    printf("captures_where_started\n");
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        const double offset = cases[i][0], at = cases[i][1];
        rig_t rig;
        trim_rig(&rig, offset, at, cases[i][2]);
        rig.plant.p.vbat = 7.8; /* a stand-up could run, were it not captured */
        const double armed = hold(&rig, at, 0.0, 2.0);
        const float captured = rig.loop.limits.trim;
        bool tried = false;
        double worst = 0.0;
        while (rig.t < 30.0) {
            balance_step(&rig, 0.0, 0.0);
            tried |= rig.loop.standup > 0.0f;
            if (rig.t > 2.0) {
                worst = fmax(worst, fabs(rig.plant.s.theta - offset * DEG));
            }
        }
        const bool ok = armed >= (double)TB_CAPTURE_TIME && armed < (double)TB_CAPTURE_TIME + 0.02
            && fabs((double)captured - at * DEG) < 1.5 * DEG && !tried && rig.loop.armed
            && rig.loop.faults == 0 && fabs((double)rig.loop.limits.trim - offset * DEG) < 1.0 * DEG
            && worst < 10.0 * DEG;
        if (!ok) {
            printf("  offset %.0f, held at %+.0f, trim %+.0f: armed %.3f s, captured %.2f deg, "
                   "stand-up %d, trim %.2f deg, worst %.1f deg off\n", offset, at, cases[i][2],
                   armed, (double)captured / DEG, tried, (double)rig.loop.limits.trim / DEG,
                   worst / DEG);
        }
        CHECK(ok);
    }
}

/* With no trim saved, a stand within trim_max read is a hold (the
 * owner's call): lying still on the lengthened back stand at 7 deg read, or
 * the old one at -15, it captures the lean and arms leaning on the stand,
 * with no stand-up. So it does on a stand within the stand-up window of a
 * trim of 0. With a trim saved it stands up instead
 * (stands_up_from_the_lengthened_stand). */
static void test_captures_on_a_stand(void)
{
    /* {offset, rest, trim}, deg */
    static const double cases[][3] = {
        {17.0, 7.0, 0.0}, {20.0, -15.0, 0.0}, {0.0, 15.0, 0.0}, {0.0, -20.0, 0.0},
    };
    rig_t rig;

    printf("captures_on_a_stand\n");
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        trim_rig(&rig, cases[i][0], cases[i][1], cases[i][2]);
        rig.plant.p.vbat = 7.8;
        stand_at(&rig, cases[i][0], cases[i][1]);
        const bool tried = lies_until_armed(&rig);
        bool ok = rig.loop.armed && !tried && !rig.loop.capture
            && fabs((double)rig.loop.limits.trim - cases[i][1] * DEG) < 1.5 * DEG
            && rig.t < (double)TB_CAPTURE_TIME + 0.1;
        if (!ok) {
            printf("  offset %.0f, rest %+.0f, trim %+.0f: armed %d at %.2f s, stand-up %d, "
                   "trim %.2f deg\n", cases[i][0], cases[i][1], cases[i][2], rig.loop.armed, rig.t,
                   tried, (double)rig.loop.limits.trim / DEG);
        }
        CHECK(ok);
        /* Then, balancing leaning on the stand for 10 s, as
         * docs/behaviour.md says the model does: it stays armed at little voltage, never near the
         * saturation stop, and the trim stays at the lean. */
        double volts = 0.0, saturated = 0.0;
        while (rig.t < 10.0) {
            balance_step(&rig, 0.0, 0.0);
            volts = fmax(volts, fmax(fabs((double)rig.cmd.left), fabs((double)rig.cmd.right)));
            saturated = fmax(saturated, (double)rig.loop.saturated);
        }
        ok = rig.loop.armed && volts < 0.5 && saturated == 0.0
            && fabs((double)rig.loop.limits.trim - cases[i][1] * DEG) < 1.5 * DEG;
        if (!ok) {
            printf("  offset %.0f, rest %+.0f: leaning, armed %d, up to %.2f V, saturated %.2f s, "
                   "trim %.2f deg\n", cases[i][0], cases[i][1], rig.loop.armed, volts, saturated,
                   (double)rig.loop.limits.trim / DEG);
        }
        CHECK(ok);
    }
}

/* ---- What a run's end keeps ------------------------------------------------- */

/* The quarter degrees the EEPROM byte holds for `deg`. */
static int8_t saved_q(double deg)
{
    return (int8_t)~tb_trim_byte((float)(deg * DEG));
}

/* A clean stop keeps a trim that moved more than 1 deg from a saved one, and
 * never one from a run started with none saved. */
static void test_save_rule(void)
{
    printf("save_rule\n");
    CHECK(tb_trim_save(saved_q(17.0), (float)(19.0 * DEG)));
    CHECK(tb_trim_save(saved_q(17.0), (float)(15.5 * DEG)));
    CHECK(!tb_trim_save(saved_q(17.0), (float)(17.75 * DEG)));
    CHECK(!tb_trim_save(saved_q(17.0), (float)(16.25 * DEG)));
    CHECK(tb_trim_save(saved_q(-2.0), 0.0f)); /* saves 0: back to none saved */
    CHECK(!tb_trim_save(0, (float)(17.0 * DEG)));
    CHECK(!tb_trim_save(0, (float)(7.0 * DEG)));
    CHECK(!tb_trim_save(0, -TB_TRIM_MAX));
}

/* With none saved, a run started lying on the lengthened back stand
 * captures its lean, 7 deg read, and arms leaning on it; 10 s on, a
 * clean stop. Kept, that lean would put the balance angle, 17 deg, 10 deg
 * off the saved trim: the next run, held still there, would take the hand
 * for a stand and stand up in it at 6 V. Not kept, the next run captures
 * where it is held and balances, with no stand-up. */
static void test_stand_capture_not_saved(void)
{
    rig_t rig;

    printf("stand_capture_not_saved\n");
    trim_rig(&rig, 17.0, 7.0, 0.0);
    rig.plant.p.vbat = 7.8;
    stand_at(&rig, 17.0, 7.0);
    CHECK(!lies_until_armed(&rig) && rig.loop.armed);
    while (rig.t < 10.0) {
        balance_step(&rig, 0.0, 0.0);
    }
    const float left = rig.loop.limits.trim;
    CHECK(rig.loop.armed && fabs((double)left - 7.0 * DEG) < 1.5 * DEG);
    CHECK(!tb_trim_save(0, left));

    /* The next run, held at the balance angle with nothing saved: captures. */
    trim_rig(&rig, 17.0, LYING, 0.0);
    rig.plant.p.vbat = 7.8;
    const double armed = hold(&rig, 17.0, 0.0, 3.0);
    CHECK(armed >= (double)TB_CAPTURE_TIME && !(rig.loop.standup > 0.0f)
          && fabs((double)rig.loop.limits.trim - 17.0 * DEG) < 1.5 * DEG);

    /* Had the stand's lean been kept, the same hold stands up in the hand. */
    trim_rig(&rig, 17.0, LYING, (double)left / DEG);
    rig.plant.p.vbat = 7.8;
    CHECK(hold(&rig, 17.0, 0.0, 3.0) >= 0.0 && rig.loop.standup > 0.0f);
}

/* Beyond trim_max read it does not capture, held or lying, whatever the
 * trim: held off its balance angle, the model's free wheels skew the
 * accelerometer by a degree or two, so 33 and 36 deg are clear of it. Where
 * that is also in the stand-up window from the trim, the limit is set too low
 * to stand up. */
static void test_refuses_to_capture(void)
{
    rig_t rig;

    printf("refuses_to_capture\n");
    trim_rig(&rig, 20.0, LYING, 20.0);
    rig.loop.limits.v_max = 1.0f;
    CHECK(hold(&rig, 36.0, 0.0, 3.0) < 0.0);
    CHECK(rig.loop.limits.trim == (float)(20.0 * DEG));
    trim_rig(&rig, 0.0, -LYING, 0.0);
    CHECK(hold(&rig, -33.0, 0.0, 3.0) < 0.0);
    trim_rig(&rig, 0.0, 33.0, 20.0);
    rig.loop.limits.v_max = 1.0f;
    CHECK(hold(&rig, 33.0, 0.0, 3.0) < 0.0);
    trim_rig(&rig, 0.0, -36.0, 0.0);
    CHECK(hold(&rig, -36.0, 0.0, 3.0) < 0.0);
    CHECK(rig.loop.limits.trim == 0.0f && rig.loop.capture);
}

/* With a trim saved, a hold more than TB_REST_MIN from it is not one:
 * held 9 deg either side of a trim of 17, or 23 behind one of 20, with the limit too
 * low to stand up, it does not capture; nor 47 deg ahead of one of -20,
 * beyond the stand-up window, at 6 V. */
static void test_refuses_off_the_saved_trim(void)
{
    static const struct {
        double offset, at, trim;
        float v_max;
    } cases[] = {
        {17.0, 8.0, 17.0, 1.0f}, {17.0, 26.0, 17.0, 1.0f}, {0.0, -3.0, 20.0, 1.0f},
        {20.0, 27.0, -20.0, 6.0f},
    };
    rig_t rig;

    printf("refuses_off_the_saved_trim\n");
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        trim_rig(&rig, cases[i].offset, LYING, cases[i].trim);
        rig.loop.limits.v_max = cases[i].v_max;
        const bool armed = hold(&rig, cases[i].at, 0.0, 3.0) >= 0.0;
        const bool ok = !armed && rig.loop.capture && rig.loop.standup <= 0.0f
            && rig.loop.limits.trim == (float)(cases[i].trim * DEG);
        if (!ok) {
            printf("  offset %.0f, held at %+.0f, trim %+.0f: armed %d, trim %.2f deg\n",
                   cases[i].offset, cases[i].at, cases[i].trim, armed,
                   (double)rig.loop.limits.trim / DEG);
        }
        CHECK(ok);
    }
}

/* Without capture, as every other test runs, the trim changes nothing that
 * was there before: an offset of 0, trim 0, and the re-arm window arms. */
static void test_no_capture_arms_as_before(void)
{
    rig_t rig;

    printf("no_capture_arms_as_before\n");
    trim_rig(&rig, 0.0, 5.0, 0.0);
    rig.loop.capture = false;
    rig_step(&rig, 0.0, 0.0);
    CHECK(rig.loop.armed && rig.loop.limits.trim == 0.0f);
    CHECK(fabsf(rig.loop.state.tilt - tb_loop_tilt_read(&rig.loop)) < 1e-6f);
}

/* ---- Refinement --------------------------------------------------------------- */

/* Captured 5 deg short of the balance angle, the trim moves to it while
 * balancing with nothing driving, and not while driving or turning (`track`
 * off, as the firmware leaves it, or the speed target not zero). It stops at trim_max. Not moving during a
 * stand-up and the move off the stand, or after a fall, is checked below. */
static void test_tracks_only_while_steady(void)
{
    printf("tracks_only_while_steady\n");
    rig_t rig;
    trim_rig(&rig, 20.0, LYING, 15.0);
    CHECK(hold(&rig, 15.0, 0.0, 2.0) > 0.0);
    const float before = rig.loop.limits.trim;
    for (int i = 0; i < 400; i++) {
        balance_step(&rig, 0.1, 0.0);
    }
    CHECK(rig.loop.limits.trim == before);
    /* With `track` left on, the loop itself holds it while the speed target
     * is not zero: driving, and ramping down after. */
    for (int i = 0; i < 400; i++) {
        rig.loop.track = true;
        rig_step(&rig, i < 200 ? 0.1 : 0.0, 0.0);
        if (rig.loop.target.wheel_vel != 0.0f) {
            CHECK(rig.loop.limits.trim == before);
        }
    }
    rig.loop.limits.trim = before;
    for (int i = 0; i < 200; i++) {
        balance_step(&rig, 0.0, 0.5);
    }
    CHECK(rig.loop.limits.trim == before);
    while (rig.t < 40.0) {
        balance_step(&rig, 0.0, 0.0);
    }
    CHECK(rig.loop.armed && fabs((double)rig.loop.limits.trim - 20.0 * DEG) < 1.0 * DEG);

    /* A robot balancing at 34 deg: the trim stops at trim_max, 4 deg short,
     * which the speed loop's integral makes up. */
    trim_rig(&rig, 34.0, 28.0, 28.0);
    rig.loop.capture = false;
    while (rig.t < 60.0) {
        balance_step(&rig, 0.0, 0.0);
    }
    CHECK(rig.loop.armed && rig.loop.limits.trim <= TB_TRIM_MAX
          && rig.loop.limits.trim > TB_TRIM_MAX - 0.01f * 0.017453293f);
    CHECK(fabs(rig.plant.s.theta - 34.0 * DEG) < 2.0 * DEG);
}

/* ---- Wander -------------------------------------------------------------------- */

/* A square room, 2 m a side, the robot starting in its middle. The sonar is
 * as in sim/test_follow.c: 3% long plus 14 mm, a reading every 10 periods,
 * from a face 4 cm ahead of the front. */
#define ROOM 1.0
#define FRONT 0.06

static double wall_ahead(double px, double py, double psi)
{
    const double dx = cos(psi), dy = sin(psi);
    double best = 1e9;

    if (dx > 1e-9) {
        best = fmin(best, (ROOM - px) / dx);
    } else if (dx < -1e-9) {
        best = fmin(best, (-ROOM - px) / dx);
    }
    if (dy > 1e-9) {
        best = fmin(best, (ROOM - py) / dy);
    } else if (dy < -1e-9) {
        best = fmin(best, (-ROOM - py) / dy);
    }
    return best - FRONT;
}

/* 60 s of wandering the room after a capture: it never falls or saturates,
 * backs up from the walls more than once, and leans no more than 15 deg
 * from the balance angle. Without the trim, a 20 deg offset would read as
 * propped (core/wander.h) from the start. */
static void test_wanders(void)
{
    printf("wanders\n");
    for (unsigned o = 0; o < OFFSETS; o++) {
        rig_t rig;
        tb_wander_t w;
        tb_setpoint_t sp = {0};
        trim_rig(&rig, offsets[o], LYING, 0.0);
        CHECK(hold(&rig, offsets[o], 0.0, 2.0) > 0.0);
        for (int i = 0; i < 400; i++) {
            balance_step(&rig, 0.0, 0.0);
        }
        tb_wander_init(&w, 12345u);
        double px = 0.0, py = 0.0, last_x = rig.plant.s.x, worst = 0.0, saturated = 0.0;
        float range = 0.0f;
        int backups = 0, until = 0;
        tb_wander_phase_t was = w.phase;
        const tb_command_t none = {0.0f, 0.0f};
        const double end = rig.t + 60.0;

        while (rig.t < end && rig.loop.armed) {
            if (--until <= 0) {
                until = 10;
                const double mm = 1.03 * (wall_ahead(px, py, rig.plant.s.psi) + 0.04) * 1000.0 + 14.0;
                range = mm > 4000.0 ? 0.0f : (float)(floor(mm) / 1000.0);
            }
            if (tb_wander_step(&w, &rig.loop.state, &rig.loop.target, &none, range, 0U,
                               (float)CONTROL_DT, &sp)) {
                tb_loop_restart(&rig.loop);
            }
            rig_step(&rig, (double)sp.wheel_vel * rig.plant.p.r_wheel, (double)sp.yaw_rate);
            const double moved = rig.plant.s.x - last_x;
            last_x = rig.plant.s.x;
            px += moved * cos(rig.plant.s.psi);
            py += moved * sin(rig.plant.s.psi);
            worst = fmax(worst, fabs(rig.plant.s.theta - offsets[o] * DEG));
            saturated = fmax(saturated, (double)rig.loop.saturated);
            backups += w.phase == TB_WANDER_BACKUP && was != TB_WANDER_BACKUP;
            was = w.phase;
        }
        const bool ok = rig.loop.armed && backups >= 2 && worst < 15.0 * DEG && saturated < 0.5
            && fabs(px) < ROOM && fabs(py) < ROOM;
        if (!ok) {
            printf("  offset %.0f: armed %d at %.1f s, %d back-ups, worst %.1f deg off, "
                   "saturated %.2f s, at %.2f,%.2f m\n", offsets[o], rig.loop.armed, rig.t,
                   backups, worst / DEG, saturated, px, py);
        }
        CHECK(ok);
    }
}

/* ---- Stand-up ------------------------------------------------------------------ */

/* Lying still on a stand from 10 to 24 deg either side of the balance angle
 * (18 behind, not 20, so that the stand is not at 0, none in the model),
 * with the trim kept from before there: beyond TB_REST_MIN of it, it
 * stands up, not captures, measured from the trim, and balances at the
 * balance angle 3 s later, the trim kept through the rise and the move off
 * the stand. With the trim at 0, none saved, it captures the lean on a stand
 * within trim_max read instead (captures_on_a_stand). */
static void test_stands_up_from_the_trim(void)
{
    static const double rests[] = {10.0, 13.0, 20.0, 24.0, -10.0, -13.0, -18.0, -24.0};

    printf("stands_up_from_the_trim\n");
    for (unsigned o = 0; o < OFFSETS; o++) {
        for (unsigned i = 0; i < sizeof rests / sizeof rests[0]; i++) {
            rig_t rig;
            const double at = offsets[o] + rests[i];
            trim_rig(&rig, offsets[o], at, offsets[o]);
            rig.plant.p.vbat = 7.0;
            stand_at(&rig, offsets[o], at);
            if (offsets[o] == 0.0 && fabs(at) * DEG < (double)TB_TRIM_MAX) {
                const bool tried = lies_until_armed(&rig);
                CHECK(rig.loop.armed && !tried
                      && fabs((double)rig.loop.limits.trim - at * DEG) < 1.5 * DEG);
                continue;
            }
            const bool ok = stands_up(&rig, offsets[o], offsets[o]);
            if (!ok) {
                printf("  offset %.0f, rest %+.0f\n", offsets[o], rests[i]);
            }
            CHECK(ok);
        }
    }
}

/* The robot's lengthened back stand: the body rests on it at 7 deg
 * read, its balance angle about 17 deg, the trim saved as 17 or 20. A run
 * started there stands up at 6 V, and balances at the balance angle, the
 * trim refined to it; so from 10 deg read, and forward, from a front stand
 * 10 deg ahead. Beyond the stand-up window from the trim, as at -10 deg
 * read, 27 behind, or 30 ahead of a trim of -10, it waits to be held, and
 * does not capture. Within 6 deg of the trim it captures. */
static void test_stands_up_from_the_lengthened_stand(void)
{
    /* {offset, rest, trim}, deg. 10 deg read is 7 behind a trim of 17,
     * inside the re-arm window: up the period after it starts. */
    static const double cases[][3] = {
        {17.0, 7.0, 17.0}, {17.0, 7.0, 20.0}, {17.0, 27.0, 17.0}, {17.0, 27.0, 20.0},
        {17.0, 10.0, 17.0},
    };

    printf("stands_up_from_the_lengthened_stand\n");
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        rig_t rig;
        trim_rig(&rig, cases[i][0], cases[i][1], cases[i][2]);
        rig.plant.p.vbat = 7.0;
        stand_at(&rig, cases[i][0], cases[i][1]);
        const bool ok = stands_up(&rig, cases[i][0], cases[i][2]);
        if (!ok) {
            printf("  offset %.0f, rest %+.0f, trim %+.0f\n", cases[i][0], cases[i][1],
                   cases[i][2]);
        }
        CHECK(ok);
    }

    /* Beyond the window: {offset, rest, trim}, deg. */
    static const double far[][3] = {{17.0, -10.0, 17.0}, {20.0, -10.0, 20.0}, {-10.0, 20.0, -10.0}};
    for (unsigned i = 0; i < sizeof far / sizeof far[0]; i++) {
        rig_t rig;
        trim_rig(&rig, far[i][0], far[i][1], far[i][2]);
        rig.plant.p.vbat = 7.0;
        stand_at(&rig, far[i][0], far[i][1]);
        const bool tried = lies_until_armed(&rig);
        const bool ok = !tried && !rig.loop.armed && rig.loop.capture
            && rig.loop.limits.trim == (float)(far[i][2] * DEG);
        if (!ok) {
            printf("  offset %.0f, rest %+.0f, trim %+.0f: armed %d, stand-up %d\n", far[i][0],
                   far[i][1], far[i][2], rig.loop.armed, tried);
        }
        CHECK(ok);
    }

    /* Inside the 6 deg band, lying on a stand 5 deg behind a saved trim of
     * 17, it is a hold: it captures 12 and does not stand up. */
    rig_t rig;
    trim_rig(&rig, 17.0, 12.0, 17.0);
    rig.plant.p.vbat = 7.0;
    stand_at(&rig, 17.0, 12.0);
    const bool tried = lies_until_armed(&rig);
    CHECK(!tried && rig.loop.armed && fabs((double)rig.loop.limits.trim - 12.0 * DEG) < 1.0 * DEG);
}

/* The back stand on the robot holds the body 35 deg behind its balance
 * angle. At 6 V the model stands from 28 deg off the trim but not
 * from 32 or 35, with or without the offset; at 7.2 V from 32 (from 35 it
 * lies right at the cutoff, and comes up or not with the battery reading,
 * so that is not checked); at 8.1 V from 35. Past the stand-up window
 * the firmware does not try. Measured with the window widened to 36 deg. */
static bool stands_from(double offset_deg, double behind_deg, double volts)
{
    rig_t rig;
    const double at = offset_deg - behind_deg;
    trim_rig(&rig, offset_deg, at, offset_deg);
    rig.loop.capture = false;
    rig.plant.p.vbat = volts + 0.2;
    rig.plant.p.rest_back = -at * DEG;
    rig.loop.limits.v_max = (float)volts;
    rig.loop.limits.rest_max = (float)(36.0 * DEG);
    bool stood = false;
    while (rig.t < 5.0) {
        const bool was_standing = rig.loop.standup > 0.0f;
        rig_step(&rig, 0.0, 0.0);
        stood |= was_standing && tb_loop_upright(&rig.loop);
    }
    return stood && rig.loop.armed;
}

/* Capturing, a stand-up still runs from beyond trim_max read: on a back
 * stand 24 deg behind a trim of -10 (the centre of mass forward), at -34 deg
 * read, it stands up, does not capture, and balances at the trim. */
static void test_stands_up_backward_beyond_reach(void)
{
    rig_t rig;
    bool stood = false, captured = false;

    printf("stands_up_backward_beyond_reach\n");
    trim_rig(&rig, -10.0, -34.0, -10.0);
    rig.plant.p.vbat = 7.0;
    rig.plant.p.rest_back = 34.0 * DEG;
    while (rig.t < 5.0) {
        const bool was_standing = rig.loop.standup > 0.0f;
        balance_step(&rig, 0.0, 0.0);
        stood |= was_standing && tb_loop_upright(&rig.loop);
        captured |= !stood && rig.loop.armed && rig.loop.standup <= 0.0f;
    }
    const bool ok = stood && !captured && rig.loop.armed
        && fabs((double)rig.loop.limits.trim + 10.0 * DEG) < 1.0 * DEG
        && fabs(rig.plant.s.theta + 10.0 * DEG) < 3.0 * DEG;
    if (!ok) {
        printf("  stood %d, captured %d, armed %d, trim %.1f deg, tilt %.1f deg\n", stood,
               captured, rig.loop.armed, (double)rig.loop.limits.trim / DEG,
               rig.plant.s.theta / DEG);
    }
    CHECK(ok);
}

static void test_back_stand_reach(void)
{
    printf("back_stand_reach\n");
    for (unsigned o = 0; o < OFFSETS; o++) {
        CHECK(stands_from(offsets[o], 28.0, 6.0));
        CHECK(!stands_from(offsets[o], 32.0, 6.0));
        CHECK(!stands_from(offsets[o], 35.0, 6.0));
        CHECK(stands_from(offsets[o], 32.0, 7.2));
        CHECK(stands_from(offsets[o], 35.0, 8.1));
    }
}

/* ---- Falls --------------------------------------------------------------------- */

/* Balancing after a capture, a hard shove either way: it disarms once the
 * tilt is past the cutoff from the trim, not from upright, or past
 * TB_TILT_READ_MAX read, short of the ground, whichever comes first; counts
 * as fallen (no stand-up), does not capture again where it comes to rest,
 * and the trim stays as it was. */
static void test_falls_cleanly(void)
{
    static const double shoves[] = {4.0, -4.0};
    /* 28 deg: forward, the ground comes before the cutoff from the trim. */
    static const double balance_at[] = {0.0, 20.0, 28.0};

    printf("falls_cleanly\n");
    for (unsigned o = 0; o < sizeof balance_at / sizeof balance_at[0]; o++) {
        for (unsigned s = 0; s < 2; s++) {
            rig_t rig;
            trim_rig(&rig, balance_at[o], LYING, 0.0);
            rig.plant.p.rest_front = (balance_at[o] + 60.0) * DEG;
            rig.plant.p.rest_back = (60.0 - balance_at[o]) * DEG;
            CHECK(hold(&rig, balance_at[o], 0.0, 2.0) > 0.0);
            for (int i = 0; i < 400; i++) {
                balance_step(&rig, 0.0, 0.0);
            }
            rig.plant.s.theta_dot += shoves[s];
            double read_at_cut = 0.0;
            bool off_ok = true;
            float trim = rig.loop.limits.trim;
            while (rig.t < 10.0) {
                const bool was = rig.loop.armed;
                balance_step(&rig, 0.0, 0.0);
                if (was && !rig.loop.armed) {
                    read_at_cut = (double)tb_loop_tilt_read(&rig.loop);
                    trim = rig.loop.limits.trim;
                }
                if (!rig.loop.armed && rig.loop.limits.trim != trim) {
                    off_ok = false; /* the trim moved after the fall */
                }
                if (!rig.loop.armed && (rig.cmd.left != 0.0f || rig.cmd.right != 0.0f)) {
                    off_ok = false;
                }
            }
            const double from_trim = read_at_cut - (double)rig.loop.limits.trim;
            const bool ok = !rig.loop.armed && rig.loop.standup_spent && !rig.loop.capture
                && off_ok && (fabs(from_trim) > 35.0 * DEG || fabs(read_at_cut) > 55.0 * DEG)
                && fabs(from_trim) < 40.0 * DEG && fabs(read_at_cut) < 58.0 * DEG
                && from_trim * shoves[s] > 0.0;
            if (!ok) {
                printf("  offset %.0f, shove %+.0f: armed %d, spent %d, cut at %.1f deg read, "
                       "%.1f from the trim\n", balance_at[o], shoves[s], rig.loop.armed,
                       rig.loop.standup_spent, read_at_cut / DEG, from_trim / DEG);
            }
            CHECK(ok);
        }
    }
}

/* ---- Lie-down ------------------------------------------------------------------ */

/* The lie-down (core/app.h) settles and tips measured from the trim: from
 * balancing at the balance angle it settles, and tips until 6 deg behind
 * it. */
static void test_lies_down_from_the_trim(void)
{
    printf("lies_down_from_the_trim\n");
    for (unsigned o = 0; o < OFFSETS; o++) {
        rig_t rig;
        tb_lie_t lie;
        trim_rig(&rig, offsets[o], LYING, 0.0);
        CHECK(hold(&rig, offsets[o], 0.0, 2.0) > 0.0);
        for (int i = 0; i < 1000; i++) {
            balance_step(&rig, 0.0, 0.0);
        }
        tb_lie_init(&lie);
        double tipped_to = -1.0;
        for (int i = 0; i < 1000; i++) {
            tb_sensors_t sensors;
            tb_command_t out;
            const tb_setpoint_t sp = {0};
            rig_sense(&rig, &sensors);
            tb_loop_step(&rig.loop, &sensors, &sp, (float)CONTROL_DT, &rig.cmd);
            const tb_lie_phase_t was = lie.phase;
            if (!tb_lie_step(&lie, &rig.loop.state, &rig.cmd, (float)CONTROL_DT, &out)) {
                break;
            }
            if (was == TB_LIE_TIP && lie.phase == TB_LIE_BRAKE) {
                tipped_to = (double)tb_loop_tilt_read(&rig.loop) - (double)rig.loop.limits.trim;
            }
            plant_step(&rig.plant, &out, CONTROL_DT, PLANT_H);
            rig.t += CONTROL_DT;
        }
        if (!(tipped_to <= -6.0 * DEG && tipped_to > -15.0 * DEG)) {
            printf("  offset %.0f: tipped to %.1f deg from the trim\n", offsets[o], tipped_to / DEG);
        }
        CHECK(tipped_to <= -6.0 * DEG && tipped_to > -15.0 * DEG);
    }
}

int main(void)
{
    test_trim_byte();
    test_captures_and_balances();
    test_waits_until_still();
    test_captures_where_started();
    test_captures_on_a_stand();
    test_save_rule();
    test_stand_capture_not_saved();
    test_refuses_to_capture();
    test_refuses_off_the_saved_trim();
    test_no_capture_arms_as_before();
    test_tracks_only_while_steady();
    test_wanders();
    test_stands_up_from_the_trim();
    test_stands_up_from_the_lengthened_stand();
    test_stands_up_backward_beyond_reach();
    test_back_stand_reach();
    test_falls_cleanly();
    test_lies_down_from_the_trim();

    if (failures) {
        printf("%d trim check(s) failed\n", failures);
        return 1;
    }
    printf("all trim tests passed\n");
    return 0;
}
