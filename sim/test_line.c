/*
 * Tests of the command line checksum and parser (core/line.c), as the
 * firmware uses them (fw/main.c, poll_commands): a line that fails
 * tb_line_check is answered `err sum` and never reaches the command handler,
 * so it cannot stop the robot.
 */
#include <stdio.h>
#include <string.h>

#include "../core/line.h"

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            failures++;                                                      \
        }                                                                    \
    } while (0)

/* What the firmware does with one received line: true if it would run it,
 * with the parsed command in `out`. */
static bool accept(const char *received, bool required, tb_line_t *out)
{
    char text[64]; /* roomier than the firmware's: tests add bytes */

    snprintf(text, sizeof text, "%s", received);
    if (!tb_line_check(text, required)) {
        return false;
    }
    tb_line_parse(text, out);
    return true;
}

/* `body` with its checksum appended, as the host tool sends it. */
static void with_sum(const char *body, char *out, size_t size)
{
    unsigned sum = 0;

    for (const char *c = body; *c; c++) {
        sum ^= (unsigned char)*c;
    }
    snprintf(out, size, "%s*%02X", body, sum);
}

static void test_good_lines_run(void)
{
    printf("good_lines_run\n");
    tb_line_t l;

    CHECK(accept("h*68", true, &l)); /* the heartbeat: 'h' is 0x68 */
    CHECK(l.name == 'h' && l.count == 0);
    CHECK(accept("b 30*41", true, &l));
    CHECK(l.name == 'b' && l.count == 1 && l.arg[0] == 30);

    char line[32];
    with_sum("d -120 500 2000", line, sizeof line);
    CHECK(accept(line, true, &l));
    CHECK(l.name == 'd' && l.count == 3);
    CHECK(l.arg[0] == -120 && l.arg[1] == 500 && l.arg[2] == 2000);
    with_sum("s", line, sizeof line);
    CHECK(accept(line, true, &l) && l.name == 's' && l.count == 0);
    /* A checksum is checked when it is not required, too. */
    CHECK(accept(line, false, &l) && l.name == 's');
}

static void test_bad_checksums_are_rejected(void)
{
    printf("bad_checksums_are_rejected\n");
    tb_line_t l;

    CHECK(!accept("h*69", true, &l));
    CHECK(!accept("h*69", false, &l)); /* a wrong checksum is never run */
    CHECK(!accept("b 31*41", true, &l));
    CHECK(!accept("h 500*7d", true, &l)); /* upper case only */
    CHECK(!accept("h*6", true, &l));   /* one digit */
    CHECK(!accept("h*688", true, &l)); /* three */
    CHECK(!accept("h*6G", true, &l));
    CHECK(!accept("h*", true, &l));
    CHECK(!accept("h*68 ", true, &l));
    CHECK(!accept("*00", true, &l));   /* nothing before it */
    CHECK(!accept("*00", false, &l));
}

static void test_plain_lines_only_with_the_watchdog_off(void)
{
    printf("plain_lines_only_with_the_watchdog_off\n");
    tb_line_t l;

    CHECK(accept("b 30", false, &l) && l.name == 'b' && l.arg[0] == 30);
    CHECK(!accept("b 30", true, &l));
    CHECK(!accept("h", true, &l));
    /* The damaged heartbeat: without a checksum it reached the
     * handler as an unknown command, which stops. Now it never does. */
    CHECK(!accept("\x8ah", true, &l));
    CHECK(!accept("\x8ah*68", true, &l));
    CHECK(!accept("\x8ah*68", false, &l));
}

/* Every one-byte damage to a line the host sends is rejected: a changed,
 * lost or added byte. A byte turned into a line ending splits the line, and
 * neither piece runs. */
static void test_any_one_damaged_byte_is_rejected(void)
{
    printf("any_one_damaged_byte_is_rejected\n");
    static const char *const bodies[] = {"h", "h 500", "b 30", "v 6000", "x", "s",
                                         "d 230 -1000 1000"};
    tb_line_t l;
    int tried = 0;

    for (size_t b = 0; b < sizeof bodies / sizeof bodies[0]; b++) {
        char good[32];
        with_sum(bodies[b], good, sizeof good);
        const size_t n = strlen(good);

        CHECK(accept(good, true, &l));
        for (size_t i = 0; i < n; i++) {
            for (int v = 1; v < 256; v++) {
                char bad[32];
                memcpy(bad, good, n + 1);
                if ((char)v == good[i]) {
                    continue;
                }
                bad[i] = (char)v;
                if (v == '\r' || v == '\n') {
                    /* Two lines: the part before, and the part after. */
                    bad[i] = '\0';
                    CHECK(i == 0 || !accept(bad, true, &l));
                    CHECK(i == n - 1 || !accept(bad + i + 1, true, &l));
                } else if (accept(bad, true, &l)) {
                    printf("  `%s` byte %u as 0x%02X was run\n", bodies[b], (unsigned)i, v);
                    failures++;
                }
                tried++;
            }
            char lost[32];
            memcpy(lost, good, i);
            memcpy(lost + i, good + i + 1, n - i);
            CHECK(!accept(lost, true, &l));
            for (int v = 1; v < 256; v++) {
                char added[33];
                if (v == '\r' || v == '\n') {
                    continue; /* a split, as above */
                }
                memcpy(added, good, i);
                added[i] = (char)v;
                memcpy(added + i + 1, good + i, n - i + 1);
                CHECK(!accept(added, true, &l));
            }
        }
    }
    printf("  %d changed bytes tried\n", tried);
}

/* Two lines joined by a lost line ending are rejected. */
static void test_joined_lines_are_rejected(void)
{
    printf("joined_lines_are_rejected\n");
    tb_line_t l;
    CHECK(!accept("h*68h*68", true, &l));
    CHECK(!accept("hh*68", true, &l));
}

static void test_parse(void)
{
    printf("parse\n");
    tb_line_t l;

    tb_line_parse("h", &l);
    CHECK(l.name == 'h' && l.count == 0);
    tb_line_parse("h 0", &l);
    CHECK(l.name == 'h' && l.count == 1 && l.arg[0] == 0);
    tb_line_parse("c 1 2 3", &l);
    CHECK(l.count == 3 && l.arg[2] == 3);
    tb_line_parse("c 1 2 3 4", &l); /* too many */
    CHECK(l.count == -1);
    tb_line_parse("b 3o", &l); /* not an integer */
    CHECK(l.count == -1);
    tb_line_parse("b 30  ", &l); /* trailing spaces are fine */
    CHECK(l.count == 1 && l.arg[0] == 30);
    tb_line_parse("v", &l);
    CHECK(l.name == 'v' && l.count == 0 && l.arg[0] == 0);
    tb_line_parse("", &l);
    CHECK(l.name == '\0' && l.count == 0);
}

int main(void)
{
    test_good_lines_run();
    test_bad_checksums_are_rejected();
    test_plain_lines_only_with_the_watchdog_off();
    test_any_one_damaged_byte_is_rejected();
    test_joined_lines_are_rejected();
    test_parse();

    printf("%s\n", failures ? "FAILED" : "all line tests passed");
    return failures ? 1 : 0;
}
