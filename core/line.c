#include "line.h"

#include <stdlib.h>
#include <string.h>

/* The value of an upper-case hex digit, or -1. Only one case, so a damaged
 * digit cannot pass as the same value. */
static int8_t hex_value(char c)
{
    if (c >= '0' && c <= '9') {
        return (int8_t)(c - '0');
    }
    return c >= 'A' && c <= 'F' ? (int8_t)(c - 'A' + 10) : -1;
}

bool tb_line_check(char *text, bool required)
{
    char *const star = strchr(text, '*');

    if (!star) {
        return !required && text[0] != '\0';
    }
    const int8_t high = hex_value(star[1]);
    const int8_t low = high < 0 ? -1 : hex_value(star[2]);
    uint8_t sum = 0;

    if (star == text || low < 0 || star[3] != '\0') {
        return false;
    }
    for (const char *c = text; c < star; c++) {
        sum ^= (uint8_t)*c;
    }
    *star = '\0';
    return sum == (uint8_t)(high << 4 | low);
}

void tb_line_parse(const char *text, tb_line_t *out)
{
    memset(out, 0, sizeof *out);
    out->name = text[0];
    if (text[0] == '\0') {
        return;
    }
    text++;
    for (;;) {
        char *end;
        const int32_t value = strtol(text, &end, 10);

        if (end == text) {
            break;
        }
        if (out->count == TB_LINE_ARGS) {
            out->count = -1;
            return;
        }
        out->arg[out->count++] = value;
        text = end;
    }
    while (*text == ' ') {
        text++;
    }
    if (*text != '\0') {
        out->count = -1;
    }
}
