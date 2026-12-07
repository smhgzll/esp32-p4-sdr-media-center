/*
 * Host tests of the web helpers (main/web_util.c): JSON writer (structure, commas, escaping, overflow at every
 * buffer size stays valid JSON), json_escape (control chars, UTF-8, truncation), url_decode, query_get.
 *
 * cc -O2 -Wall -I ../../main test_web.c ../../main/web_util.c -lm -o test_web && ./test_web
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "web_util.h"

static int g_fail, g_pass;

#define CHECK(cond, ...)                                                                            \
    do {                                                                                            \
        if (cond) {                                                                                 \
            g_pass++;                                                                               \
        } else {                                                                                    \
            g_fail++;                                                                               \
            printf("  FAIL %s:%d: ", __FILE__, __LINE__);                                           \
            printf(__VA_ARGS__);                                                                    \
            printf("\n");                                                                           \
        }                                                                                           \
    } while (0)

/* minimal JSON validator: objects, arrays, strings with escapes, numbers, true/false/null */
static const char *ws(const char *p)
{
    while (*p == ' ' || *p == '\n' || *p == '\t' || *p == '\r') {
        p++;
    }
    return p;
}

static const char *value(const char *p);

static const char *string(const char *p)
{
    if (*p != '"') {
        return NULL;
    }
    p++;
    while (*p && *p != '"') {
        if ((unsigned char)*p < 0x20) {
            return NULL;
        }
        if (*p == '\\') {
            p++;
            if (*p == 'u') {
                for (int i = 1; i <= 4; i++) {
                    if (!p[i] || !strchr("0123456789abcdefABCDEF", p[i])) {
                        return NULL;
                    }
                }
                p += 4;
            } else if (!*p || !strchr("\"\\/bfnrt", *p)) {
                return NULL;
            }
        }
        p++;
    }
    return *p == '"' ? p + 1 : NULL;
}

static const char *value(const char *p)
{
    p = ws(p);
    if (*p == '{') {
        p = ws(p + 1);
        if (*p == '}') {
            return p + 1;
        }
        for (;;) {
            p = string(ws(p));
            if (!p) {
                return NULL;
            }
            p = ws(p);
            if (*p != ':') {
                return NULL;
            }
            p = value(p + 1);
            if (!p) {
                return NULL;
            }
            p = ws(p);
            if (*p == ',') {
                p++;
                continue;
            }
            return *p == '}' ? p + 1 : NULL;
        }
    }
    if (*p == '[') {
        p = ws(p + 1);
        if (*p == ']') {
            return p + 1;
        }
        for (;;) {
            p = value(p);
            if (!p) {
                return NULL;
            }
            p = ws(p);
            if (*p == ',') {
                p++;
                continue;
            }
            return *p == ']' ? p + 1 : NULL;
        }
    }
    if (*p == '"') {
        return string(p);
    }
    if (!strncmp(p, "true", 4)) {
        return p + 4;
    }
    if (!strncmp(p, "false", 5)) {
        return p + 5;
    }
    if (!strncmp(p, "null", 4)) {
        return p + 4;
    }
    const char *s = p;
    if (*p == '-') {
        p++;
    }
    while ((*p >= '0' && *p <= '9') || *p == '.' || *p == 'e' || *p == 'E' || *p == '+' || *p == '-') {
        p++;
    }
    return p > s ? p : NULL;
}

static int valid_json(const char *s)
{
    const char *e = value(s);
    return e && *ws(e) == '\0';
}

static void build_doc(jbuf_t *j)
{
    jb_obj_begin(j, NULL);
    jb_str(j, "name", "SDR7B \"radio\"\n");
    jb_int(j, "vfo", 100500000);
    jb_num(j, "dbfs", -42.25, 1);
    jb_num(j, "nan", NAN, 2);
    jb_bool(j, "stereo", true);
    jb_str(j, "null", NULL);
    jb_obj_begin(j, "rds");
    jb_str(j, "ps", "RADYO 1 ");
    jb_str(j, "rt", "Şarkı - Türkçe ğüşiöç");
    jb_obj_end(j);
    jb_arr_begin(j, "list");
    for (int i = 0; i < 5; i++) {
        jb_obj_begin(j, NULL);
        jb_int(j, "i", i);
        jb_str(j, "s", "x\ty");
        jb_obj_end(j);
    }
    jb_arr_end(j);
    jb_arr_begin(j, "empty");
    jb_arr_end(j);
    jb_obj_end(j);
}

static void test_json_writer(void)
{
    char buf[1024];
    jbuf_t j;
    jb_init(&j, buf, sizeof(buf));
    build_doc(&j);
    CHECK(!j.overflow, "no overflow in 1 KB");
    CHECK(valid_json(buf), "valid JSON: %s", buf);
    CHECK(strstr(buf, "\"name\":\"SDR7B \\\"radio\\\"\\n\""), "escaped string: %s", buf);
    CHECK(strstr(buf, "\"vfo\":100500000"), "int");
    CHECK(strstr(buf, "\"dbfs\":-42.2") || strstr(buf, "\"dbfs\":-42.3"), "number");
    CHECK(strstr(buf, "\"nan\":null"), "NaN -> null");
    CHECK(strstr(buf, "\"null\":null"), "NULL string -> null");
    CHECK(strstr(buf, "Şarkı - Türkçe ğüşiöç"), "UTF-8 kept");
    CHECK(strstr(buf, "\"empty\":[]"), "empty array");
    CHECK(strstr(buf, "{\"i\":0,\"s\":\"x\\ty\"},{\"i\":1"), "array of objects with commas");
    const size_t full = strlen(buf);

    /* every smaller buffer: valid JSON, overflow flagged, never longer than the buffer */
    int bad = 0, flagged = 0;
    for (size_t cap = 3; cap < full + 1; cap++) { /* 3 = "{}" and the NUL */
        char small[1024];
        memset(small, 'Z', sizeof(small));
        jb_init(&j, small, cap);
        build_doc(&j);
        if (!valid_json(small)) {
            if (bad++ < 3) {
                printf("    invalid at cap %zu: %s\n", cap, small);
            }
        }
        if (j.overflow) {
            flagged++;
        }
        if (strlen(small) >= cap || small[cap] != 'Z') {
            bad++;
        }
    }
    CHECK(bad == 0, "cut documents are valid JSON and stay in the buffer (%d bad)", bad);
    CHECK(flagged == (int)(full + 1 - 3), "overflow flagged for every short buffer (%d of %zu)", flagged, full - 2);
    jb_init(&j, buf, 2);
    build_doc(&j);
    CHECK(j.overflow && buf[0] == '\0', "too small for {}: empty and flagged");
    jb_init(&j, buf, full + 1);
    build_doc(&j);
    CHECK(!j.overflow && strlen(buf) == full, "exact size fits");

    /* top-level array */
    jb_init(&j, buf, sizeof(buf));
    jb_arr_begin(&j, NULL);
    jb_int(&j, NULL, 1);
    jb_int(&j, NULL, -2);
    jb_str(&j, NULL, "a");
    jb_arr_end(&j);
    CHECK(!strcmp(buf, "[1,-2,\"a\"]"), "array values: %s", buf);
}

static void test_escape(void)
{
    char b[64];
    json_escape(b, sizeof(b), "a\"b\\c\x01\x1f\x7f");
    CHECK(!strcmp(b, "a\\\"b\\\\c\\u0001\\u001f\\u007f"), "control chars: %s", b);
    json_escape(b, sizeof(b), "\xff\xfe ok \xc3");
    CHECK(!strcmp(b, "?? ok ?"), "invalid UTF-8 -> ?: %s", b);
    json_escape(b, sizeof(b), "\xe2\x82\xac");
    CHECK(!strcmp(b, "\xe2\x82\xac"), "3-byte UTF-8 kept");
    /* truncation never splits */
    char t[5];
    size_t n = json_escape(t, sizeof(t), "ab\"c");
    CHECK(n == 4 && !strcmp(t, "ab\\\""), "escape fits exactly: %s", t);
    n = json_escape(t, 4, "ab\"c");
    CHECK(n == 2 && !strcmp(t, "ab"), "escape not split: %s", t);
    n = json_escape(t, 3, "a\xc3\xa7");
    CHECK(n == 1 && !strcmp(t, "a"), "UTF-8 char not split: %zu", n);
    n = json_escape(t, 1, "abc");
    CHECK(n == 0 && t[0] == '\0', "cap 1");
}

static void test_url(void)
{
    char s[64];
    strcpy(s, "a%20b+c%2Bd%zz%4");
    url_decode(s);
    CHECK(!strcmp(s, "a b c+d%zz%4"), "decode: %s", s);
    strcpy(s, "x%00y");
    url_decode(s);
    CHECK(!strcmp(s, "xy"), "no NUL inside: %s", s);
    strcpy(s, "%C5%9Fark%C4%B1");
    url_decode(s);
    CHECK(!strcmp(s, "şarkı"), "UTF-8 decode: %s", s);

    char v[16];
    long n;
    const char *q = "op=tune&a=100500000&s=Radyo%20Bir&flag&neg=-5&hex=0x1F&empty=";
    CHECK(query_get(q, "op", v, sizeof(v)) && !strcmp(v, "tune"), "op");
    CHECK(query_get(q, "s", v, sizeof(v)) && !strcmp(v, "Radyo Bir"), "decoded value: %s", v);
    CHECK(query_get(q, "flag", v, sizeof(v)) && v[0] == '\0', "key without value");
    CHECK(!query_get(q, "missing", v, sizeof(v)), "missing key");
    CHECK(!query_get(q, "o", v, sizeof(v)), "prefix is not a key");
    CHECK(query_get_int(q, "a", &n) && n == 100500000, "int");
    CHECK(query_get_int(q, "neg", &n) && n == -5, "negative");
    CHECK(query_get_int(q, "hex", &n) && n == 31, "hex");
    CHECK(!query_get_int(q, "s", &n), "not a number");
    CHECK(!query_get_int(q, "empty", &n), "empty is not a number");
    CHECK(query_get("?x=1", "x", v, sizeof(v)) && !strcmp(v, "1"), "leading ?");
    char tiny[4];
    CHECK(query_get(q, "s", tiny, sizeof(tiny)) && !strcmp(tiny, "Rad"), "value cut to the buffer: %s", tiny);
    CHECK(!query_get(NULL, "x", v, sizeof(v)), "NULL query");
}

int main(void)
{
    test_json_writer();
    test_escape();
    test_url();
    printf("%s: %d passed, %d failed\n", g_fail ? "FAIL" : "OK", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
