/*
 * Host tests of the Audio CD play logic (main/cd_plan.c): track lookup, play order (shuffle, repeat off / all / one,
 * data tracks), the segment map across gapless track changes, de-emphasis response, MusicBrainz disc ID.
 *
 * cc -O2 -Wall -I ../../main test_cd_plan.c ../../main/cd_plan.c -lm -o test_cd_plan && ./test_cd_plan
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "cd_plan.h"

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

/* tracks at the given LBAs, last one ends at leadout; data[i] marks data tracks */
static void make_disc(cd_disc_t *d, const uint32_t *lba, const bool *data, int n, uint32_t leadout)
{
    memset(d, 0, sizeof(*d));
    d->count = n;
    d->leadout = leadout;
    for (int i = 0; i < n; i++) {
        d->t[i].number = (uint8_t)(i + 1);
        d->t[i].audio = !(data && data[i]);
        d->t[i].lba = lba[i];
        d->t[i].end_lba = i + 1 < n ? lba[i + 1] : leadout;
        d->t[i].session = 1;
    }
}

static void test_disc(void)
{
    /* MusicBrainz documentation example: offsets 150 15363 32314 46592 63414 80489, lead-out 95462 */
    static const uint32_t lba[] = {0, 15213, 32164, 46442, 63264, 80339};
    cd_disc_t d;
    make_disc(&d, lba, NULL, 6, 95312);
    char id[CD_DISCID_LEN + 1], toc[CD_TOC_STR_MAX];
    CHECK(cd_discid(&d, id, toc, sizeof(toc)) == 6, "disc id tracks");
    CHECK(!strcmp(id, "49HHV7Eb8UKF3aQiNmu1GR8vKTY-"), "disc id %s", id);
    CHECK(!strcmp(toc, "1+6+95462+150+15363+32314+46592+63414+80489"), "toc %s", toc);

    CHECK(cd_track_at(&d, 0) == 0, "at 0");
    CHECK(cd_track_at(&d, 15212) == 0, "at end of 1");
    CHECK(cd_track_at(&d, 15213) == 1, "at 2");
    CHECK(cd_track_at(&d, 95311) == 5, "last sector");
    CHECK(cd_track_at(&d, 95312) == -1, "lead-out");
    CHECK(cd_track_len(&d, 0) == 15213, "len");
    CHECK(cd_audio_sectors(&d) == 95312, "total");
    CHECK(cd_track_by_number(&d, 4) == 3, "by number");

    /* Enhanced CD: data track in session 2, the ID leaves it out (lead-out = its start - 11400) */
    static const uint32_t lba2[] = {0, 15213, 32164, 46442, 63264, 80339, 95312 + 11400};
    static const bool data2[] = {0, 0, 0, 0, 0, 0, 1};
    cd_disc_t e;
    make_disc(&e, lba2, data2, 7, 95312 + 11400 + 20000);
    e.t[5].end_lba = 95312; /* session lead-out */
    CHECK(cd_discid(&e, id, NULL, 0) == 6, "enhanced tracks");
    CHECK(!strcmp(id, "49HHV7Eb8UKF3aQiNmu1GR8vKTY-"), "enhanced id %s", id);
    CHECK(cd_audio_count(&e) == 6, "audio count");
    CHECK(cd_track_at(&e, 95312 + 10) == -1, "session gap is no track");

    /* data-only disc */
    static const uint32_t lba3[] = {0};
    static const bool data3[] = {1};
    cd_disc_t f;
    make_disc(&f, lba3, data3, 1, 300000);
    CHECK(cd_discid(&f, id, NULL, 0) == 0, "data disc has no id");
    CHECK(cd_first_audio(&f) == -1, "no audio");
}

static void test_order(void)
{
    static const uint32_t lba[] = {0, 1000, 2000, 3000, 4000};
    static const bool data[] = {1, 0, 0, 0, 0}; /* mixed mode: track 1 is data */
    cd_disc_t d;
    make_disc(&d, lba, data, 5, 5000);
    cd_order_t o;
    cd_order_init(&o, &d, false, CD_REPEAT_OFF, 1, -1);
    CHECK(o.n == 4, "audio tracks in order %d", o.n);
    CHECK(cd_first_audio(&d) == 1, "first audio");
    CHECK(cd_order_next(&o, 1, false) == 2, "next");
    CHECK(cd_order_next(&o, 4, false) == -1, "end stops");
    CHECK(cd_order_next(&o, 4, true) == 1, "next button wraps");
    CHECK(cd_order_next(&o, 0, false) == 1, "from the data track");
    CHECK(cd_order_prev(&o, 2) == 1, "prev");
    CHECK(cd_order_prev(&o, 1) == 1, "prev at first");

    cd_order_init(&o, &d, false, CD_REPEAT_ALL, 1, -1);
    CHECK(cd_order_next(&o, 4, false) == 1, "repeat all wraps");
    CHECK(cd_order_prev(&o, 1) == 4, "repeat all prev wraps");

    cd_order_init(&o, &d, false, CD_REPEAT_ONE, 1, -1);
    CHECK(cd_order_next(&o, 3, false) == 3, "repeat one");
    CHECK(cd_order_next(&o, 3, true) == 4, "next button leaves repeat one");

    /* shuffle: a permutation of the audio tracks, the current one first, the same for the same seed */
    for (uint32_t seed = 1; seed < 200; seed++) {
        cd_order_init(&o, &d, true, CD_REPEAT_OFF, seed, 3);
        int seen[5] = {0};
        bool ok = o.n == 4 && o.order[0] == 3;
        for (int i = 0; i < o.n; i++) {
            ok &= o.order[i] >= 1 && o.order[i] <= 4 && !seen[o.order[i]]++;
        }
        CHECK(ok, "shuffle permutation seed %u", (unsigned)seed);
        /* walking it visits all, then stops */
        int idx = o.order[0], steps = 0;
        while (idx >= 0 && steps < 10) {
            idx = cd_order_next(&o, idx, false);
            steps++;
        }
        CHECK(steps == 4, "shuffle walk %d", steps);
    }
    cd_order_t a, b;
    cd_order_init(&a, &d, true, CD_REPEAT_OFF, 42, -1);
    cd_order_init(&b, &d, true, CD_REPEAT_OFF, 42, -1);
    CHECK(!memcmp(a.order, b.order, sizeof(a.order)), "same seed same order");
    /* over many seeds every track comes first sometimes */
    int first[5] = {0};
    for (uint32_t seed = 1; seed < 400; seed++) {
        cd_order_init(&a, &d, true, CD_REPEAT_OFF, seed * 2654435761u, -1);
        first[a.order[0]]++;
    }
    CHECK(first[1] > 40 && first[2] > 40 && first[3] > 40 && first[4] > 40, "shuffle spread %d %d %d %d", first[1],
          first[2], first[3], first[4]);
}

static void test_segs(void)
{
    cd_segs_t q;
    cd_segs_reset(&q);
    int idx;
    uint32_t lba;
    CHECK(!cd_segs_locate(&q, 0, &idx, &lba), "empty");
    /* track 0 from LBA 100 (a seek into it), then gapless track 1 from 1000 after 900 sectors */
    cd_segs_push(&q, 0, 100, 0, 0);
    cd_segs_push(&q, 1, 1000, 900ull * CD_FRAMES_PER_SECTOR, 0);
    CHECK(cd_segs_locate(&q, 0, &idx, &lba) && idx == 0 && lba == 100, "start");
    CHECK(cd_segs_locate(&q, 588 * 10 + 5, &idx, &lba) && idx == 0 && lba == 110, "in 0: %d %u", idx, lba);
    CHECK(cd_segs_locate(&q, 900ull * 588 - 1, &idx, &lba) && idx == 0 && lba == 999, "last of 0: %u", lba);
    CHECK(cd_segs_locate(&q, 900ull * 588, &idx, &lba) && idx == 1 && lba == 1000, "first of 1");
    /* repeat one: the same track again */
    cd_segs_push(&q, 1, 1000, 1800ull * 588, 0);
    CHECK(cd_segs_locate(&q, 1800ull * 588 + 588, &idx, &lba) && idx == 1 && lba == 1001, "repeat");
    /* full: oldest dropped only once played past */
    cd_segs_reset(&q);
    for (int i = 0; i < CD_SEGS; i++) {
        CHECK(cd_segs_push(&q, i, (uint32_t)i * 10, (uint64_t)i * 100, 0), "push %d", i);
    }
    CHECK(!cd_segs_push(&q, 99, 0, 99999, 50), "full, nothing played past");
    CHECK(cd_segs_push(&q, 99, 0, 99999, 150), "full, first over");
    CHECK(q.n == CD_SEGS && q.s[0].idx == 1 && q.s[CD_SEGS - 1].idx == 99, "dropped the oldest");
}

static void test_deemph(void)
{
    const float g0 = cd_deemph_gain_db(20.0f);
    const float g1k = cd_deemph_gain_db(1000.0f);
    const float g10k = cd_deemph_gain_db(10000.0f);
    const float g16k = cd_deemph_gain_db(16000.0f);
    /* analogue (1 + s*15us) / (1 + s*50us) */
    float ref[3];
    const float f[3] = {1000.0f, 10000.0f, 16000.0f};
    for (int i = 0; i < 3; i++) {
        const double w = 2 * M_PI * f[i];
        ref[i] = (float)(10 * log10((1 + pow(w * 15e-6, 2)) / (1 + pow(w * 50e-6, 2))));
    }
    CHECK(fabsf(g0) < 0.02f, "DC %.3f", g0);
    CHECK(fabsf(g1k - ref[0]) < 0.08f, "1k %.3f vs %.3f", g1k, ref[0]);
    CHECK(fabsf(g10k - ref[1]) < 0.08f, "10k %.3f vs %.3f", g10k, ref[1]);
    CHECK(fabsf(g16k - ref[2]) < 0.08f, "16k %.3f vs %.3f", g16k, ref[2]);
    /* the filter itself: a full-scale 10 kHz tone comes out ~ -8 dB, DC unchanged, no overflow */
    int16_t buf[2 * 4410];
    for (int i = 0; i < 4410; i++) {
        buf[2 * i] = (int16_t)(32000 * sin(2 * M_PI * 10000.0 * i / CD_RATE));
        buf[2 * i + 1] = 10000;
    }
    cd_deemph_t s;
    cd_deemph_reset(&s);
    cd_deemph_run(&s, buf, 4410);
    double e = 0;
    for (int i = 2205; i < 4410; i++) {
        e += (double)buf[2 * i] * buf[2 * i];
    }
    const double db = 10 * log10(e / 2205 / (32000.0 * 32000.0 / 2));
    CHECK(fabs(db - g10k) < 0.2, "10 kHz through the filter %.2f dB", db);
    CHECK(buf[2 * 4409 + 1] > 9990 && buf[2 * 4409 + 1] < 10010, "DC %d", buf[2 * 4409 + 1]);
}

int main(void)
{
    test_disc();
    test_order();
    test_segs();
    test_deemph();
    printf("cd_plan: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
