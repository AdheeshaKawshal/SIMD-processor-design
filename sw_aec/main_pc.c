/*
 * PC test: run the C Q1.15 LMS (and detector) on exported data and compare with the golden results.
 *
 *   main_pc [--round even|up] [--gshift N] [--data DIR] [--dtd] [--brief] [--out-e FILE]
 *
 *   --round even   round half to even (what the Python model does)  -> bit-exact with Python when gshift = 0
 *   --round up     round half up (the cheap hardware choice)
 *   --gshift N     drop N bits of g = mu*e before it is multiplied by x (0 = keep it whole, 15 = Q1.15)
 *   --data DIR     directory written by export_golden.py or make_audio_data.py (default "data")
 *   --dtd          drive the filter with the C double-talk detector instead of the exported freeze flags
 *   --brief        one line of results
 *   --out-e FILE   write the filter output e[n] (Q1.15 integers, one per line)
 *
 * The C detector is always run and its flags are compared with the exported flags.
 *
 * Metrics
 *   tap mismatch    |w - h| / |h|             (only when the filter is as long as the simulated room)
 *   orig ERLE       power(d) / power(e)       (the Python metric: capped by the near-end speech in d)
 *   echo ERLE       power(echo) / power(echo - y)   how much of the echo itself is cancelled
 * With SINGLE_TALK_END in params.txt the run is split: far end alone before it, both talking after it.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lms.h"
#include "dtd.h"
#include "suppress.h"
#include "dual.h"

typedef struct {
    int    n, fs, taps, room_taps, pe_count, mu_q15, single_end;
    int    dtd_num, dtd_den, dtd_window, dtd_hangover, dtd_floor;
    double py_mismatch, py_erle, py_echo_end, py_echo_single;
} params_t;

static int read_params(const char *dir, params_t *p)
{
    char path[512], key[64];
    double val;
    FILE *f;

    snprintf(path, sizeof path, "%s/params.txt", dir);
    f = fopen(path, "r");
    if (!f) { fprintf(stderr, "cannot open %s\n", path); return -1; }

    memset(p, 0, sizeof *p);
    p->py_mismatch = p->py_erle = p->py_echo_end = p->py_echo_single = NAN;
    while (fscanf(f, "%63s %lf", key, &val) == 2) {
        if      (!strcmp(key, "N"))                    p->n = (int)val;
        else if (!strcmp(key, "FS"))                   p->fs = (int)val;
        else if (!strcmp(key, "TAPS"))                 p->taps = (int)val;
        else if (!strcmp(key, "ROOM_TAPS"))            p->room_taps = (int)val;
        else if (!strcmp(key, "PE_COUNT"))             p->pe_count = (int)val;
        else if (!strcmp(key, "MU_Q15"))               p->mu_q15 = (int)val;
        else if (!strcmp(key, "SINGLE_TALK_END"))      p->single_end = (int)val;
        else if (!strcmp(key, "DTD_THR_NUM"))          p->dtd_num = (int)val;
        else if (!strcmp(key, "DTD_THR_DEN"))          p->dtd_den = (int)val;
        else if (!strcmp(key, "DTD_WINDOW"))           p->dtd_window = (int)val;
        else if (!strcmp(key, "DTD_HANGOVER"))         p->dtd_hangover = (int)val;
        else if (!strcmp(key, "DTD_FLOOR"))            p->dtd_floor = (int)val;     /* optional, 0 when absent */
        else if (!strcmp(key, "PY_TAP_MISMATCH_MIT"))  p->py_mismatch = val < 0 ? NAN : val;
        else if (!strcmp(key, "PY_ERLE_MIT_FINAL"))    p->py_erle = val;
        else if (!strcmp(key, "PY_ECHO_ERLE_END"))     p->py_echo_end = val < -900 ? NAN : val;
        else if (!strcmp(key, "PY_ECHO_ERLE_SINGLE"))  p->py_echo_single = val < -900 ? NAN : val;
    }
    fclose(f);
    if (p->room_taps == 0) p->room_taps = p->taps;
    if (p->single_end <= 0 || p->single_end >= p->n) p->single_end = 0;      /* no split */
    return 0;
}

static int16_t *read_int16(const char *dir, const char *name, int count)
{
    char path[512];
    snprintf(path, sizeof path, "%s/%s", dir, name);
    FILE *f = fopen(path, "r");
    if (!f) { fprintf(stderr, "cannot open %s\n", path); return NULL; }

    int16_t *a = malloc((size_t)count * sizeof(int16_t));
    for (int i = 0; i < count; i++) {
        int v;
        if (fscanf(f, "%d", &v) != 1) { fprintf(stderr, "%s: short file at %d\n", path, i); fclose(f); free(a); return NULL; }
        a[i] = (int16_t)v;
    }
    fclose(f);
    return a;
}

static double *read_double(const char *dir, const char *name, int count)
{
    char path[512];
    snprintf(path, sizeof path, "%s/%s", dir, name);
    FILE *f = fopen(path, "r");
    if (!f) { fprintf(stderr, "cannot open %s\n", path); return NULL; }

    double *a = malloc((size_t)count * sizeof(double));
    for (int i = 0; i < count; i++)
        if (fscanf(f, "%lf", &a[i]) != 1) { fprintf(stderr, "%s: short file\n", path); fclose(f); free(a); return NULL; }
    fclose(f);
    return a;
}

/* mean over the last second before `end` of a windowed power ratio (win 800, hop 200), as in the Python script.
 *   ref == NULL : power(d) / power(e)                 the original ERLE
 *   ref != NULL : power(ref) / power(ref - y)         echo ERLE, ref = the true echo */
static double last_second_ratio_db(const int16_t *d, const int16_t *e, const double *ref, const int16_t *y,
                                   int n, int end, int fs)
{
    const int win = 800, hop = 200;
    double *out = malloc((size_t)n * sizeof(double));
    for (int i = 0; i < n; i++) out[i] = NAN;

    for (int k = win; k < n; k += hop) {
        double num = 0.0, den = 0.0;
        for (int i = k - win; i < k; i++) {
            if (ref) {
                double r = ref[i], res = ref[i] - y[i] / 32768.0;
                num += r * r;
                den += res * res;
            } else {
                double dv = d[i] / 32768.0, ev = e[i] / 32768.0;
                num += dv * dv;
                den += ev * ev;
            }
        }
        num /= win;
        den = den / win + 1e-12;
        if (num < 1e-8) continue;
        for (int i = k - hop; i < k; i++) out[i] = 10.0 * log10(num / den);
    }

    double sum = 0.0;
    int cnt = 0;
    for (int i = end - fs; i < end; i++)
        if (i >= 0 && !isnan(out[i])) { sum += out[i]; cnt++; }
    free(out);
    return cnt ? sum / cnt : NAN;
}

static int bits_for(int64_t v)
{
    return v ? (int)floor(log2((double)v)) + 2 : 1;      /* including the sign bit */
}

/* "n/a" instead of "nan" when a value does not exist (e.g. no single-talk phase, filter shorter than the room) */
static void fmt_val(char *buf, size_t n, double v, int width, int prec)
{
    if (isnan(v)) snprintf(buf, n, "%*s", width, "n/a");
    else          snprintf(buf, n, "%*.*f", width, prec, v);
}

static void print_pair(const char *label, double c, double py)
{
    char a[32], b[32];
    fmt_val(a, sizeof a, c, 12, 4);
    fmt_val(b, sizeof b, py, 12, 4);
    printf("  %-28s %s  %s\n", label, a, b);
}

int main(int argc, char **argv)
{
    round_mode_t rnd = RND_HALF_EVEN;
    int g_shift = 0, brief = 0, use_dtd = 0, mu_override = 0;
    int mu_init = 0, do_sup = 0, sup_low = -1, sup_ratio = -1;   /* step-size schedule and residual echo suppressor, off by default */
    int dtd_thr = 0, dtd_hang = -1, dtd_win = -1;    /* detector overrides: threshold in thousandths, hangover and window in samples */
    int wide_frac = 0, do_dual = 0, dual_free_bg = 0, dual_pct = 60, dual_shift = 10;   /* wide weights, two-filter scheme */
    double ramp_sec = 0.0;
    const char *dir = "data", *out_e = NULL, *out_sup = NULL, *out_gain = NULL, *out_w = NULL;

    for (int i = 1; i < argc; i++) {
        if      (!strcmp(argv[i], "--round") && i + 1 < argc) {
            i++;
            if      (!strcmp(argv[i], "even")) rnd = RND_HALF_EVEN;
            else if (!strcmp(argv[i], "up"))   rnd = RND_HALF_UP;
            else { fprintf(stderr, "--round needs even or up\n"); return 2; }
        }
        else if (!strcmp(argv[i], "--gshift") && i + 1 < argc) g_shift = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--mu")     && i + 1 < argc) mu_override = atoi(argv[++i]);   /* Q1.15 integer */
        else if (!strcmp(argv[i], "--mu-init") && i + 1 < argc) mu_init = atoi(argv[++i]);      /* Q1.15 integer */
        else if (!strcmp(argv[i], "--mu-ramp") && i + 1 < argc) ramp_sec = atof(argv[++i]);     /* seconds */
        else if (!strcmp(argv[i], "--dtd-thr") && i + 1 < argc) dtd_thr = atoi(argv[++i]);     /* T * 1000 */
        else if (!strcmp(argv[i], "--dtd-hang") && i + 1 < argc) dtd_hang = atoi(argv[++i]);   /* samples */
        else if (!strcmp(argv[i], "--dtd-win") && i + 1 < argc) dtd_win = atoi(argv[++i]);     /* samples */
        else if (!strcmp(argv[i], "--wide")  && i + 1 < argc)   wide_frac = atoi(argv[++i]);    /* weight fraction bits (16..30) */
        else if (!strcmp(argv[i], "--dual"))                    do_dual = 1;                    /* foreground / background filters */
        else if (!strcmp(argv[i], "--dual-always"))             dual_free_bg = 1;               /* background never frozen */
        else if (!strcmp(argv[i], "--dual-shift") && i + 1 < argc) dual_shift = atoi(argv[++i]); /* error power smoothing, 2^N samples */
        else if (!strcmp(argv[i], "--dual-pct") && i + 1 < argc) dual_pct = atoi(argv[++i]);    /* copy when pb < pct% of pf */
        else if (!strcmp(argv[i], "--suppress"))                do_sup = 1;
        else if (!strcmp(argv[i], "--sup-low") && i + 1 < argc) sup_low = atoi(argv[++i]);      /* lowest gain, Q1.15 */
        else if (!strcmp(argv[i], "--sup-ratio") && i + 1 < argc) sup_ratio = atoi(argv[++i]);  /* e must be this many times quieter than y */
        else if (!strcmp(argv[i], "--out-sup") && i + 1 < argc) out_sup = argv[++i];
        else if (!strcmp(argv[i], "--out-gain") && i + 1 < argc) out_gain = argv[++i];   /* suppressor gain per sample, Q1.15 */
        else if (!strcmp(argv[i], "--out-w")  && i + 1 < argc) out_w = argv[++i];        /* final weights, Q1.15 integers */
        else if (!strcmp(argv[i], "--data")   && i + 1 < argc) dir = argv[++i];
        else if (!strcmp(argv[i], "--out-e")  && i + 1 < argc) out_e = argv[++i];
        else if (!strcmp(argv[i], "--brief"))                  brief = 1;
        else if (!strcmp(argv[i], "--dtd"))                    use_dtd = 1;
        else { fprintf(stderr, "usage: %s [--round even|up] [--gshift N] [--data DIR] [--dtd] [--brief] [--out-e FILE]\n", argv[0]); return 2; }
    }

    params_t p;
    if (read_params(dir, &p)) return 2;
    if (mu_override > 0) p.mu_q15 = mu_override;     /* the golden results then no longer apply: expect "differs" */
    if (dtd_thr > 0)     { p.dtd_num = dtd_thr; p.dtd_den = 1000; }     /* ditto: the exported flags no longer apply */
    if (dtd_hang >= 0)   p.dtd_hangover = dtd_hang;
    if (dtd_win >= 0)    p.dtd_window = dtd_win;

    int16_t *x = read_int16(dir, "x_q.txt", p.n);
    int16_t *d = read_int16(dir, "d_q.txt", p.n);
    int16_t *fz = read_int16(dir, "freeze.txt", p.n);
    int16_t *y_ref = read_int16(dir, "y_mit.txt", p.n);
    int16_t *e_ref = read_int16(dir, "e_mit.txt", p.n);
    int16_t *w_ref = read_int16(dir, "w_mit.txt", p.taps);
    double  *h = read_double(dir, "h_true.txt", p.room_taps);
    double  *echo = read_double(dir, "echo.txt", p.n);
    if (!x || !d || !fz || !y_ref || !e_ref || !w_ref || !h || !echo) return 2;

    int16_t *y = malloc((size_t)p.n * sizeof(int16_t));
    int16_t *e = malloc((size_t)p.n * sizeof(int16_t));

    /* ---- the C double-talk detector, checked against the exported flags ---- */
    int16_t *fz_c = malloc((size_t)p.n * sizeof(int16_t));
    int dtd_bad = 0, dtd_first = -1, dtd_frozen = 0, dtd_frozen_single = 0;
    {
        static dtd_t dtd;
        if (dtd_init(&dtd, p.dtd_window, p.dtd_hangover, p.dtd_num, p.dtd_den, p.dtd_floor)) {
            fprintf(stderr, "bad detector settings in params.txt (re-run the export script)\n");
            return 2;
        }
        for (int k = 0; k < p.n; k++) {
            fz_c[k] = (int16_t)dtd_step(&dtd, x[k], d[k]);
            dtd_frozen += fz_c[k];
            if (p.single_end && k < p.single_end) dtd_frozen_single += fz_c[k];
            if (fz_c[k] != fz[k]) { if (dtd_first < 0) dtd_first = k; dtd_bad++; }
        }
    }
    const int16_t *freeze_used = use_dtd ? fz_c : fz;

    lms_t f;
    if (lms_init(&f, p.taps, p.pe_count, p.mu_q15, g_shift, rnd)) { fprintf(stderr, "init failed (bad gshift?)\n"); return 2; }
    if (wide_frac > 0 && lms_enable_wide(&f, wide_frac)) { fprintf(stderr, "--wide needs 16 to 30 fraction bits\n"); return 2; }

    static dual_t du;                                /* used with --dual; f then only holds the final foreground weights */
    if (do_dual) {
        if (dual_init(&du, p.taps, p.pe_count, p.mu_q15, g_shift, rnd, wide_frac)) { fprintf(stderr, "dual init failed\n"); return 2; }
        du.copy_num = dual_pct;
        du.copy_den = 100;
        du.pow_shift = dual_shift;
    }

    /* step size: starts at mu_init and falls linearly to the final mu over ramp_sec seconds (the ARM sets mu per sample) */
    const int mu_final = p.mu_q15;
    const int ramp = (mu_init > 0 && ramp_sec > 0.0) ? (int)(ramp_sec * p.fs) : 0;

    suppress_t sup;
    suppress_init(&sup);
    if (sup_low >= 0)   sup.g_low = sup_low;
    if (sup_ratio >= 0) sup.ratio = sup_ratio;
    int16_t *out_s = malloc((size_t)p.n * sizeof(int16_t));
    int16_t *gain_log = malloc((size_t)p.n * sizeof(int16_t));
    uint64_t sup_single = 0, sup_double = 0;            /* attenuated samples before / after the near end joins */

    for (int k = 0; k < p.n; k++) {
        if (ramp > 0 && k < ramp)
            f.mu_q15 = mu_init + (int)(((int64_t)(mu_final - mu_init) * k) / ramp);
        else
            f.mu_q15 = mu_final;

        if (do_dual)
            dual_step(&du, x[k], d[k], dual_free_bg ? 0 : freeze_used[k], &y[k], &e[k]);
        else
            lms_step(&f, x[k], d[k], freeze_used[k], &y[k], &e[k]);

        uint64_t before = sup.attenuated;
        out_s[k] = do_sup ? suppress_step(&sup, e[k], y[k]) : e[k];
        gain_log[k] = (int16_t)(do_sup ? suppress_gain_q15(&sup) : 32767);
        if (do_sup && sup.attenuated != before) {
            if (p.single_end && k >= p.single_end) sup_double++; else sup_single++;
        }
    }

    if (out_sup) {
        FILE *fo = fopen(out_sup, "w");
        if (!fo) { fprintf(stderr, "cannot write %s\n", out_sup); return 2; }
        for (int k = 0; k < p.n; k++) fprintf(fo, "%d\n", out_s[k]);
        fclose(fo);
    }

    if (do_dual) lms_copy_weights(&f, &du.fg);       /* so the weight comparison and tap mismatch use the output filter */

    if (out_w) {
        FILE *fo = fopen(out_w, "w");
        if (!fo) { fprintf(stderr, "cannot write %s\n", out_w); return 2; }
        for (int i = 0; i < p.taps; i++) fprintf(fo, "%d\n", f.w[i]);
        fclose(fo);
    }

    if (out_gain) {
        FILE *fo = fopen(out_gain, "w");
        if (!fo) { fprintf(stderr, "cannot write %s\n", out_gain); return 2; }
        for (int k = 0; k < p.n; k++) fprintf(fo, "%d\n", gain_log[k]);
        fclose(fo);
    }

    if (out_e) {
        FILE *fo = fopen(out_e, "w");
        if (!fo) { fprintf(stderr, "cannot write %s\n", out_e); return 2; }
        for (int k = 0; k < p.n; k++) fprintf(fo, "%d\n", e[k]);
        fclose(fo);
    }

    /* ---- compare with the golden results ---- */
    int bad_y = 0, bad_e = 0, bad_w = 0, first_y = -1, first_e = -1;
    for (int k = 0; k < p.n; k++) {
        if (y[k] != y_ref[k]) { if (first_y < 0) first_y = k; bad_y++; }
        if (e[k] != e_ref[k]) { if (first_e < 0) first_e = k; bad_e++; }
    }
    for (int i = 0; i < p.taps; i++)
        if (f.w[i] != w_ref[i]) bad_w++;
    int exact = (bad_y == 0 && bad_e == 0 && bad_w == 0);

    /* ---- metrics ---- */
    double mismatch = NAN;
    if (p.room_taps == p.taps) {
        double num = 0.0, den = 0.0;
        for (int i = 0; i < p.taps; i++) {
            double diff = f.w[i] / 32768.0 - h[i];
            num += diff * diff;
            den += h[i] * h[i];
        }
        mismatch = sqrt(num) / (sqrt(den) + 1e-9);
    }
    double erle_orig = last_second_ratio_db(d, e, NULL, NULL, p.n, p.n, p.fs);
    double echo_end  = last_second_ratio_db(NULL, NULL, echo, y, p.n, p.n, p.fs);
    double echo_sing = p.single_end ? last_second_ratio_db(NULL, NULL, echo, y, p.n, p.single_end, p.fs) : NAN;
    double lost_pct  = f.upd_nonzero ? 100.0 * (double)f.upd_lost / (double)f.upd_nonzero : 0.0;
    double g0_pct    = f.g_nonzero ? 100.0 * (double)f.g_zero / (double)f.g_nonzero : 0.0;

    if (brief) {
        char s1[32];
        fmt_val(s1, sizeof s1, echo_sing, 6, 2);
        printf("taps %3d  mu %5d/32768  round %-4s  gshift %2d | %-9s | echo ERLE: single %s end %6.2f dB | orig ERLE %5.2f | lost %5.2f%% | g->0 %5.2f%% | sat %llu/%llu/%llu | dtd flags differ %d\n",
               p.taps, p.mu_q15, rnd == RND_HALF_EVEN ? "even" : "up", g_shift,
               exact ? "bit-exact" : "differs", s1, echo_end, erle_orig, lost_pct, g0_pct,
               (unsigned long long)f.sat_y, (unsigned long long)f.sat_e, (unsigned long long)f.sat_w, dtd_bad);
    } else {
        printf("C Q1.15 LMS: %d samples, %d taps (echo path %d taps), %d lanes, mu = %d/32768, rounding = %s, g narrowed by %d bits\n",
               p.n, p.taps, p.room_taps, p.pe_count, p.mu_q15, rnd == RND_HALF_EVEN ? "half even" : "half up", g_shift);
        printf("\ndouble-talk detector (T = %d/%d, window %d, hangover %d, floor %d): %d of %d samples frozen (%.1f%%)\n",
               p.dtd_num, p.dtd_den, p.dtd_window, p.dtd_hangover, p.dtd_floor, dtd_frozen, p.n, 100.0 * dtd_frozen / p.n);
        if (p.single_end)
            printf("  while the far end talks alone (first %d samples): %.1f%% frozen; after the near end joins: %.1f%%\n",
                   p.single_end, 100.0 * dtd_frozen_single / p.single_end,
                   100.0 * (dtd_frozen - dtd_frozen_single) / (p.n - p.single_end));
        printf("  freeze flags differing from the exported ones: %d of %d", dtd_bad, p.n);
        if (dtd_first >= 0) printf("  (first at n = %d)", dtd_first);
        printf("\n  the filter below uses the %s flags\n", use_dtd ? "C detector's" : "exported");

        printf("\ncompared with the golden results (Python reference = half even, g not narrowed)\n");
        printf("  y[n]      : %d of %d differ", bad_y, p.n);   if (first_y >= 0) printf("  (first at n = %d)", first_y);  printf("\n");
        printf("  e[n]      : %d of %d differ", bad_e, p.n);   if (first_e >= 0) printf("  (first at n = %d)", first_e);  printf("\n");
        printf("  final w   : %d of %d differ\n", bad_w, p.taps);

        printf("\nmetrics                                   C        reference\n");
        print_pair("tap mismatch", mismatch, p.py_mismatch);
        print_pair("orig ERLE (d vs e), dB", erle_orig, p.py_erle);
        print_pair("echo ERLE at end, dB", echo_end, p.py_echo_end);
        if (p.single_end) print_pair("echo ERLE, far end alone, dB", echo_sing, p.py_echo_single);

        printf("\nnumeric events\n");
        printf("  saturated: y %llu, e %llu, w %llu\n",
               (unsigned long long)f.sat_y, (unsigned long long)f.sat_e, (unsigned long long)f.sat_w);
        printf("  samples where g = mu*e became 0 after narrowing: %llu of %llu (%.2f%%)\n",
               (unsigned long long)f.g_zero, (unsigned long long)f.g_nonzero, g0_pct);
        printf("  tap updates with a non-zero term: %llu, rounded away to nothing: %llu (%.2f%%)\n",
               (unsigned long long)f.upd_nonzero, (unsigned long long)f.upd_lost, lost_pct);
        printf("  largest dot-product accumulator:   %lld (needs %d bits)\n", (long long)f.max_abs_acc, bits_for(f.max_abs_acc));
        printf("  largest weight-update accumulator: %lld (needs %d bits)\n", (long long)f.max_abs_upd, bits_for(f.max_abs_upd));

        if (wide_frac > 0) printf("\nwide weights: %d fraction bits\n", wide_frac);
        if (do_dual)
            printf("\ntwo filters: the background filter was copied into the foreground %llu times (copy when its error power < %d%% of the foreground's, background %s)\n",
                   (unsigned long long)du.copies, dual_pct, dual_free_bg ? "always adapts" : "frozen by the detector");
        if (ramp > 0)
            printf("\nstep size schedule: %d/32768 falling to %d/32768 over %.1f s\n", mu_init, mu_final, ramp_sec);
        if (do_sup)
            printf("residual echo suppressor on: attenuated %llu samples while the far end talks alone, %llu after the near end joins\n",
                   (unsigned long long)sup_single, (unsigned long long)sup_double);

        printf("\n%s\n", exact ? "RESULT: bit-exact match with the reference"
                              : "RESULT: differs from the reference");
    }

    int expect_exact = (rnd == RND_HALF_EVEN && g_shift == 0);
    lms_free(&f);
    if (do_dual) dual_free(&du);
    free(out_s);
    free(gain_log);
    free(fz_c);
    free(x); free(d); free(fz); free(y_ref); free(e_ref); free(w_ref); free(h); free(echo); free(y); free(e);
    return ((expect_exact && !exact) || dtd_bad) ? 1 : 0;
}
