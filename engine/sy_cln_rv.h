/* SPDX-License-Identifier: GPL-3.0-only */
/* The cleaner's own reverb (modes 2-4): a network of this project's design whose numbers are measured
 * on the development engine's reverb as a black box (renders only: cleaner/tools/measure/reverb/, PROVENANCE.md). The interface is
 * the one the engine and the app call (the names kept: hyb_rv_*).
 *
 * Per-instance state (the plugin's engine): every value the network and the shimmer
 * keep between blocks lives in sy_rv_t, a member of sy_synth (synth.h). The engine's
 * sources hold no mutable statics: the plugin's instances share nothing. */
#ifndef SY_CLN_RV_H
#define SY_CLN_RV_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* the ring's word: 32 a float; the two-part builds (HYB_MULTI) 16, a signed fixed-point word (sy_cln_rv.c q16;
 * HYB_RV_F16: the earlier 16-bit float, sign, 4-bit exponent, 11-bit mantissa, for comparisons), the ring 64 KB */
#ifndef HYB_RV_BITS
#ifdef HYB_MULTI
#define HYB_RV_BITS 16
#else
#define HYB_RV_BITS 32
#endif
#endif
#if !defined(HYB_RV_SWITCH) && !defined(HYB_RV_NOSWITCH)   /* GLO > AUDIO > REVERB: FULL / HALF */
#define HYB_RV_SWITCH 1
#endif
/* FX > SHIMMER: on REVERB HALF, its buffer the ring's second 64 KB (a float ring of 128 KB), or the lent ring's lower
 * half (HYB_RV_LEND: Bluetooth off at power-on; its state the HYB_RV_LEND_PRE bytes below the lent ring) */
#if !defined(HYB_SHIMMER) && !defined(HYB_NO_SHIMMER) && defined(HYB_RV_SWITCH) && (HYB_RV_BITS == 32 || defined(HYB_RV_LEND))
#define HYB_SHIMMER 1
#endif
#if defined(HYB_SHIMMER) && HYB_RV_BITS != 32
#ifndef HYB_RV_LEND
#error "HYB_SHIMMER on a 16-bit ring: on the lent memory only (HYB_RV_LEND)"
#endif
#define HYB_SHIM_LEND 1                 /* (the shimmer only while Bluetooth's memory is lent: the app's bt_lent) */
#define HYB_RV_LEND_PRE 1536u           /* the shimmer's state: the bytes right below the lent ring (lend_check.py) */
#endif
#ifndef HYB_SHIM_N
#define HYB_SHIM_N 8                    /* its controls: AMOUNT, LAYERS, GRAIN, TONE; 4 MODULATION (1.18C45), 5 WIDTH
                                         * (1.18C47; DIRECT before, always 0); 6 TAIL (bit 0: 0 LIMITED, 1 FREE; bits
                                         * 1-4 W GLIDE ^ 5, 1.18C47: 0 its default), 7 SWELL.  Kept defined without
                                         * HYB_SHIMMER too: rvs_t is a typedef even when the member is left out. */
#endif

struct sy_synth;                        /* synth.h: the reverb's whole state is its member rv */

/* ---- the state's sizes (sy_cln_rv.c works with these; the context embeds them) ---- */
#define RV_N 8                           /* the tank's lines */
#define RV_NB SY_BLOCK                   /* a block of the network's input (the pre-delay's pass 0 reads ahead) */
#define RV_NL (5 + RV_N)                 /* the lines: pre-delay, 4 diffusers, the tank's RV_N */
#define HBN 22                           /* (the decimator's history, frames; the interpolators' 11 half-rate frames) */
#ifndef RVQ_FADE
#define RVQ_FADE 0                       /* (16-bit words only: a fade of the gated tail; sy_cln_rv.c) */
#endif
#ifndef RV_LF
#define RV_LF 1                          /* the low-frequency path (rvbal, section 17); 0: the network alone */
#endif
#ifndef RVLF_FAST
#define RVLF_FAST 1                      /* (CPU plan P5: the LF path's arithmetic restructured, the same response;
                                          * sy_cln_rv.c) */
#endif
#define RVLF_PD 512u                     /* (the LF pre-delay's line: 23533 / 64 frames at the most) */
#define RVLF_NMAX 93                     /* the bank's modes at the most (sy_cln_rvlf.h) */
#ifndef RVS_WIDTH
#define RVS_WIDTH 1                      /* (FX > SHIMMER, WIDTH: 1.18C47; sy_cln_rv.c rvs_t) */
#endif
#define RVS_BLK (RV_NB / 2)              /* (the shimmer's block at the ring's half rate) */

/* the network's layout (the ring's lines; rv_t) */
typedef struct {
    uint32_t w, mask;                   /* the write position (frames of the network's rate), the ring's mask */
    int16_t room, half, mode, key;      /* the layout made for (room, half); key -1: none yet */
    int32_t base[RV_NL];                /* each line's place in the ring */
    int32_t len[RV_NL], dd[4];          /* (dd: the diffusers' delays in the room) */
    int32_t fl[RV_N];                   /* the tank's lines' delays (frames of the network's rate; lines 0, 1 (2, 3):
                                         * the modulated pairs, their least delay) */
    int32_t tr, tl, etr[2], etl[2];     /* the output taps (frames of the network's rate) */
    float pre, cap;                     /* the pre-delay (glided; frames at 46,875 Hz), its cap (the network's rate) */
    float lpz, z[RV_N];                 /* the colour's state, the absorption's */
    float ph;                           /* the LFO's phase (cycles); phs: set (at the first layout)
                                         * and step a frame */
    uint32_t mr;                        /* (the modulation's generator) */
    float dz[HBN], uz[2][HBN / 2];      /* HALF: the decimator's input, the interpolators' */
    uint8_t want_half, full, clear;     /* the switch: HALF asked (0: FULL, the host's default), FULL running;
                                         * clear: the ring being cleared (its part + 1) */
    uint8_t quiet;                      /* (rv_path: the fading block of a change done) */
    uint8_t w16;                        /* the ring's words 16-bit */
    uint8_t phs;
    uint32_t qr;                        /* (16-bit words: the dither's generator) */
    uint16_t qlow;                      /* (16-bit words: blocks with the input silent, the output below RVQ_GATE) */
    uint8_t qdone;                      /* (16-bit words: cleared in this silence; 2 being cleared by the gate; the
                                         * float ring's gate the same, 2: cleared by it) */
    uint8_t qfade;                      /* (the float ring's gate: the block of its fade, 1 .. RVF_FADE; 0 none) */
    uint8_t qz;                         /* (the float ring's gate: cleared, and only exact zeros in since) */
#if RVQ_FADE
    uint16_t qf;                        /* (16-bit words, RVQ_FADE: the block of the gate's fade, 1 .. RVQ_FADE; 0 none) */
#endif
} rv_t;

/* the per-block parameters (rv_par_make) */
typedef struct {
    float gin, dry, wet;                /* the send's */
    float b[RV_N], p[RV_N];             /* the absorption per line: its input's weight (the decay gain x (1 - p) x the
                                         * mixing's 1 / sqrt(RV_N)), its pole */
    float col_a;                        /* the colour's (0 off) */
    float col_kz;                       /* (its zero: -1 x kz; 1 the bilinear's, at the Nyquist rate) */
    int col_hp;
    float gfb;                          /* the feedback (modes 3, 4) */
    float pre0, pre1;                   /* the pre-delay over the block (frames of the network's rate) */
    int32_t lfo_l;                      /* the modulation's depth, whole frames (the pairs' mirrored weights) */
    int mode4;
    float t60;                          /* the mid T60 (s), -1 holding (127) */
    float gl;                           /* the wet level by decay (CP_GL) */
    float dph;                          /* the LFO's phase step a frame (cycles) */
    float gate;                         /* (16-bit words: the gate's level, steps of the output's peak) */
} rv_par;

/* the low-frequency path's state (RV_LF, sy_cln_rv.c) */
typedef struct {
    float m[RVLF_NMAX][8];              /* per mode: the pole (re, im), the weights (left re, im, right re, im), the
                                         * state (re, im) */
#if RVLF_FAST
    float cic[4][3];                    /* (the CIC's stages' last three inputs, the oldest first) */
#else
    float xh[45 + RV_NB];               /* (the CIC's history, then the block) */
#endif
    float aa[3][2], ip[2][3][2], hp[2][2];   /* (the low passes' and the high pass' states, TDF II) */
    float last[2][3];                   /* the interpolators' last samples: the oldest first; [k][2] the last) */
    float pd[RVLF_PD];
    float cz, ca, cg;                   /* the colour: state, coefficient (0 off), the high pass' gain */
    int chp;                            /* (the colour a high pass) */
    float gfb;                          /* (the feedback echo) */
    uint32_t pw;
    int n, m4, room, on;
#if RVLF_FAST
    float seg[2][11];                   /* (this block's output at the x 4 rate, a side: the last block's three last
                                         * points, then the 8 new ones; hyb_rv_run draws the straight lines between
                                         * seg[2..10] or the spline over seg[0..10]) */
#endif
} rvlf_t;

/* FX > SHIMMER's state (rvs_t; its buffer of RVS_N floats is the ring's second 64 KB) */
typedef struct {
    float ph[2], dly[2][2];             /* the layers' grain phases; each grain's extra delay */
    float lp1, lp2, hp;                 /* TONE, the high pass */
    float gov, es, pk, sf, ss, sw;      /* the governor; TAIL's follower and peak; SWELL's followers and factor */
    uint32_t rnd, w;
    uint8_t v[HYB_SHIM_N];              /* the controls as given */
    uint8_t on, clr, amt, tone;         /* running; the buffer being cleared (quarters + 1); the loop's AMOUNT, TONE */
    float gain;                         /* the loop gain last block (a host test's look) */
    float tls, tlg, tln;                /* (1.18C45, RVS_LEVEL) TAIL LIMITED's factor's mean; the input's presence; the
                                         * blocks in that mean */
    float mdep, mm;                     /* (1.18C45) MODULATION: its depth now (cents, smoothed); the common delay M / rho
                                         * at the last block's end (the reverb's LFO) */
    uint8_t mod, mact, marm, mcom;      /* MODULATION as the loop takes it (0..127); running (the grains' headroom
                                         * given); the blocks since it came on (RVS_ARM: no pitch change before); the
                                         * last block's by the common delay (1) or per grain (0, LFO 3) */
#if RVS_WIDTH
    float wst;                          /* (1.18C47) W GLIDE's step a block (a whole glide RVS_WT0 x 2^(k / 5) s, k
                                         * 0..15); 0: not set yet (the default's) */
    float wp, wd, wi;                   /* WIDTH: the glide's place (0 narrow .. 1 wide); the side's gain - 1 last block
                                         * (0 at rest: the memory's zeros are a rest); the input's energy's peak */
#endif
} rvs_t;

/* ---- the reverb's per-instance state: sy_synth's rv. The ring itself
 * (s->rvx_ring) is the instance's memory too; ring points at it each block
 * (rv_path), or at the lent ring while a FULL tail fades out on it. ---- */
typedef struct {
    rv_t rv;                            /* the network's layout and state (.bss-zero at the start: key 0, no layout) */
    rv_par qc;                          /* (hyb_rv_run: the last block's parameters, qk) */
    uint32_t qk[3];                     /* (what qc was made for; 0: nothing, a layout change) */
    float *ring;                        /* (the ring this block runs on) */
    float u[RV_NB];                     /* (the network's diffused input, a block) */
    union {
        float oi[RV_NB][RV_N];           /* (RV_SPLIT && RV_ILV: the lines' block buffer, a frame's lines side by side) */
        float o[RV_N][RV_NB];            /* (else: one line's block each) */
    } om;
    float x[RV_NB], yl[RV_NB], yr[RV_NB];   /* (the modulated read's Lagrange scratch, the mixed outputs) */
    float hb[HBN + RV_NB], xh[RV_NB / 2];   /* (the half-band filter's history and its input's odd frames) */
    float bl[HBN / 2 + RV_NB / 2], br[HBN / 2 + RV_NB / 2];   /* (the half-rate outputs: written at 11, the odd
                                         * frames interpolated) */
    float sh[RV_NB / 2];                /* (the shimmer's block) */
    float cs[8];                        /* (the mixing's two turned pairs this block: sqrt 2 (cos, sin) each at its
                                         * start, then their steps a frame) */
#if RV_LF
    rvlf_t lf;                          /* (RVL: the low-frequency path's) */
#endif
#ifdef HYB_SHIMMER
    rvs_t shs;                          /* (rvs_s: the shimmer's) */
#endif
    float shm[3];                        /* (hyb_rv_shm) the matrix's offsets on AMOUNT and MODULATION, LFO 3 on SHIM
                                         * MOD (-1..1) (sy_fx.c hands them to the reverb each block) */
    uint8_t shl3;                       /* (hyb_rv_shl3) LFO 3's destination SHIM MOD: it moves the pitch, the
                                         * reverb's LFO not */
    uint8_t arm;                         /* (hyb_rv_arm) 1: sy_fx_render puts the block's output peak into opk */
    float opk;                          /* (hyb_rv_opk) that peak (RVF_GATE) */
    uint8_t why;                         /* (hyb_rv_why) its last 0's cause (diagnostic; sy_cln_rv.c) */
} sy_rv_t;

int hyb_rv_run(struct sy_synth *s, const uint8_t *patch, int mode, float *l, float *r, float dry, float wet, float gin);
/* (1.18C39) the float ring's rest (sy_cln_rv.c RVF_GATE): while the reverb's input is silent it
 * asks for the part's output peak of the block (after the phaser, the EQ and the boost: sy_fx_render's end) */
#ifndef RVF_GATE
#define RVF_GATE 1
#endif
#if RVF_GATE
void hyb_rv_post(struct sy_synth *s, const float *l, const float *r);
#endif
void hyb_rv_reset(struct sy_synth *s);
int hyb_rv_health(struct sy_synth *s, uint32_t *h);   /* (the debug log's look at it) */
#define HYB_RV_QUIET 1                  /* the effects at rest (sy_fx.c SY_FX_REST): */
void hyb_rv_quiet(struct sy_synth *s, const uint8_t *patch, int mode);   /* a block of zeros skipped: what moves by itself */
int hyb_rv_still(struct sy_synth *s, int tiny);   /* 1: ring and states at zero (tiny: or subnormal, then 0) */
#ifdef HYB_RV_SWITCH
void hyb_rv_set_full(struct sy_synth *s, int full);   /* 0 HALF, 1 FULL; taken between blocks, the ring cleared */
int hyb_rv_is_full(struct sy_synth *s);               /* the path running */
#endif
#ifdef HYB_SHIMMER
void hyb_rv_shim(struct sy_synth *s, const uint8_t *v);   /* FX > SHIMMER: HYB_SHIM_N values (AMOUNT 0 off; > 0 in a
                                                         * reverb mode runs HALF whatever hyb_rv_set_full says),
                                                         * taken at the reverb's next block */
int hyb_rv_shim_on(struct sy_synth *s);   /* the shimmer running (a host test's look) */
int hyb_rv_shim_get(struct sy_synth *s, int k);   /* (a host test's look: 0 AMOUNT, 1 MODULATION (1.18C45; TONE before) as the
                                         * loop takes them, 2 AMOUNT, 3 LAYERS as given, 4 the loop gain x 1000, 5 TAIL,
                                         * 6 SWELL, 7 MODULATION's depth now x 100 (cents)) */
#endif
#ifdef HYB_RV_LEND
void hyb_rv_lend(struct sy_synth *s, float *ring);   /* REVERB FULL on this float ring of 128 KB (Bluetooth's memory
                                                        * lent), before the first block; 0 none */
#endif
#ifdef CLN_RV_TUNE
extern float cln_rv_tune[256];          /* (a measurement build: the design constants, sy_cln_rv.c CP) */
#ifdef HYB_SHIMMER
extern float cln_rvs_tune[16];          /* (the shimmer's, SP) */
#endif
#endif
#ifdef __cplusplus
}
#endif
#endif