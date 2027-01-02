#ifndef HOTRC_DSSS_IQ10_H
#define HOTRC_DSSS_IQ10_H

/* Packed IQ10 input adapter for the portable HotRC DSSS decoder.
 *
 * ESP-SDR stores one complex sample in a 32-bit word: signed I in bits 0..9
 * and signed Q in bits 10..19.  This adapter performs only ADC-to-int8
 * scaling and DC removal.  The shared sample-level FM discriminator, edge
 * tracker, DSSS decoder, CRC and channel unpacking remain in hotrc_dsss.h.
 * No full-size int8 IQ copy is needed on the classic ESP32.
 */
#include <stddef.h>
#include <stdint.h>

#include "hotrc_dsss.h"

/* Explicit sign extension avoids relying on an implementation-defined right
 * shift of a negative value.  The hardware fields are signed 10-bit values. */
static inline int16_t hotrc_dsss_iq10_i(uint32_t word) {
    int16_t value = (int16_t)(word & 0x3FFu);
    return (value & 0x200) ? (int16_t)(value - 0x400) : value;
}

static inline int16_t hotrc_dsss_iq10_q(uint32_t word) {
    int16_t value = (int16_t)((word >> 10) & 0x3FFu);
    return (value & 0x200) ? (int16_t)(value - 0x400) : value;
}

static inline unsigned hotrc_dsss_extract_iq10_bits(const uint32_t *iq, size_t n,
                                                     int16_t dc_i, int16_t dc_q,
                                                     uint8_t *out, unsigned max_bits) {
    hotrc_dsss_extract_state_t state;
    hotrc_dsss_extract_reset(&state);
    unsigned nb = 0;

    for (size_t k = 0; k < n && nb < max_bits; k++) {
        uint32_t w = iq[k];
        int16_t raw_i = hotrc_dsss_iq10_i(w);
        int16_t raw_q = hotrc_dsss_iq10_q(w);
        int16_t si = (int16_t)(raw_i - dc_i);
        int16_t sq = (int16_t)(raw_q - dc_q);
        int16_t oi = si >> 2;
        int16_t oq = sq >> 2;
        if (oi > 127) oi = 127; else if (oi < -128) oi = -128;
        if (oq > 127) oq = 127; else if (oq < -128) oq = -128;

        uint8_t bit;
        if (hotrc_dsss_extract_sample(&state, (int8_t)oi, (int8_t)oq, &bit)) {
            out[nb++] = bit;
        }
    }
    return nb;
}

/* 4x decimated IQ10 extraction for the timed S3 path.
 *
 * A 16 MS/s capture still carries the 1 Mchip/s stream after 4:1
 * decimation: a boxcar average of four consecutive pairs gives 4 samples
 * per chip at 4 MS/s.  The shared discriminator and edge tracker then run
 * with a 4 MS/s phase step (1024 Q8) and a faster discriminator DC tracker
 * (shift 8), which follows a carrier offset up to +/-400 kHz without
 * chasing noise.  Iterations drop 4x, so one 1024 us capture decodes in
 * about half the 16 MS/s time on the host (0.042 ms vs 0.086 ms) and fits
 * the 4.98 ms slot budget.
 *
 * The DC tracker is seeded from the mean discriminant of the first
 * HOTRC_DSSS_DEC4_SEED_BLOCKS decimated blocks (64 blocks = 64 us at
 * 4 MS/s).  Without the seed, a large carrier offset (the narrow_H
 * transmitter sits at -236 kHz) looks like a constant FM bias that the
 * slow tracker needs a few hundred microseconds to absorb - longer than
 * the 10..190 us lead before a payload.  The blocks must be contiguous:
 * sampling every Nth block of a DSSS stream aliases the chip pattern into
 * the estimate instead of averaging it out.
 *
 * Carrier-offset, lead and noise sweeps are covered by the host tests. */
#define HOTRC_DSSS_DEC4_SEED_BLOCKS 64u

static inline int32_t hotrc_dsss_iq10_sx(uint32_t word) {
    /* Branchless sign extension of a packed 10-bit two's complement field:
     * subtracting 1024 when bit 9 is set maps 0x200..0x3FF to -512..-1. */
    return (int32_t)(word & 0x3FFu) - (int32_t)((word & 0x200u) << 1);
}

static inline unsigned hotrc_dsss_extract_iq10_bits_dec4(const uint32_t *iq, size_t n,
                                                         uint8_t *out, unsigned max_bits,
                                                         uint32_t *mean_out, int16_t *peak_out) {
    if (n < 8u) {
        if (mean_out) *mean_out = 0;
        if (peak_out) *peak_out = 0;
        return 0;
    }
    /* Mean over every 8th pair, exactly like the 16 MS/s adapter. */
    int32_t sum_i = 0, sum_q = 0;
    size_t samples = 0;
    for (size_t j = 0; j < n; j += 8u) {
        uint32_t w = iq[j];
        sum_i += hotrc_dsss_iq10_sx(w);
        sum_q += hotrc_dsss_iq10_sx(w >> 10);
        samples++;
    }
    int32_t dc_i = sum_i / (int32_t)samples;
    int32_t dc_q = sum_q / (int32_t)samples;

    const unsigned blocks = (unsigned)(n / 4u);
    const unsigned seed_blocks = blocks < HOTRC_DSSS_DEC4_SEED_BLOCKS ? blocks
                                                                      : HOTRC_DSSS_DEC4_SEED_BLOCKS;
    hotrc_dsss_extract_state_t state;
    hotrc_dsss_extract_reset(&state);
    {
        int64_t fm_sum = 0;
        uint32_t fm_count = 0;
        int16_t hist_i = 0, hist_q = 0, prev_i = 0, prev_q = 0;
        bool have_prev = false;
        for (unsigned b = 0; b < seed_blocks; b++) {
            const uint32_t *p = iq + (size_t)b * 4u;
            int32_t si = (int32_t)((p[0] & 0x3FFu) + (p[1] & 0x3FFu) + (p[2] & 0x3FFu) +
                                   (p[3] & 0x3FFu)) -
                         1024 * (int32_t)(((p[0] >> 9) & 1u) + ((p[1] >> 9) & 1u) +
                                          ((p[2] >> 9) & 1u) + ((p[3] >> 9) & 1u));
            int32_t sq = (int32_t)(((p[0] >> 10) & 0x3FFu) + ((p[1] >> 10) & 0x3FFu) +
                                   ((p[2] >> 10) & 0x3FFu) + ((p[3] >> 10) & 0x3FFu)) -
                         1024 * (int32_t)(((p[0] >> 19) & 1u) + ((p[1] >> 19) & 1u) +
                                          ((p[2] >> 19) & 1u) + ((p[3] >> 19) & 1u));
            int16_t oi = (int16_t)(((si - 4 * dc_i) >> 2) >> 2);
            int16_t oq = (int16_t)(((sq - 4 * dc_q) >> 2) >> 2);
            if (oi > 127) oi = 127; else if (oi < -128) oi = -128;
            if (oq > 127) oq = 127; else if (oq < -128) oq = -128;
            int16_t ci = (int16_t)((oi + hist_i) >> 1);
            int16_t cq = (int16_t)((oq + hist_q) >> 1);
            hist_i = oi;
            hist_q = oq;
            if (have_prev) {
                fm_sum += (int64_t)prev_i * (int64_t)cq - (int64_t)prev_q * (int64_t)ci;
                fm_count++;
            }
            prev_i = ci;
            prev_q = cq;
            have_prev = true;
        }
        if (fm_count) state.dc_est = (int32_t)((fm_sum * 256) / (int64_t)fm_count);
    }

    uint32_t sum_abs = 0;
    int16_t pk = 0;
    unsigned nb = 0;
    for (unsigned b = 0; b < blocks; b++) {
        const uint32_t *p = iq + (size_t)b * 4u;
        int32_t si = (int32_t)((p[0] & 0x3FFu) + (p[1] & 0x3FFu) + (p[2] & 0x3FFu) +
                               (p[3] & 0x3FFu)) -
                     1024 * (int32_t)(((p[0] >> 9) & 1u) + ((p[1] >> 9) & 1u) +
                                      ((p[2] >> 9) & 1u) + ((p[3] >> 9) & 1u));
        int32_t sq = (int32_t)(((p[0] >> 10) & 0x3FFu) + ((p[1] >> 10) & 0x3FFu) +
                               ((p[2] >> 10) & 0x3FFu) + ((p[3] >> 10) & 0x3FFu)) -
                     1024 * (int32_t)(((p[0] >> 19) & 1u) + ((p[1] >> 19) & 1u) +
                                      ((p[2] >> 19) & 1u) + ((p[3] >> 19) & 1u));
        /* Same units as one 16 MS/s sample after DC removal; the mean_abs
         * metric keeps the historical calibration. */
        int16_t pi = (int16_t)((si - 4 * dc_i) >> 2);
        int16_t pq = (int16_t)((sq - 4 * dc_q) >> 2);
        int16_t ai = pi < 0 ? (int16_t)-pi : pi;
        int16_t aq = pq < 0 ? (int16_t)-pq : pq;
        if (ai > pk) pk = ai;
        if (aq > pk) pk = aq;
        sum_abs += (uint32_t)(ai + aq);
        int16_t oi = pi >> 2;
        int16_t oq = pq >> 2;
        if (oi > 127) oi = 127; else if (oi < -128) oi = -128;
        if (oq > 127) oq = 127; else if (oq < -128) oq = -128;

        uint8_t bit;
        if (hotrc_dsss_extract_step(&state, (int8_t)oi, (int8_t)oq, 1024, 8, &bit)) {
            if (nb < max_bits) out[nb] = bit;
            nb++;
        }
    }
    if (peak_out) *peak_out = pk;
    if (mean_out) *mean_out = blocks ? sum_abs / (blocks * 2u) : 0u;
    return nb < max_bits ? nb : max_bits;
}

#endif /* HOTRC_DSSS_IQ10_H */
