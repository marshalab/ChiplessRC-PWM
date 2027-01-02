#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "hotrc_dsss_iq10.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define TEST_PAIRS 16380u
#define TEST_SPS   16u
#define TEST_LEAD  37u

static void put_word(uint8_t *bits, size_t *at, uint32_t word)
{
    for (int bit = 31; bit >= 0; bit--) {
        bits[(*at)++] = (uint8_t)((word >> bit) & 1u);
    }
}

static void put_packet(uint8_t *bits, size_t *at, const uint8_t packet[13])
{
    for (unsigned i = 0; i < 13; i++) {
        put_word(bits, at, hotrc_dsss_nib_cw[packet[i] & 0x0Fu]);
        put_word(bits, at, hotrc_dsss_nib_cw[packet[i] >> 4]);
    }
}

int main(void)
{
    /* Both signed 10-bit fields must be decoded at their boundaries, not
     * zero-extended or dependent on an arithmetic right shift. */
    assert(hotrc_dsss_iq10_i(0x000u) == 0);
    assert(hotrc_dsss_iq10_i(0x1FFu) == 511);
    assert(hotrc_dsss_iq10_i(0x200u) == -512);
    assert(hotrc_dsss_iq10_i(0x3FFu) == -1);
    assert(hotrc_dsss_iq10_q(0x000u) == 0);
    assert(hotrc_dsss_iq10_q(0x1FFu << 10) == 511);
    assert(hotrc_dsss_iq10_q(0x200u << 10) == -512);
    assert(hotrc_dsss_iq10_q(0x3FFu << 10) == -1);

    /* CENTER vector from docs/HOTRC_DS600_V3_PROTOCOL.md.  Only the 26
     * payload symbols are transmitted here; there is deliberately no
     * SyncWord.  This is the part that fits a classic ESP32 snapshot. */
    const uint8_t packet[13] = {
        0x0A, 0x80, 0x2E, 0x14, 0x22, 0x96, 0xB0, 0x84, 0x25, 0x2C, 0x01, 0x7E, 0x7F
    };
    uint8_t source_bits[TEST_LEAD + HOTRC_DSSS_PKT_BITS];
    size_t source_count = 0;
    for (unsigned i = 0; i < TEST_LEAD; i++) source_bits[source_count++] = i & 1u;
    put_packet(source_bits, &source_count, packet);
    assert(source_count == TEST_LEAD + HOTRC_DSSS_PKT_BITS);

    static int8_t iq[TEST_PAIRS * 2];
    static uint32_t packed[TEST_PAIRS];
    double phase = 0.0;
    for (unsigned pair = 0; pair < TEST_PAIRS; pair++) {
        unsigned bit_index = pair / TEST_SPS;
        uint8_t bit = bit_index < source_count ? source_bits[bit_index] : 0u;
        double frequency = bit ? 250000.0 : -250000.0;
        iq[2 * pair] = (int8_t)lround(100.0 * cos(phase));
        iq[2 * pair + 1] = (int8_t)lround(100.0 * sin(phase));
        phase += 2.0 * M_PI * frequency / 16000000.0;

        /* Add a DC offset in raw ADC units.  The packed adapter must remove
         * it and produce exactly the same int8 stream as the reference path. */
        const int16_t dc_i = 37, dc_q = -29;
        int16_t raw_i = (int16_t)(iq[2 * pair] * 4 + dc_i);
        int16_t raw_q = (int16_t)(iq[2 * pair + 1] * 4 + dc_q);
        packed[pair] = (uint32_t)(raw_i & 0x3FF) | ((uint32_t)(raw_q & 0x3FF) << 10);
    }

    uint8_t reference_bits[1600], packed_bits[1600];
    unsigned reference_count = hotrc_dsss_extract_bits(iq, TEST_PAIRS, reference_bits,
                                                        sizeof(reference_bits));
    unsigned packed_count = hotrc_dsss_extract_iq10_bits(packed, TEST_PAIRS, 37, -29,
                                                          packed_bits, sizeof(packed_bits));
    assert(reference_count == packed_count);
    assert(memcmp(reference_bits, packed_bits, packed_count) == 0);

    hotrc_dsss_frame_t frame;
    uint32_t crc_fail = 0;
    assert(hotrc_dsss_find_frame(packed_bits, packed_count, &frame, &crc_fail));
    assert(!frame.has_sync);
    assert(frame.pad == 0);
    assert(frame.pwm_us[0] == 1470);
    assert(frame.pwm_us[1] == 1490);
    for (unsigned channel = 2; channel < HOTRC_CHANNEL_COUNT; channel++) {
        assert(frame.pwm_us[channel] == 1000);
    }

    /* 4x decimated IQ10 extractor (the timed S3 path): a boxcar of four
     * pairs gives 4 samples per chip at 4 MS/s.  The carrier offset sweep
     * covers +/-400 kHz in 80 kHz steps, the narrow_H carrier offset
     * (-236 kHz) included; every offset must still decode the same frame. */
    static uint32_t swept[TEST_PAIRS];
    static uint8_t dec4_bits[1024];
    for (int foff_khz = -400; foff_khz <= 400; foff_khz += 80) {
        double phase = 0.0;
        double frequency_offset = (double)foff_khz * 1000.0;
        for (unsigned pair = 0; pair < TEST_PAIRS; pair++) {
            unsigned bit_index = pair / TEST_SPS;
            uint8_t bit = bit_index < source_count ? source_bits[bit_index] : 0u;
            double frequency = (bit ? 250000.0 : -250000.0) + frequency_offset;
            double vi = 100.0 * cos(phase), vq = 100.0 * sin(phase);
            phase += 2.0 * M_PI * frequency / 16000000.0;
            int16_t raw_i = (int16_t)(lround(vi) * 4 + 37);
            int16_t raw_q = (int16_t)(lround(vq) * 4 - 29);
            swept[pair] = (uint32_t)(raw_i & 0x3FF) | ((uint32_t)(raw_q & 0x3FF) << 10);
        }
        uint32_t mean = 0;
        int16_t peak = 0;
        unsigned dec4_count = hotrc_dsss_extract_iq10_bits_dec4(swept, TEST_PAIRS, dec4_bits,
                                                               sizeof(dec4_bits), &mean, &peak);
        assert(dec4_count > 900u && dec4_count <= sizeof(dec4_bits));
        assert(mean > 0u);
        hotrc_dsss_frame_t dec4_frame;
        uint32_t dec4_crc_fail = 0;
        assert(hotrc_dsss_find_frame(dec4_bits, dec4_count, &dec4_frame, &dec4_crc_fail));
        assert(dec4_frame.pad == 0);
        assert(dec4_frame.pwm_us[0] == 1470);
        assert(dec4_frame.pwm_us[1] == 1490);
        for (unsigned channel = 2; channel < HOTRC_CHANNEL_COUNT; channel++) {
            assert(dec4_frame.pwm_us[channel] == 1000);
        }
    }
    /* Pure noise must never decode, and the mean metric must stay small. */
    static uint32_t noise[TEST_PAIRS];
    unsigned noise_state = 12345u;
    for (unsigned pair = 0; pair < TEST_PAIRS; pair++) {
        noise_state = noise_state * 1103515245u + 12345u;
        int16_t ni = (int16_t)(((int)((noise_state >> 16) & 0xFF) - 128) / 3);
        noise_state = noise_state * 1103515245u + 12345u;
        int16_t nq = (int16_t)(((int)((noise_state >> 16) & 0xFF) - 128) / 3);
        noise[pair] = (uint32_t)(ni & 0x3FF) | ((uint32_t)(nq & 0x3FF) << 10);
    }
    uint32_t noise_mean = 0;
    int16_t noise_peak = 0;
    unsigned noise_count = hotrc_dsss_extract_iq10_bits_dec4(noise, TEST_PAIRS, dec4_bits,
                                                             sizeof(dec4_bits), &noise_mean,
                                                             &noise_peak);
    hotrc_dsss_frame_t noise_frame;
    uint32_t noise_crc_fail = 0;
    assert(noise_count > 900u);
    assert(noise_mean < 80u); /* below HOTRC_S3_MIN_AVG: skip decode on noise */
    assert(!hotrc_dsss_find_frame(dec4_bits, noise_count, &noise_frame, &noise_crc_fail));

    printf("hotrc_dsss payload-only/IQ10 host tests PASSED (%u bits, %u channels, dec4 +/-400 kHz)\n",
           packed_count, HOTRC_CHANNEL_COUNT);
    return 0;
}
