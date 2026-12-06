/* SPDX-License-Identifier: MIT */
/*
 * espm_adv_parse.inc - BLE advertisement TLV parsing.
 *
 * These two walk a byte string that arrives over the air: anyone within radio
 * range writes it, with no pairing, no authentication, nothing. They produced
 * two bounds bugs, where an 8-bit index wrapped and the bounds check passed
 * on a field that ran off the end of the buffer.
 *
 * Kept in a separate file, included by espm_syscall.c, so a host harness
 * compiles the very same source. A harness that tests a
 * copy tests the copy.
 *
 * Do not add anything here that needs ESP-IDF: the point is that this file
 * builds on a PC.
 */

static void adv_parse_name(const uint8_t *data, uint8_t dlen,
                            uint8_t *name_out, uint8_t name_max)
{
    name_out[0] = '\0';
    uint16_t i = 0;
    while (i + 1 < dlen) {
        uint8_t fl = data[i];
        if (!fl || i + 1 + fl > dlen) break;
        uint8_t ft = data[i + 1];
        if (ft == 0x08 || ft == 0x09) {
            uint8_t n = fl - 1;
            if (n >= name_max) n = name_max - 1;
            memcpy(name_out, &data[i + 2], n);
            name_out[n] = '\0';
            return;
        }
        i += 1 + fl;
    }
}

/* Parse manufacturer data from raw advertisement data */
static void adv_parse_mfr(const uint8_t *data, uint8_t dlen,
                           uint16_t *mfr_id, uint8_t *mfr_data,
                           uint8_t *mfr_len)
{
    *mfr_id  = 0xFFFF;
    *mfr_len = 0;
    uint16_t i = 0;
    while (i + 1 < dlen) {
        uint8_t fl = data[i];
        if (!fl || i + 1 + fl > dlen) break;
        if (data[i + 1] == 0xFF && fl >= 3) {
            *mfr_id  = (uint16_t)(data[i + 2] | (data[i + 3] << 8));
            uint8_t  n  = fl - 3;
            /*
             * Clamp BEFORE reporting. mfr_len used to be assigned the full
             * field length and only then was n capped for the copy, so the
             * parser never overflowed but told its caller it had written up to
             * 252 bytes into an 8-byte field. Any module trusting mfr_len read
             * past the end of its own buffer - the overflow simply happened one
             * frame up. Found by the host harness, which
             * reported 68 of these across the corpus.
             */
            if (n > 8) n = 8;
            *mfr_len = n;
            memcpy(mfr_data, &data[i + 4], n);
            return;
        }
        i += 1 + fl;
    }
}
