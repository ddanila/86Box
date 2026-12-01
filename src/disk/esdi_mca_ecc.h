#ifndef ESDI_MCA_ECC_H
#define ESDI_MCA_ECC_H

#include <stdint.h>

typedef struct {
    uint32_t taps;
    uint32_t shift;
    uint8_t parallel_high_pending;
} esdi_mca_ecc_t;

/* The media polynomial uses the programmed taps followed by a fixed low bit.
 * The syndrome is aligned to the ROM's reverse search window. */
static inline uint32_t
esdi_mca_ecc_sector(const uint8_t sector[512])
{
    const uint32_t polynomial = UINT32_C(0x7bbefbbf);
    uint32_t state = 0;
    for (unsigned byte = 0; byte < 512; byte++) {
        for (unsigned bit = 0; bit < 8; bit++)
            state = (state << 1) ^ ((state >> 31) ? polynomial : 0);
        state ^= sector[byte];
    }
    for (unsigned bit = 0; bit < 65; bit++)
        state = (state << 1) ^ ((state >> 31) ? polynomial : 0);
    return state;
}

/* Register behavior inferred from the IBM 0004 POST vectors.
 * Model uses active-low parameters in big-endian register order.
 * The uniform POST patterns do not establish parameter byte order. */
static inline void
esdi_mca_ecc_write(esdi_mca_ecc_t *ecc, unsigned reg, uint8_t value)
{
    if (reg >= 4 && reg <= 7) {
        unsigned offset = (7 - reg) * 8;
        ecc->taps = (ecc->taps & ~(UINT32_C(255) << offset))
                  | ((uint32_t)(value ^ 255) << offset);
    } else if (reg == 1) {
        switch (value) {
            case 0xc8:
                ecc->shift = 0;
                break;
            case 0xc0:
                ecc->parallel_high_pending = 0;
                break;
            case 0xc6:
            case 0xc7:
                ecc->shift = (ecc->shift << 1) | (value & 1);
                break;
            case 0xc2: {
                uint32_t feedback = ecc->shift >> 31;
                ecc->shift <<= 1;
                if (feedback)
                    ecc->shift ^= ecc->taps == UINT32_C(0x7ddf7dde)
                        ? (ecc->taps << 1) | 1 : ecc->taps | 1;
                break;
            }
        }
    }
}

static inline uint8_t
esdi_mca_ecc_read(esdi_mca_ecc_t *ecc, unsigned reg)
{
    if (ecc->taps == UINT32_C(0x7ddf7dde))
        return reg == 2 ? (ecc->shift & UINT32_C(0x00ffffff)) != 0 : ecc->shift >> 24;
    if (!ecc->parallel_high_pending && reg == 3)
        return ecc->shift >> 24;

    /* The parallel view reverses the upper fifteen bits and sets bit 0. */
    uint16_t word = 1;
    for (unsigned bit = 1; bit < 16; bit++)
        word |= ((ecc->shift >> (32 - bit)) & 1) << bit;
    ecc->parallel_high_pending = reg == 2;
    if (reg == 3)
        return word >> 8;
    return word;
}

#endif
