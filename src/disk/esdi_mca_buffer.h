#ifndef ESDI_MCA_BUFFER_H
#define ESDI_MCA_BUFFER_H

#include <stdint.h>

typedef struct {
    uint8_t bytes[16384];
    uint16_t read_address;
    uint16_t write_address;
    uint8_t control;
    uint8_t direction;
} esdi_mca_buffer_t;

/* The MCU has separate read and write address registers. POST explicitly
 * supplies both address bytes before accessing the data port. */
static inline void
esdi_mca_buffer_write(esdi_mca_buffer_t *buffer, unsigned reg, uint8_t value)
{
    switch (reg) {
        case 0x52: buffer->control = value; break;
        case 0x53: buffer->direction = value; break;
        case 0x5a: buffer->read_address = (buffer->read_address & 0x3f00) | value; break;
        case 0x5b: buffer->read_address = (buffer->read_address & 0xff) | ((value & 0x3f) << 8); break;
        case 0x5c: buffer->write_address = (buffer->write_address & 0x3f00) | value; break;
        case 0x5d: buffer->write_address = (buffer->write_address & 0xff) | ((value & 0x3f) << 8); break;
        case 0x70:
            if ((buffer->control & 0x80) && buffer->direction == 0x90)
                buffer->bytes[buffer->write_address] = value;
            break;
    }
}

static inline uint8_t
esdi_mca_buffer_read(const esdi_mca_buffer_t *buffer)
{
    if ((buffer->control & 0x80) && buffer->direction == 0)
        return buffer->bytes[buffer->read_address];
    return 0xff;
}

#endif
