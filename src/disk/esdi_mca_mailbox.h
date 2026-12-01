#ifndef ESDI_MCA_MAILBOX_H
#define ESDI_MCA_MAILBOX_H

#include <stdbool.h>
#include <stdint.h>

/* MCU-side view of the adapter command and interrupt latches. */
typedef struct {
    uint16_t command;
    uint16_t status;
    uint8_t attention;
    uint8_t interrupt_status;
    uint8_t control;
    bool attention_pending;
    bool command_full;
    bool status_full;
    bool interrupt_pending;
} esdi_mca_mailbox_t;

static inline uint8_t
esdi_mca_mailbox_read(esdi_mca_mailbox_t *box, unsigned reg)
{
    switch (reg) {
        case 0:
            return box->command;
        case 1:
            box->command_full = false;
            return box->command >> 8;
        case 2:
            return box->control;
        case 3:
            box->attention_pending = false;
            return box->attention;
        case 5:
            return (box->attention_pending ? 1 : 0)
                 | (box->command_full ? 8 : 0)
                 | (box->status_full ? 0x10 : 0);
        default:
            return 0;
    }
}

static inline void
esdi_mca_mailbox_write(esdi_mca_mailbox_t *box, unsigned reg, uint8_t value)
{
    switch (reg) {
        case 0:
            box->status = (box->status & 0xff00) | value;
            break;
        case 1:
            box->status = (box->status & 0xff) | ((uint16_t)value << 8);
            box->status_full = true;
            break;
        case 2:
            box->control = value;
            break;
        case 3:
            box->interrupt_status = value;
            box->interrupt_pending = true;
            break;
    }
}

#endif
