#ifndef ESDI_MCA_BOARD_H
#define ESDI_MCA_BOARD_H

#include <string.h>

#include "emu8051/emu8051.h"
#include "esdi_mca_buffer.h"
#include "esdi_mca_ecc.h"
#include "esdi_mca_mailbox.h"

typedef struct {
    /* First member so MCU bus callbacks recover the owning board. */
    struct em8051 cpu;
    esdi_mca_buffer_t buffer;
    esdi_mca_ecc_t ecc;
    esdi_mca_mailbox_t mailbox;
    /* Provisional readback for registers and RAM without a device model. */
    uint8_t shadow[65536];
    bool map_buffer;
    bool map_ecc;
    bool map_mailbox;
    bool drive_lines_enabled;
    bool drive_present[2];
    bool drive_selected_status;
} esdi_mca_board_t;

static inline uint8_t
esdi_mca_board_read(struct em8051 *cpu, uint16_t address)
{
    esdi_mca_board_t *board = (esdi_mca_board_t *)cpu;
    if (board->map_mailbox && address >= 0xc000 && address <= 0xc005)
        return esdi_mca_mailbox_read(&board->mailbox, address - 0xc000);
    if (board->map_ecc && (address == 0x4072 || address == 0x4073))
        return esdi_mca_ecc_read(&board->ecc, address - 0x4070);
    if (board->drive_selected_status && address == 0x4052) {
        uint8_t select = cpu->mSFR[REG_P1];
        bool selected = ((select & 0x40) && board->drive_present[0])
                     || ((select & 0x80) && board->drive_present[1]);
        return (board->shadow[address] & ~0x10) | (selected ? 0x10 : 0);
    }
    if (board->map_buffer && address == 0x4070)
        return esdi_mca_buffer_read(&board->buffer);
    return board->shadow[address];
}

static inline void
esdi_mca_board_write(struct em8051 *cpu, uint16_t address, uint8_t value)
{
    esdi_mca_board_t *board = (esdi_mca_board_t *)cpu;
    board->shadow[address] = value;
    if (board->map_mailbox && address >= 0xc000 && address <= 0xc005)
        esdi_mca_mailbox_write(&board->mailbox, address - 0xc000, value);
    if (board->map_buffer && (address >> 8) == 0x40)
        esdi_mca_buffer_write(&board->buffer, address & 0xff, value);
    if (board->map_ecc && address >= 0x4071 && address <= 0x4077)
        esdi_mca_ecc_write(&board->ecc, address - 0x4070, value);
}

static inline void
esdi_mca_board_init(esdi_mca_board_t *board, uint8_t rom[16384])
{
    memset(board, 0, sizeof(*board));
    board->map_buffer = board->map_ecc = board->map_mailbox = true;
    board->cpu.mCodeMem = rom;
    board->cpu.mCodeMemMaxIdx = 16383;
    board->cpu.xread = esdi_mca_board_read;
    board->cpu.xwrite = esdi_mca_board_write;
    reset(&board->cpu, false);
}

#endif
