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
    uint8_t pos2;
    uint8_t pos3;
    bool drive_lines_enabled;
    bool drive_present[2];
    bool drive_selected_status;
    bool missing_complete;
    struct {
        unsigned cylinders;
        unsigned heads;
        unsigned sectors;
        unsigned cylinder;
    } drives[2];
    uint32_t serial_command;
    uint32_t serial_reply;
    unsigned serial_bit;
    uint8_t p3_latch;
    bool serial_reply_pending;
    bool map_read_active;
    bool map_delivered;
    uint8_t media_defect_map;
    unsigned write_sectors;
    unsigned written_sectors;
    bool media_writing;
    bool media_verify;
    uint32_t diagnostic_ecc[2][256];
    bool diagnostic_ecc_valid[2][256];
    uint32_t media_ecc_syndrome;
    bool media_local_write;
    bool media_pattern_write;
    bool media_local_verify;
    bool verify_requested;
    bool media_error;
    uint32_t media_address;
    unsigned media_unit;
    unsigned read_sectors;
    void *media_opaque;
    bool (*read_sector)(void *opaque, unsigned unit, uint32_t address, uint8_t *sector);
    bool (*write_sector)(void *opaque, unsigned unit, uint32_t address, uint8_t *sector);
    unsigned media_header_bytes;
    unsigned media_map_offset;
    unsigned track_status_reads;
    bool track_active;
} esdi_mca_board_t;

static inline unsigned
esdi_mca_drive_index(uint8_t port1)
{
    return (port1 & 0x80) ? 1 : 0;
}

static inline bool
esdi_mca_drive_selected(const esdi_mca_board_t *board)
{
    uint8_t port1 = board->cpu.mSFR[REG_P1];
    return (port1 & 0xc0) && board->drive_present[esdi_mca_drive_index(port1)];
}

static inline unsigned
esdi_mca_odd_parity(uint32_t value)
{
    unsigned parity = 1;
    for (; value; value >>= 1)
        parity ^= value & 1;
    return parity;
}

static inline void
esdi_mca_serial_write(esdi_mca_board_t *board, uint8_t value)
{
    bool rising = !(board->p3_latch & 0x20) && (value & 0x20);
    board->p3_latch = value;
    if (!board->drive_lines_enabled || board->missing_complete)
        return;

    if (!(value & 0x20) && (board->serial_bit == 34
        || (board->serial_bit == 17 && !board->serial_reply_pending))) {
        board->serial_bit = 0;
        board->serial_command = 0;
        board->serial_reply_pending = false;
    }
    if (!rising || !esdi_mca_drive_selected(board))
        return;
    if (board->serial_bit >= 17) {
        board->serial_bit++;
        return;
    }
    board->serial_command = (board->serial_command << 1) | ((value >> 1) & 1);
    if (++board->serial_bit != 17 || esdi_mca_odd_parity(board->serial_command))
        return;

    unsigned unit = esdi_mca_drive_index(board->cpu.mSFR[REG_P1]);
    uint16_t command = board->serial_command >> 1;
    uint16_t reply;
    board->serial_reply_pending = false;
    switch (command >> 8) {
        case 0x30: case 0x37: case 0x38: reply = 0; break;
        case 0x31: reply = board->drives[unit].cylinders; break;
        case 0x33: reply = board->drives[unit].heads; break;
        case 0x35: reply = 600; break; /* 0667 fixture track format */
        case 0x36: reply = board->drives[unit].sectors; break;
        default:
            if (!(command & 0xf000))
                board->drives[unit].cylinder = command;
            return;
    }
    board->serial_reply = ((uint32_t)reply << 1) | esdi_mca_odd_parity(reply);
    board->serial_reply_pending = true;
}

static inline uint32_t
esdi_mca_reserved_address(const esdi_mca_board_t *board, unsigned unit, uint32_t rba)
{
    return rba + board->drives[unit].cylinder
        * board->drives[unit].heads * board->drives[unit].sectors;
}

/* A raw image without adapter metadata gets a factory-empty map. Once
 * formatting writes a map, return its bytes for the firmware to validate. */
static inline bool
esdi_mca_read_secondary_map(esdi_mca_board_t *board, uint8_t sector[512])
{
    unsigned unit = board->media_unit;
    uint32_t address = esdi_mca_reserved_address(board, unit, board->media_address);
    if (!board->read_sector
        || !board->read_sector(board->media_opaque, unit, address, sector))
        return false;
    return (board->media_address & 15)
        ? !memcmp(sector, "MORE", 4)
        : !memcmp(sector, "SEC", 3);
}

static inline uint8_t
esdi_mca_board_read(struct em8051 *cpu, uint16_t address)
{
    esdi_mca_board_t *board = (esdi_mca_board_t *)cpu;
    if (address == 0x4079 && board->track_active) {
        if (board->shadow[0x4078] == 0x1f || board->shadow[0x4079] == 0x1f)
            return 0x10;
        if (board->track_status_reads == 1) {
            unsigned unit = esdi_mca_drive_index(cpu->mSFR[REG_P1]);
            uint32_t rba = board->shadow[0x40e1]
                | ((uint32_t)board->shadow[0x40e2] << 8)
                | ((uint32_t)board->shadow[0x40e3] << 16);
            uint8_t area = board->shadow[0x40e4];
            uint32_t sector_address = area == 0x10 || area == 0x20
                ? esdi_mca_reserved_address(board, unit, rba)
                : rba;
            board->track_status_reads = 0;
            /* The firmware emits spare physical slots without a logical address. */
            if (area == 0x7f)
                return 0x40;
            uint8_t sector[512] = {0};
            if (!board->write_sector
                || !board->write_sector(board->media_opaque, unit, sector_address, sector))
                return 0x10;
            if (area == 0x10 && rba < 256)
                board->diagnostic_ecc_valid[unit][rba] = false;
            return 0x40;
        }
        /* The firmware polls for the previous record to drain before the next one. */
        if (board->track_status_reads)
            board->track_status_reads--;
        return 0x10;
    }
    if (board->map_read_active && address == 0x4079) {
        if (board->media_writing) {
            if (!board->map_delivered) {
                uint8_t sector[512];
                unsigned offset = board->written_sectors * sizeof(sector);
                for (unsigned byte = 0; byte < sizeof(sector); byte++)
                    sector[byte] = board->buffer.bytes[(offset + byte) & 0x3fff];
                board->media_error = !board->write_sector(
                    board->media_opaque, board->media_unit, board->media_address, sector);
                board->map_delivered = true;
                if (!board->media_error)
                    board->written_sectors++;
            }
            return board->shadow[0x4078] == 0x1f ? 0x10 : 0x40;
        }
        if (board->media_header_bytes != 5 || board->shadow[0x4078] == 0x1f)
            return board->media_ecc_syndrome ? 0x14 : 0x10;
        if (!board->map_delivered) {
            uint8_t sector[512] = {0};
            if (board->media_local_write) {
                unsigned unit = board->media_unit;
                uint32_t sector_address = board->media_defect_map
                    ? esdi_mca_reserved_address(board, unit, board->media_address)
                    : board->media_address;
                for (unsigned byte = 0; byte < sizeof(sector); byte++)
                    sector[byte] = board->media_pattern_write
                        ? board->shadow[0x40ec + (byte & 1)]
                        : board->buffer.bytes[(board->media_map_offset + byte) & 0x3fff];
                board->media_error = !board->write_sector
                    || !board->write_sector(board->media_opaque, unit, sector_address, sector);
                if (!board->media_error && board->media_defect_map == 0x10
                    && board->media_address < 256 && (board->shadow[0x408d] & 0x0e)) {
                    board->diagnostic_ecc[unit][board->media_address] = esdi_mca_ecc_sector(sector);
                    board->diagnostic_ecc_valid[unit][board->media_address] = true;
                }
                board->map_delivered = true;
                return board->media_error ? 0x44 : 0x40;
            }
            unsigned offset = board->media_defect_map
                ? board->media_map_offset
                : (board->read_sectors * 512) & 0x3fff;
            if (board->media_defect_map == 0x10) {
                unsigned unit = board->media_unit;
                uint32_t sector_address = esdi_mca_reserved_address(board, unit, board->media_address);
                board->media_error = !board->read_sector
                    || !board->read_sector(board->media_opaque, unit, sector_address, sector);
                if (!board->media_error && (board->shadow[0x408d] & 0x0e)
                    && board->media_address < 256 && board->diagnostic_ecc_valid[unit][board->media_address]) {
                    board->media_ecc_syndrome = esdi_mca_ecc_sector(sector)
                        ^ board->diagnostic_ecc[unit][board->media_address];
                }
            } else if (board->media_defect_map == 0x20
                       && esdi_mca_read_secondary_map(board, sector)) {
                /* Preserve the original checksum for the MCU's map validation. */
            } else if (board->media_defect_map) {
                memset(sector, 0, sizeof(sector));
                if (board->media_defect_map == 0x30 && !(board->media_address & 15)) {
                    /* Empty factory map header, matching the layout built by the MCU. */
                    memcpy(sector, "DEFECT", 6);
                    sector[6] = 1;
                    sector[9] = 0xff;
                    memset(sector + 10, 'B', 16);
                    memset(sector + 26, 'D', 8);
                    sector[35] = 0x30;
                    sector[36] = 2;
                    sector[39] = 1;
                    sector[40] = 1;
                    sector[42] = (board->drives[board->media_unit].sectors + 1) / 2;
                    sector[43] = 0xff;
                    sector[44] = 1;
                    memset(sector + 45, 0xff, sizeof(sector) - 46);
                } else if (board->media_address & 15) {
                    memcpy(sector, "MORE", 4);
                    /* An all-ones defect entry terminates the list. */
                    memset(sector + 4, 0xff, sizeof(sector) - 5);
                } else {
                    memcpy(sector, "SEC", 3);
                    sector[5] = 1; /* No unusable sectors on the decoded image. */
                }
                for (unsigned byte = 0; byte < sizeof(sector) - 1; byte++)
                    sector[511] -= sector[byte];
            } else if (!board->read_sector
                || !board->read_sector(board->media_opaque, board->media_unit,
                                       board->media_address, sector)) {
                board->media_error = true;
            }
            /* Verification reads must preserve the defect-list buffer. */
            if (!board->media_error && !board->media_verify && !board->media_local_verify) {
                for (unsigned byte = 0; byte < sizeof(sector); byte++)
                    board->buffer.bytes[(offset + byte) & 0x3fff] = sector[byte];
                if (!board->media_defect_map)
                    board->read_sectors++;
            }
            board->map_delivered = true;
        }
        return board->media_error ? 0x44 : 0x40;
    }
    if (board->map_read_active && address == 0x407f) {
        if (board->media_writing)
            return board->map_delivered ? 0x80 : 0;
        if (board->media_header_bytes >= 5) {
            if (board->media_verify) {
                /* Verification drains the current record before requesting the next. */
                board->media_header_bytes = 6;
                return 0;
            }
            return 0x80;
        }
        unsigned index = board->media_header_bytes++;
        return index ? board->shadow[0x40e5 - index] : 0;
    }
    if (board->map_mailbox && address == 0xc006)
        return board->pos2;
    if (board->map_mailbox && address == 0xc007)
        return board->pos3;
    if (board->map_mailbox && address >= 0xc000 && address <= 0xc005)
        return esdi_mca_mailbox_read(&board->mailbox, address - 0xc000);
    if (board->map_ecc && (address == 0x4072 || address == 0x4073))
        return esdi_mca_ecc_read(&board->ecc, address - 0x4070);
    if (board->drive_lines_enabled && (board->shadow[0x4052] & 0x40)) {
        uint8_t wrap = board->shadow[0x407e];
        if (address == 0x4052)
            return (board->shadow[address] & ~0x10) | ((wrap & 0x0c) ? 0x10 : 0);
        if (address == 0x407a)
            return (board->shadow[address] & ~3) | (wrap & 3);
    }
    if (board->drive_selected_status && address == 0x4052) {
        uint8_t select = cpu->mSFR[REG_P1] & 0xc0;
        bool selected = (select == 0x40 && board->drive_present[0])
                     || (select == 0x80 && board->drive_present[1]);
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
    if (address == 0x40e5 && board->track_active)
        board->track_status_reads = 2;
    if (address == 0x4079 && value == 0x17) {
        board->track_active = board->drive_lines_enabled && !board->missing_complete
            && esdi_mca_drive_selected(board) && board->shadow[0x4078] == 0x16
            && board->shadow[0x4071] == 0xc0 && board->shadow[0x407a] == 0x20
            && board->shadow[0x4053] == 0
            && (board->shadow[0x40e4] == 0 || board->shadow[0x40e4] == 0x10
                || board->shadow[0x40e4] == 0x20 || board->shadow[0x40e4] == 0x7f);
        if (board->track_active)
            board->track_status_reads = 1;
    }
    if (address == 0x4078 && value == 0x1f && board->map_read_active
        && board->media_ecc_syndrome) {
        unsigned end = (board->media_map_offset + 512) & 0x3fff;
        board->ecc.shift = board->media_ecc_syndrome;
        board->buffer.write_address = end;
        board->shadow[0x405c] = end;
        board->shadow[0x405d] = end >> 8;
    }
    if (address == 0x4078 && value == 0x1f && board->map_read_active
        && board->media_verify && board->map_delivered && !board->media_error
        && (board->shadow[0x40e5] & 0x80)) {
        unsigned heads = board->drives[board->media_unit].heads;
        if (heads)
            board->shadow[0x407e] = (board->shadow[0x407e] + 1) % heads;
    }
    board->shadow[address] = value;
    if (address == 0x407a)
        board->verify_requested = value == 0x20;
    /* Reloading the ECC sequencer continues a verify without a new media command. */
    bool verify_continue = address == 0x4071 && value == 0xd0
        && board->map_read_active && board->media_verify && board->map_delivered;
    if (board->drive_lines_enabled && !board->missing_complete
        && ((address == 0x4079 && value == 0x17) || verify_continue)
        && board->shadow[0x4078] == 0x16
        && esdi_mca_drive_selected(board)) {
        unsigned unit = esdi_mca_drive_index(cpu->mSFR[REG_P1]);
        uint32_t rba = (uint32_t)board->shadow[0x40e1]
                     | ((uint32_t)board->shadow[0x40e2] << 8)
                     | ((uint32_t)board->shadow[0x40e3] << 16);
        uint8_t flags = board->shadow[0x40e4];
        unsigned cylinders = board->drives[unit].cylinders;
        unsigned cylinder = board->drives[unit].cylinder;
        /* The firmware numbers the final primary-map continuation cylinder N. */
        bool defect_map = cylinders > 3
                       && ((flags == 0x10 && cylinder == cylinders - 4)
                        || (flags == 0x20 && cylinder >= cylinders - 3 && cylinder < cylinders)
                        || (flags == 0x30 && cylinder >= cylinders - 2 && cylinder <= cylinders));
        bool local_buffer = board->shadow[0x4053] == 0 && !board->track_active;
        bool pattern_write = local_buffer && board->verify_requested
                          && board->shadow[0x4071] == 0xd0
                          && (flags == 0 || flags == 0x10 || flags == 0x20);
        bool local_write = pattern_write
                        || (local_buffer && defect_map && (flags == 0x10 || flags == 0x20));
        bool next_sector = board->map_delivered
                        && !board->media_error
                        && (board->media_address != rba || board->media_local_write != local_write);
        bool writing = board->write_sectors != 0;
        bool data_sector = flags == 0 && (writing
            ? board->write_sector && board->written_sectors < board->write_sectors
            : board->read_sector != NULL);
        if ((!board->map_read_active || next_sector) && (defect_map || data_sector)) {
            if (defect_map) {
                /* Consecutive sectors in the ASIC transfer advance the buffer. */
                if (local_write)
                    board->media_map_offset = (board->buffer.read_address
                        + (flags == 0x20 ? 512 * (rba & 15) : 0)) & 0x3e00;
                else if (next_sector && board->map_read_active && board->media_defect_map
                    && !board->media_local_write)
                    board->media_map_offset = (board->media_map_offset + 512) & 0x3fff;
                else
                    /* Map data starts on a sector boundary regardless of the previous transfer. */
                    board->media_map_offset = board->buffer.write_address & 0x3e00;
            }
            board->map_read_active = true;
            board->map_delivered = false;
            board->media_error = false;
            board->media_ecc_syndrome = 0;
            board->media_defect_map = defect_map ? flags : 0;
            board->media_writing = !defect_map && writing;
            board->media_local_write = local_write;
            board->media_pattern_write = pattern_write;
            board->media_local_verify = (flags == 0x10 || flags == 0x20) && board->verify_requested;
            board->media_verify = !defect_map && !writing && !local_write && board->verify_requested;
            board->media_unit = unit;
            board->media_address = rba;
            board->media_header_bytes = 0;
        }
    }
    if (address == 0x4052 && value == 0) {
        board->map_read_active = false;
        board->track_active = false;
        board->verify_requested = false;
    }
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
