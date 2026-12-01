/*
 * Execute a local IBM 15F6587 image up to the first external bus cycle.
 * The caller validates the ROM digest before invoking this probe.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../../src/disk/emu8051/emu8051.h"
#include "../../src/disk/esdi_mca_ecc.h"
#include "../../src/disk/esdi_mca_buffer.h"
#include "../../src/disk/esdi_mca_mailbox.h"

static int observed;
static int expected;

static void
bus_write(struct em8051 *cpu, uint16_t address, uint8_t value)
{
    printf("PC=%04x MOVX write [%04x]=%02x\n", cpu->mPC, address, value);
    observed = 1;
    expected = cpu->mPC == 0x0b6d && address == 0xc006 && value == 0;
}

static uint8_t
bus_read(struct em8051 *cpu, uint16_t address)
{
    fprintf(stderr, "Unexpected read at PC=%04x address=%04x\n", cpu->mPC, address);
    observed = 1;
    return 0;
}

/* Distinguish external MOVX paging from internal indirect addressing. */
static int paging_writes;

static void
check_page(struct em8051 *cpu, uint16_t address, uint8_t value)
{
    static const uint16_t addresses[] = {0x4072, 0x8172};
    if (paging_writes >= 2 || address != addresses[paging_writes] || value != 0xa5)
        exit(EXIT_FAILURE);
    paging_writes++;
    (void)cpu;
}

static uint8_t
check_read(struct em8051 *cpu, uint16_t address)
{
    (void)cpu;
    if (address != 0x8172)
        exit(EXIT_FAILURE);
    return 0x5a;
}

static int
test_paging(void)
{
    unsigned char program[32] = {
        0x75, 0xa0, 0x40,   /* MOV P2,#40h */
        0x78, 0x72,         /* MOV R0,#72h */
        0x74, 0xa5, 0xf2,   /* MOV A,#A5h / MOVX @R0,A */
        0x75, 0xa0, 0x81,   /* MOV P2,#81h */
        0x79, 0x72, 0xf3,   /* MOV R1,#72h / MOVX @R1,A */
        0xe2, 0x80, 0xfe,   /* MOVX A,@R0 / SJMP $ */
    };
    struct em8051 cpu = {0};
    cpu.mCodeMem = program;
    cpu.mCodeMemMaxIdx = sizeof(program) - 1;
    cpu.xread = check_read;
    cpu.xwrite = check_page;
    reset(&cpu, false);
    for (unsigned cycle = 0; cycle < 40; cycle++)
        tick(&cpu);
    return paging_writes == 2 && cpu.mSFR[REG_ACC] == 0x5a ? EXIT_SUCCESS : EXIT_FAILURE;
}

/* Negative control for the ASIC model: ordinary RAM cannot produce the
 * diagnostic readback. Record the bus sequence from a genuine ROM reset. */
static uint8_t shadow[65536];
static unsigned diagnostic_writes;
static int diagnostic_read;
static int diagnostic_failure;
static uint8_t control_history[2];
static esdi_mca_ecc_t ecc;
static int model_ecc;
static int model_buffer;
static esdi_mca_buffer_t sector_buffer;

/* MCU-side mailbox fixture. The host drains the reset word before it
 * presents EOI. Keep the two directions of the attention latch separate. */
static int test_mailbox;
static int reset_observed;
static esdi_mca_mailbox_t mailbox;
static unsigned command_index;
static int command_pending;
static uint8_t response_isr;
static uint16_t response_words[16];
static unsigned response_count;
static const uint16_t config_command[] = {0x0609, 0};

static int test_drive;
static int drive_active;
static unsigned serial_bit;
static unsigned config_requests;
static unsigned seek_requests;
static uint16_t sought_cylinder;
static int reply_pending;
static uint32_t serial_command;
static uint32_t serial_reply;
static uint8_t p3_latch;

static uint8_t
drive_p1(struct em8051 *cpu, uint8_t address)
{
    (void)address;
    if (!drive_active)
        return cpu->mSFR[REG_P1];
    /* Drive zero Selected/Ready. Drive one is absent. */
    return (cpu->mSFR[REG_P1] & ~0x13)
        | ((cpu->mSFR[REG_P1] & 0x40) ? (test_drive == 1 ? 0x11 : 0x10) : 0);
}

static void
drive_p3_write(struct em8051 *cpu, uint8_t address)
{
    (void)address;
    uint8_t value = cpu->mSFR[REG_P3];
    int rising_request = !(p3_latch & 0x20) && (value & 0x20);
    p3_latch = value;
    if (!drive_active || test_drive != 1)
        return;
    if (!(value & 0x20) && (serial_bit == 34 || (serial_bit == 17 && !reply_pending))) {
        serial_bit = 0;
        serial_command = 0;
    }
    if (!rising_request || !(cpu->mSFR[REG_P1] & 0x40))
        return;
    if (serial_bit < 17) {
        serial_command = (serial_command << 1) | ((value >> 1) & 1);
        if (++serial_bit == 17) {
            /* Synthetic 0667 geometry and capability fixture. */
            static const uint16_t commands[] = {0x3100, 0x3300, 0x3600, 0x3000,
                                                 0x3700, 0x3800, 0x3500};
            static const uint16_t replies[] = {583, 7, 35, 0, 0, 0, 600};
            uint16_t command = serial_command >> 1;
            unsigned parity = 1;
            for (unsigned bits = serial_command; bits; bits >>= 1)
                parity ^= bits & 1;
            if (parity)
                exit(EXIT_FAILURE);
            if (!(command & 0xf000) && config_requests == 7) {
                seek_requests++;
                sought_cylinder = command;
                reply_pending = 0;
                printf("ESDI seek cylinder %u\n", command);
                return;
            }
            unsigned index = config_requests;
            if (index >= sizeof(commands) / sizeof(commands[0])
                || command != commands[index]) {
                fprintf(stderr, "Unexpected drive command %04x\n", command);
                exit(EXIT_FAILURE);
            }
            reply_pending = 1;
            parity = 1;
            for (unsigned bits = replies[index]; bits; bits >>= 1)
                parity ^= bits & 1;
            serial_reply = ((uint32_t)replies[index] << 1) | parity;
            config_requests++;
            printf("ESDI %04x -> %04x\n", commands[index], replies[index]);
        }
    } else {
        serial_bit++;
    }
}

static uint8_t
mailbox_p3(struct em8051 *cpu, uint8_t address)
{
    (void)address;
    uint8_t pins = (cpu->mSFR[REG_P3] & ~4) | (mailbox.attention_pending ? 4 : 0);
    if (drive_active) {
        pins &= ~0x19;
        if ((pins & 0x20) && test_drive == 1) {
            pins |= 0x10;
            if (serial_bit >= 18 && serial_bit <= 34)
                pins |= (serial_reply >> (34 - serial_bit)) & 1;
        }
    }
    return pins;
}

static unsigned media_header_bytes;
static int media_active;
static int media_delivered;
static int defect_map_accepted;

static void
load_defect_map(void)
{
    /* Zero-defect fixture, with the SEC signature and additive checksum
     * checked by the firmware. This is a decoded sector, before host DMA. */
    uint8_t *sector = sector_buffer.bytes + 0x2000;
    memset(sector, 0, 512);
    memcpy(sector, "SEC", 3);
    sector[511] = (uint8_t)-(uint8_t)('S' + 'E' + 'C');
    media_delivered = 1;
}

static void
shadow_write(struct em8051 *cpu, uint16_t address, uint8_t value)
{
    shadow[address] = value;
    if (test_drive == 1 && command_index == 2 && address == 0x4079 && value == 0x17
        && shadow[0x4078] == 0x16 && sought_cylinder == 580 && !media_active) {
        media_active = 1;
    }
    if (test_mailbox && address >= 0xc000 && address <= 0xc005) {
        if (address == 0xc001 && mailbox.status_full) {
            fputs("Firmware overwrote unread mailbox status\n", stderr);
            exit(EXIT_FAILURE);
        }
        esdi_mca_mailbox_write(&mailbox, address - 0xc000, value);
    }
    if (model_buffer && (address >> 8) == 0x40)
        esdi_mca_buffer_write(&sector_buffer, address & 0xff, value);
    if (model_ecc && address >= 0x4071 && address <= 0x4077)
        esdi_mca_ecc_write(&ecc, address - 0x4070, value);
    if (address >= 0x4074 && address <= 0x4077)
        diagnostic_writes |= 1u << (address - 0x4074);
    if (address == 0x4071) {
        control_history[0] = control_history[1];
        control_history[1] = value;
    }
    if (address >= 0x4071 && address <= 0x4077)
        printf("PC=%04x W %04x=%02x\n", cpu->mPC, address, value);
}

static uint8_t
shadow_read(struct em8051 *cpu, uint16_t address)
{
    if (media_active && address == 0x4079) {
        if (media_header_bytes == 5) {
            if (!media_delivered)
                load_defect_map();
            return shadow[0x4078] == 0x1f ? 0x10 : 0x40;
        }
        return 0x10;
    }
    if (media_active && address == 0x407f && media_header_bytes < 5) {
        unsigned index = media_header_bytes++;
        return index ? shadow[0x40e5 - index] : 0;
    }
    if (test_mailbox && address >= 0xc000 && address <= 0xc005) {
        if (address == 0xc003 && mailbox.attention_pending && mailbox.attention == 1)
            command_pending = 1;
        return esdi_mca_mailbox_read(&mailbox, address - 0xc000);
    }
    if (model_ecc && (address == 0x4072 || address == 0x4073))
        return esdi_mca_ecc_read(&ecc, address - 0x4070);
    /* Expose Selected during the fault query after bootstrap has finished. */
    if (command_pending && address == 0x4052)
        return (shadow[address] & ~0x10)
             | ((cpu->mSFR[REG_P1] & 0x40) ? 0x10 : 0);
    if (model_buffer && address == 0x4070)
        return esdi_mca_buffer_read(&sector_buffer);
    uint8_t value = shadow[address];
    if (address == 0x4072) {
        printf("PC=%04x R %04x=%02x DPL=%02x\n", cpu->mPC, address,
               value, cpu->mSFR[REG_DPL]);
        diagnostic_read = cpu->mPC == 0x10f8 && value == 0
            && cpu->mSFR[REG_DPL] == 0xab && diagnostic_writes == 0x0f
            && memcmp(shadow + 0x4074, "\x55\x55\x55\x55", 4) == 0
            && control_history[0] == 0xc0 && control_history[1] == 0xc2;
    }
    return value;
}

int
main(int argc, char **argv)
{
    unsigned char rom[16384];
    struct em8051 cpu = {0};
    if (argc == 1)
        return test_paging();
    const int trace_asic = argc == 3 && strcmp(argv[2], "--trace-asic") == 0;
    model_ecc = argc == 3 && strcmp(argv[2], "--test-ecc") == 0;
    model_buffer = argc == 3 && strcmp(argv[2], "--test-board-post") == 0;
    test_mailbox = argc == 3 && strcmp(argv[2], "--test-reset-mailbox") == 0;
    if (argc == 3 && strcmp(argv[2], "--test-drive-config") == 0)
        test_drive = 1;
    if (argc == 3 && strcmp(argv[2], "--test-drive-no-complete") == 0)
        test_drive = 2;
    test_mailbox |= test_drive != 0;
    model_buffer |= test_mailbox;
    model_ecc |= model_buffer;
    if (argc != 2 && !trace_asic && !model_ecc)
        return EXIT_FAILURE;
    FILE *f = fopen(argv[1], "rb");
    if (!f)
        return EXIT_FAILURE;
    int valid = fread(rom, 1, sizeof(rom), f) == sizeof(rom) && fgetc(f) == EOF && !ferror(f);
    fclose(f);
    if (!valid)
        return EXIT_FAILURE;

    cpu.mCodeMem = rom;
    cpu.mCodeMemMaxIdx = sizeof(rom) - 1;
    if (trace_asic || model_ecc) {
        cpu.xread = shadow_read;
        cpu.xwrite = shadow_write;
        cpu.sfrread[REG_P3] = test_mailbox ? mailbox_p3 : NULL;
        cpu.sfrread[REG_P1] = test_drive ? drive_p1 : NULL;
        cpu.sfrwrite[REG_P3] = test_drive ? drive_p3_write : NULL;
        reset(&cpu, false);
        int eoi_sent = 0;
        int failed_substep = 0;
        int query_sent = 0;
        unsigned status_wait = 0;
        for (unsigned cycle = 0; cycle < 10000000; cycle++) {
            if (cpu.mPC >= sizeof(rom))
                return EXIT_FAILURE;
            if (model_buffer && !test_mailbox && cpu.mPC == 0x0c74) {
                puts("Firmware passed local board POST");
                return EXIT_SUCCESS;
            }
            if (model_buffer && cpu.mPC == 0x0d05) {
                fprintf(stderr, "Board POST failed: %02x\n", cpu.mSFR[REG_ACC]);
                return EXIT_FAILURE;
            }
            if (model_ecc && !model_buffer && cpu.mPC == 0x0c5c) {
                printf("ECC POST vectors returned carry=%u\n", cpu.mSFR[REG_PSW] >> 7);
                return (cpu.mSFR[REG_PSW] & 0x80) ? EXIT_FAILURE : EXIT_SUCCESS;
            }
            if (diagnostic_read && cpu.mPC == 0x0c5c) {
                printf("ASIC self-test substep B=%02x carry=%u\n",
                       cpu.mSFR[REG_B], cpu.mSFR[REG_PSW] >> 7);
                failed_substep = cpu.mSFR[REG_B] == 1
                    && (cpu.mSFR[REG_PSW] & 0x80);
            }
            if (failed_substep && cpu.mPC == 0x0d05) {
                printf("POST failure A=%02x B=%02x\n",
                       cpu.mSFR[REG_ACC], cpu.mSFR[REG_B]);
                diagnostic_failure = cpu.mSFR[REG_ACC] == 6
                    && cpu.mSFR[REG_B] == 0;
                break;
            }
            if (test_mailbox && mailbox.interrupt_pending) {
                if (!reset_observed) {
                    printf("Reset mailbox ISR=%02x status=%04x\n",
                           mailbox.interrupt_status, mailbox.status);
                    if (mailbox.interrupt_status != 0xea || !mailbox.status_full
                        || mailbox.status != 0x0100)
                        return EXIT_FAILURE;
                    reset_observed = 1;
                    mailbox.status_full = false;
                } else {
                    response_isr = mailbox.interrupt_status;
                }
                mailbox.interrupt_pending = false;
            }
            if (test_mailbox && reset_observed && !eoi_sent) {
                mailbox.attention = 0xe2;
                mailbox.attention_pending = true;
                eoi_sent = 1;
            }
            if (command_pending && command_index < 2 && !mailbox.command_full) {
                mailbox.command = config_command[command_index++];
                mailbox.command_full = true;
            }
            /* Let a word remain full across several MCU instructions. */
            if (query_sent && mailbox.status_full && ++status_wait == 32) {
                status_wait = 0;
                if (response_count >= sizeof(response_words) / sizeof(response_words[0]))
                    return EXIT_FAILURE;
                response_words[response_count++] = mailbox.status;
                mailbox.status_full = false;
            }
            if (test_mailbox && !drive_active && eoi_sent && !mailbox.attention_pending && cpu.mPC == 0x0120) {
                puts("Firmware accepted reset EOI and entered drive initialization");
                if (!test_drive)
                    return EXIT_SUCCESS;
                drive_active = 1;
            }
            if (test_drive && drive_active && !query_sent && cpu.mPC == 0x01d4
                && cpu.mLowerData[0x4c] == 0x80) {
                unsigned valid = (shadow[0x803d] >> 4) & 1;
                printf("Drive configuration valid=%u, serial requests=%u\n",
                       valid, config_requests);
                if (valid != (test_drive == 1)
                    || config_requests != (test_drive == 1 ? 7u : 0u))
                    return EXIT_FAILURE;
                mailbox.attention = 1;
                mailbox.attention_pending = true;
                query_sent = 1;
            }
            if (query_sent && response_isr && response_count
                && response_count == (response_words[0] >> 8)) {
                printf("Get Configuration ISR=%02x", response_isr);
                for (unsigned index = 0; index < response_count; index++)
                    printf(" %04x", response_words[index]);
                puts("");
                if (test_drive == 1) {
                    static const uint16_t geometry[] = {
                        0x0609, 0x0004, 0x2800, 0x0002, 0x0247, 0x2307
                    };
                    return response_isr == 1 && response_count == 6
                        && memcmp(response_words, geometry, sizeof(geometry)) == 0
                        && media_delivered && defect_map_accepted && seek_requests == 1
                        ? EXIT_SUCCESS : EXIT_FAILURE;
                }
                static const uint16_t pc004_failure[] = {
                    0x0709, 0x0c00, 0x1816, 0x0141, 0, 0, 0xc3c4
                };
                return response_isr == 0x0c && response_count == 7
                    && memcmp(response_words, pc004_failure, sizeof(pc004_failure)) == 0
                    ? EXIT_SUCCESS : EXIT_FAILURE;
            }
            if (test_drive == 1 && cpu.mPC == 0x2870)
                defect_map_accepted = 1;
            tick(&cpu);
        }
        if (test_drive)
            fprintf(stderr, "Drive test timed out: PC=%04x ISR=%02x words=%u\n",
                    cpu.mPC, response_isr, response_count);
        return diagnostic_failure ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    cpu.xread = bus_read;
    cpu.xwrite = bus_write;
    reset(&cpu, false);
    for (unsigned cycle = 0; cycle < 10000 && !observed; cycle++) {
        if (cpu.mPC >= sizeof(rom))
            return EXIT_FAILURE;
        tick(&cpu);
    }
    return expected ? EXIT_SUCCESS : EXIT_FAILURE;
}
