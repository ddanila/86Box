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
static int host_attention;

static uint8_t
mailbox_p3(struct em8051 *cpu, uint8_t address)
{
    (void)address;
    return (cpu->mSFR[REG_P3] & ~4) | (host_attention ? 4 : 0);
}

static void
shadow_write(struct em8051 *cpu, uint16_t address, uint8_t value)
{
    shadow[address] = value;
    if (test_mailbox && address == 0xc003 && !reset_observed) {
        printf("Reset mailbox ISR=%02x status=%02x%02x\n",
               value, shadow[0xc001], shadow[0xc000]);
        reset_observed = value == 0xea && shadow[0xc000] == 0
            && shadow[0xc001] == 1;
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
    if (test_mailbox && address == 0xc005)
        return host_attention ? 1 : 0;
    if (test_mailbox && address == 0xc003 && host_attention) {
        host_attention = 0;
        return 0xe2;
    }
    if (model_ecc && (address == 0x4072 || address == 0x4073))
        return esdi_mca_ecc_read(&ecc, address - 0x4070);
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
        reset(&cpu, false);
        int eoi_sent = 0;
        int failed_substep = 0;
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
            if (test_mailbox && reset_observed && !eoi_sent) {
                host_attention = 1;
                eoi_sent = 1;
            }
            if (test_mailbox && eoi_sent && !host_attention && cpu.mPC == 0x0120) {
                puts("Firmware accepted reset EOI and entered drive initialization");
                return EXIT_SUCCESS;
            }
            tick(&cpu);
        }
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
