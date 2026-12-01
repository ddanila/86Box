The MIT-licensed CPU core comes from jarikomppa/emu8051 at
5dc681275151c4a5d7b85ec9ff4ceb1b25abd5a8. Only the instruction,
disassembler and execution core sources are imported. The two MOVX @Ri
handlers use the P2 latch for external address bits 15..8 on an 80C31.

The experimental `esdi_firmware_mca` controller runs revision 0004 from
`roms/hdd/esdi/15f6587.bin` (16 KiB, SHA-256
`ef9a537b6abd13d3dbc9cb9fe71e31c709a915a29563265b204329e6736ac6ec`).
It also uses the existing 90X8969 and 90X8970 x86 option ROMs. The controller
uses the Adapter/A POS layout and maps guest I/O to the MCU mailbox. The
clock currently assumes a 12 MHz oscillator. An attached image supplies
geometry for serial configuration. For discovery, the media engine
synthesizes a decoded, empty primary defect map. The firmware buffer
commands support DMA to and from all 16 KiB of adapter RAM. Read Data
stages up to 32 decoded sectors. Single-sector Write Data honors image
write protection. Both operations transfer 512-byte sectors through the
firmware media registers and DMA. Streaming beyond one adapter buffer,
multi-sector writes, and media formatting still need implementation.

The controller setting `missing_complete=1` makes attached drives
assert Ready while withholding Command Complete. The original firmware
then returns the PC004 Get Configuration error through the MCA mailbox.
