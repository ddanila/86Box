The MIT-licensed CPU core comes from jarikomppa/emu8051 at
5dc681275151c4a5d7b85ec9ff4ceb1b25abd5a8. Only the instruction,
disassembler and execution core sources are imported. The two MOVX @Ri
handlers use the P2 latch for external address bits 15..8 on an 80C31.
