; in_base=data, clock=in_base+1, jmp_pin=data. Shift right. Require one
; high and one low clock level per bit. This avoids losing narrow edge events.
; Configure BTU_CFG=0x40, CRC_POLY=1, CRC_INIT=0. A 1-bit XOR LFSR
; checks odd parity across the eight data bits and the parity bit.
.wrap_target
start:  WAIT 1 PIN 1
        WAIT 0 PIN 1
        JMP PIN start
        IRQ BTU_RST
        SET X, 7
data:   WAIT 1 PIN 1
        WAIT 0 PIN 1
        IN PINS, 1 BTU
        JMP X-- data
        MOV Y, ISR
        WAIT 1 PIN 1
        WAIT 0 PIN 1
        IN PINS, 1 BTU
        WAIT 1 PIN 1
        WAIT 0 PIN 1
        JMP PIN valid
        JMP start
valid:  MOV X, CRC_TS
        JMP !X start
        MOV ISR, Y
        PUSH BLOCK
.wrap
