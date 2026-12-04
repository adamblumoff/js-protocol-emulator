; Three wrap ranges in one IMEM image. SM0 RX LSB-first (in_base=jmp_pin).
; SM1 TX LSB-first (tx_src=3, sideset_pin=out_base). Both tick at 8x baud.
; SM2 uses tap_internal, watches SM1 TX, ticks at chip clock and pushes one
; timestamp low byte per edge, starting with a falling edge (TX idles high).
.wrap_target
rx:     WAIT 1 PIN 0
        WAIT 0 PIN 0 [7]
        SET X, 7 [3]
rxbit:  IN PINS, 1 [6]
        JMP X-- rxbit
        JMP PIN rxok
        JMP rx
rxok:   PUSH BLOCK
.wrap
tx:     SET PINDIRS, 1 side 1
        PULL BLOCK
        SET X, 7 side 0 [7]
txbit:  OUT PINS, 1 [6]
        JMP X-- txbit
txend:  SET PINS, 1 [7]
sniff:  WAIT 0 EDGE 0
        PUSH BLOCK TS_LO
        WAIT 1 EDGE 0
snifend: PUSH BLOCK TS_LO
