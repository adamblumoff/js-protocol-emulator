; in_base and jmp_pin = RX, shift right, 8 ticks/bit.
; After reset require idle high. A low stop bit discards the partial frame.
.wrap_target
idle:   WAIT 1 PIN 0
start:  WAIT 0 PIN 0 [7]
        SET X, 7 [3]
bit:    IN PINS, 1 [6]
        JMP X-- bit
        JMP PIN valid
        JMP idle
valid:  PUSH BLOCK
.wrap
