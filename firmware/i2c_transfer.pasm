; I2C controller for writes, reads and repeated starts. Ten ticks per bit: six low, four high.
; Open-drain SDA = out_base = in_base, SCL = base+1 = sideset_pin. Shift left.
; TX, three entries per byte: the byte (0xFF to read), the ninth bit in bit 7 (1 releases SDA,
; 0 acknowledges a byte read), then where to go: the address of byte, again or stop.
; RX, two entries per byte: the byte seen on SDA, then the ninth bit (0 = acknowledged).
; SCL stays low while the program waits for the host. I2cController in tools/rp2350_driver.py
; decides the next step after it has seen the ninth bit.
.wrap_target
        SET PINS, 3 [6]         ; STOP, then bus free time
        PULL BLOCK              ; address
start:  MOV X, X side 1
        WAIT 1 PIN 1 [4]        ; setup time of a repeated START
        SET PINS, 2 [4]         ; START
        JMP load side 0
byte:   PULL BLOCK
load:   SET X, 7
bit:    OUT PINS, 1 side 0 [4]
        MOV X, X side 1
        WAIT 1 PIN 1 [1]        ; clock stretching
        IN PINS, 1
        JMP X-- bit side 0
        PUSH BLOCK
        PULL BLOCK
        OUT PINS, 1 [4]
        MOV X, X side 1
        WAIT 1 PIN 1 [1]
        IN PINS, 1
        MOV X, X side 0
        PUSH BLOCK
        PULL BLOCK
        OUT PC, 8
again:  SET PINS, 1 [4]         ; release SDA while SCL is low
        PULL BLOCK              ; address
        JMP start
stop:   SET PINS, 0 [4]
        MOV X, X side 1
        WAIT 1 PIN 1 [4]
.wrap
