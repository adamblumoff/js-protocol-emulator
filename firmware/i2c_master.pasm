; Open-drain SDA=out_base=in_base, SCL=base+1=sideset_pin. Shift left.
; FIFO: byte count minus one, address/RW, then payload. RX: ACK (0) or NACK (1)
; after each byte. This program supports I2C write transactions.
.wrap_target
start:  SET PINS, 3
        WAIT 1 PIN 1
        PULL BLOCK
        MOV Y, OSR
        SET PINS, 2 [3]
byte:   PULL BLOCK side 0
        SET X, 7
bit:    OUT PINS, 1 side 0 [2]
        MOV X, X side 1
        WAIT 1 PIN 1 [3]
        JMP X-- bit side 0
        SET PINS, 1 [2]
        MOV X, X side 1
        WAIT 1 PIN 1 [2]
        IN PINS, 1
        PUSH BLOCK side 0
        JMP Y-- byte
        SET PINS, 0 [2]
        MOV X, X side 1
        WAIT 1 PIN 1 [2]
        SET PINS, 3 [3]
.wrap
