; out_base and sideset_pin = TX. Shift right. Tick = baud * 8.
.wrap_target
idle:   SET PINDIRS, 1 side 1
byte:   PULL BLOCK
        SET X, 7 side 0 [7]
bit:    OUT PINS, 1 [6]
        JMP X-- bit
        SET PINS, 1 [7]
.wrap
