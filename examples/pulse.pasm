; One symbol per FIFO byte, bit 0 first. Idle low on uio0.
.wrap_target
        SET PINDIRS, 1
        PULL BLOCK
        OUT X, 1
        JMP !X, short
        SET PINS, 1 [5]  ; one = 6 ticks high
        JMP idle side 0
short:  SET PINS, 1 [1]  ; zero = 2 ticks high
idle:   SET PINS, 0
.wrap
