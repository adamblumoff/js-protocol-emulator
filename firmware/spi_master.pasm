; out_base = MOSI, out_base+1 = SCK, in_base = MISO, sideset_pin = SCK.
; MSB first. Set output inversion on SCK for CPOL=1. Select the matching
; entry and wrap bounds for CPHA. SS is controlled by the board/application.
; Four engine ticks per half clock allow the synchronized MISO to settle.
.wrap_target
cpha0:  SET PINDIRS, 3 side 0
        PULL BLOCK
        SET X, 7
mode0:  OUT PINS, 1 side 0 [3]
        IN PINS, 1 side 1 [2]
        JMP X-- mode0
end0:   PUSH BLOCK side 0
.wrap
cpha1:  SET PINDIRS, 3 side 0
        PULL BLOCK
        SET X, 7
mode1:  OUT PINS, 1 side 1 [3]
        IN PINS, 1 side 0 [2]
        JMP X-- mode1
end1:   PUSH BLOCK side 0
