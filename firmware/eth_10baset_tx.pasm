; Logic-level Manchester TX into an external differential line driver.
; 40 MHz chip clock, CLKDIV=2, BTU_CFG.line_mode=2, shift right, and
; sideset_pin=out_base. Invert the pad for the opposite line polarity.
; Each FIFO descriptor carries up to four Manchester data bits in its high
; nibble. Its low nibble selects the matching suffix of zero/one below. This
; final bit's halves are generated during PULL and OUT PC (no timing gap).
; Supply descriptors via a linked producer or a FIFO kept ahead of the wire.
; One final descriptor jumps to end and releases the driver after the last bit.
.origin 0
end:    SET PINDIRS, 0
        JMP start
zero:   OUT PINS, 1 BTU
        OUT PINS, 1 BTU
        OUT PINS, 1 BTU
        OUT PINS, 1 BTU
        PULL BLOCK side 0
        OUT PC, 4 side tog
one:    OUT PINS, 1 BTU
        OUT PINS, 1 BTU
        OUT PINS, 1 BTU
        OUT PINS, 1 BTU
        PULL BLOCK side 1
        OUT PC, 4 side tog
.wrap_target
start:  PULL BLOCK
        SET PINDIRS, 1 side 1  ; first preamble bit begins at driver enable
        OUT PC, 4 side 0
.wrap
