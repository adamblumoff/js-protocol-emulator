; 48 MHz chip clock. Wire SM uses CLKDIV=4 (8 ticks/bit = 1.5 Mb/s).
; J is D+=0 D-=1: out_base=D+, out_base+1=D-. Shift right.
; Feeding four NRZI levels per descriptor amortizes reload over the last cell.
; See usb_packet_words() for hardware CRC/stuff capture and descriptor format.
.origin 0
four:   OUT DIFF, 1 [7]
three:  OUT DIFF, 1 [7]
two:    OUT DIFF, 1 [7]
one:    OUT DIFF, 1 [5]
        PULL BLOCK
        OUT PC, 4
eop:    SET SE0, 0 [7]
        SET SE0, 0 [7]
        SET SE0, 2 [7]
        SET PINDIRS, 0
.wrap_target
wire:   PULL BLOCK
        SET DELAY_EXT, 15  ; fill two more FIFO entries before asserting the wire
        SET SE0, 2
        SET PINDIRS, 3
        OUT PC, 4
.wrap

; Preparation stage. Encode on internal output 8 (not the USB connector).
; Encoder, capture SM both use CLKDIV=1. Configure separate wrap bounds.
encode: PULL BLOCK
        IRQ SET 0
encend: OUT DIFF, 1 BTU
capture: WAIT 1 IRQ 8
        MOV X, X
        IN PINS, 1
        IN PINS, 1
capend: PUSH BLOCK
