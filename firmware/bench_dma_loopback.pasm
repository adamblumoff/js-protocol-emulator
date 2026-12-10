; Bench loopback for tools/bench_suite.py stage 3: DMA-A -> SM0 -> uio[7:0] -> SM1 -> DMA-B.
; 40 MHz chip clock, CLKDIV 1 on both engines, banked IMEM (SM0 = bank 0, SM1 = bank 1).
;
; flags  2 LA     SM0 -> logic analyzer   raised once when SM0 starts (LA_CTRL trig_mode 2)
;        3 STB    SM0 -> SM1              the byte on uio[7:0] is settled (auto-cleared)

.program tx
; SM0: wrap = whole program. Every TX FIFO byte (DMA-A, with the CRC-32 FCS appended)
; drives uio[7:0] for exactly 18 clocks; the strobe comes 8 clocks after the pins change
; (registered pad + 2-flop input synchroniser = 3 clocks), so SM1 samples a settled byte.
        MOV PINDIRS, ~NULL      ; drive uio[7:0]
        IRQ SET 2               ; trigger the logic analyzer
loop:   PULL BLOCK              ; 1 clock
        OUT PINS, 8 [7]         ; 8 clocks: byte on the pins
        IRQ SET 3 [7]           ; 8 clocks: strobe SM1
        JMP loop                ; 1 clock

.program rx
; SM1: in_base 0, wrap = whole program. DMA-B drains the RX FIFO into bank 0.
.wrap_target
        WAIT 1 IRQ 11           ; strobe (flag 3, auto-clear)
        IN PINS, 8
        PUSH BLOCK
.wrap
