; Bench IRQ line check (tools/bench_suite.py stage 1). SM3, bank 3, out_base 8
; (uo_out[1] = the Pico 2 IRQ input, PIN_OWNER_HI[1:0] = 3), shift right: each TX
; FIFO byte's bit 0 drives the IRQ line.
.wrap_target
        PULL BLOCK
        OUT PINS, 1
.wrap
