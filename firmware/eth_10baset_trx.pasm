; 10BASE-T transceiver: 10 Mb/s Manchester TX + RX at a 40 MHz chip clock.
; Pins: uio0 = TD (logic level into an external line driver; the pad's output enable
; is the driver enable, released = line idle), uio1 = RD (logic level from a squelched
; line receiver, low when idle). IEEE 802.3 Manchester: a 1 is low then high.
;
; flags  0 GO    host -> tx    send the frame armed in DMA-A (auto-cleared)
;        1 EOF   SM3 (or standalone DPLL RX) -> DMA-B commit
;        2 TRIG  tx -> DMA-A   start streaming the payload (DMA-A trigger flag)
;        3 EOF   SM3 -> DMA-A  commit the second receive phase
;        5 DMA_B_DONE, 7 CRC32_OK  (hardware: frame received, FCS residue good)

.program tx
; SM0, bank 0. CLKDIV 1: 4 clocks per bit, 2 per half bit. OD_MASK inverts uio0, so
; SET PINS 0 drives the pad high and the BTU's Manchester coder (bit, then ~bit) emits
; IEEE polarity. Shift right, autopull 8 from the TX FIFO (DMA-A, with the hardware
; CRC-32 FCS appended), wrap = pay with wrap_cond 2: the loop ends with the last FCS bit.
; Idle: a link pulse (NLP: pad high for 100 ns), then a wait of three nested 8-bit counts
; Z (kept in the otherwise unused ISR), X and Y; GO is polled every Y + 5 clocks. The host
; patches the immediates (rp2350_driver.eth_tx_image): NLP period =
; (Z + 1) * ((X + 1) * (Y + 5) + 6) + 7 clocks, 16 ms by default.
idle:   SET Y, 31               ; Z (low 5 bits)
        SET Y_HI, 7             ; Z (high 3 bits)
        MOV ISR, Y
mid:    SET X, 31               ; X
        SET X_HI, 7
outer:  SET Y, 31               ; Y
        SET Y_HI, 7
        WAIT 1 IRQ 8 TIMEOUT    ; GO (flag 0, auto-cleared)?
        JMP FLAG tmo
        JMP frame
tmo:    JMP X-- outer
        MOV X, ISR
        JMP X-- zdec
nlp:    SET PINDIRS, 1 [3]      ; NLP: pad high (the pin value is 0 = high)
        SET PINDIRS, 0
        JMP idle
zdec:   MOV ISR, X
        JMP mid
frame:  IRQ SET 2               ; DMA-A starts filling the TX FIFO (OSR first)
        SET X, 30
        SET PINS, 1
        SET PINDIRS, 1 [1]      ; preamble bit 0, first half: low 2 clocks
pre:    SET PINS, 0 [3]         ; 31 x (high 4, low 4): bits 1..62 of 1010...10
        SET PINS, 1 [2]
        JMP X-- pre
        SET PINS, 0 [1]         ; bit 62 (1) second half
        SET PINS, 1 [1]         ; SFD bit 63 (1): low, high
        SET PINS, 0 [1]
pay:    OUT PINS, 1 BTU [1]     ; DA .. FCS, 4 clocks per bit, no gaps
        SET PINS, 0 [7]         ; TP_IDL: high for 300 ns after the last bit
        SET PINS, 0 [3]
        SET PINDIRS, 0          ; release the driver (line idle); pc 31 -> 0 = idle

.program rx
; Standalone DPLL receiver for eth_start_plan. Virtual pin 14 follows the
; last accepted mid-bit edge. At four clocks/bit, a boundary sampled one
; clock late can fall in the three-to-five-clock window. Eth10BaseTTrx
; uses the fixed-rate entries below instead.
; Shift right, autopush 8 (DMA-B drains the RX FIFO into bank 0 and feeds the CRC-32
; unit), flag = carrier loss only, wrap = data with wrap_cond 1.
w:      WAIT 1 PIN 0            ; a 1 (stalls over 0s and while there is no carrier)
c:      JMP PIN data            ; the bit after a 1: another 1 ends the SFD (..1011)
        JMP FLAG w              ; carrier lost (or a stale flag): hunt again
        JMP PIN data
        JMP PIN c               ; 1, 0, 1, 0 ...: still a preamble
        JMP w
data:   IN PINS, 1              ; DA .. FCS, one bit per tick, until carrier loss
eof:    IRQ SET 1               ; EOF: DMA-B completes and checks the CRC-32 residue
        MOV ISR, NULL           ; drop the bits sampled after the FCS
        JMP FLAG w
        JMP w

; Fixed-rate receiver pair. Both lock to the first rising preamble midpoint.
; Sample the second half of each bit on clock 0 (SM1) or 1 (SM2) relative
; to that edge. Do not move the sampling point on a bit-boundary edge.
; Check the next preamble 1 at +8/+9, so one link pulse cannot start RX.
late:   WAIT 1 EDGE 0 [7]
        JMP again
early:  WAIT 1 EDGE 0 [6]
        JMP again
hunt:   JMP PIN bits [3]        ; after a 1, a second 1 ends the SFD
again:  JMP PIN hunt [3]        ; 10 followed by 1, else wrap to acquisition
bits:   IN PINS, 1 [2]
        JMP bits

; SM3 sees every RD sample. Require a second rising edge to ignore a lone
; link pulse. Six consecutive low clocks exceed the longest Manchester low
; (four clocks plus one of uncertainty). Commit both DMAs before another
; byte can collect after TP_IDL. The next arm restarts all three receivers.
guard:  SET Y, 9
        WAIT 1 EDGE 0
        WAIT 1 EDGE 0 TIMEOUT
        JMP FLAG guard
watch:  JMP PIN watch
        JMP PIN watch
        JMP PIN watch
        JMP PIN watch
        JMP PIN watch
        JMP PIN watch
        IRQ SET 1
        IRQ SET 3
park:   JMP park
