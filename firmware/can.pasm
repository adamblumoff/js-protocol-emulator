; CAN 2.0A/B node, 11 and 29 bit identifiers, up to 1 Mb/s at a 40 MHz chip clock.
; Pins: uio0 = TXD and uio1 = RXD of a CAN transceiver (1 = recessive).
;   uo_out[1]  link -> parse    no frame on the bus
;   uo_out[2]  tx -> parse      this node is transmitting
;   uo_out[3]  parse -> link    SOF seen, then parse -> tx: CRC good (valid with flag 1)
; can_start_plan() in tools/rp2350_driver.py loads and configures the engines.
;
; flags  0 GO    host -> tx      send the frame DMA-A has queued in the TX FIFO
;        1 END   parse -> tx     CRC delimiter received: drive the ACK slot if uo_out[3]
;
; The node is passive about errors: it withholds the ACK and never sends an error flag.

.program tx
; SM0+SM1 pair, 40 ticks per bit (CLKDIV = clocks per bit / 40). Shift left, autopull 8,
; autopush 8, wrap = nxt with wrap_cond 2. BTU: stuff after five equal bits, CRC-15.
; TX bytes: ones, a 0, then the frame from SOF to its last data bit, ending on a byte.
; RX bytes: one result per GO. 0 acknowledged, 128 no ACK, 3 read dominant while sending
; recessive (arbitration lost), 4 read recessive while sending dominant.
; Every path around the bit loop takes 40 ticks. tN is the tick within the bit.
; The next frame may start 11 recessive bits after an ACK slot. Without a dominant ACK the
; recessive bits run from the CRC through the end of frame, so 17 are needed.
init:   SET PINS, 1 [7]         ; let the other nodes end their ACK
        SET PINDIRS, 1 [7]
        SET X, 2                ; 99 passes of four ticks: 9.9 bits
        SET X_HI, 3
        JMP zero
rst:    SET X, 2                ; 163 passes: 16.3 bits
        SET X_HI, 5
zero:   SET Y, 0                ; the WAITs below are one-tick tests
poll:   WAIT 1 IRQ 9 TIMEOUT    ; END
        JMP FLAG noack
        WAIT 1 ABS 10 TIMEOUT   ; CRC good?
        JMP FLAG rst
ack:    MOV X, X                ; the host patches a delay that ends at the ACK slot
        SET PINS, 0 [1]
        SET DELAY_EXT, 8
        JMP init
noack:  JMP PIN rec
        JMP rst
rec:    JMP X-- poll
        WAIT 1 IRQ 8 TIMEOUT    ; GO
        JMP FLAG poll           ; look again within 26 bits
        IRQ BTU_RST
lead:   OUT X, 1
        JMP X-- lead
        OUT X, 1 BTU side 1     ; SOF
        SET Y, 31               ; the rest of the last bit, or join another node's SOF
        JMP PIN join
        JMP lost                ; it came while the lead-in was removed: too late to join
join:   WAIT 0 PIN 0 TIMEOUT
        SET Y, 15               ; CRC bits
        JMP FLAG drv
        JMP drv
.wrap_target
nxt:    OUT X, 1 BTU [5]        ; t34
drv:    MOV PINS, X             ; t0
        SET DELAY_EXT, 6
        JMP !X dom              ; t30
        JMP PIN ok              ; t31 sample
        JMP lost
dom:    JMP PIN berr            ; t31 sample
ok:     OUT X, STUFF_FLUSH      ; t32: X = stuffed bit and flag, if one is due
        JMP FLAG stf            ; t33
.wrap
        JMP Y-- crc             ; t34, no data left
        MOV X, X [4]
        SET PINS, 1 [4]         ; t0 of the CRC delimiter
        SET DELAY_EXT, 15
        IN PINS, 1              ; t30 of the ACK slot
        IRQ CLEAR 1 side 0 [7]  ; the receiver saw this frame too
        IN NULL, 7 [7]
        JMP init                ; about half a bit after the ACK slot
crc:    OUT X, CRC_BIT          ; t35
        JMP drv [3]
stf:    MOV X, X [1]            ; t34
        JMP drv [3]
berr:   SET PINS, 1
        SET X, 4
        JMP fail
lost:   SET X, 3
fail:   SET Y, 11 side 0        ; drop what is left of the frame, DMA-A included
drop:   PULL NOBLOCK [7]
        JMP Y-- drop
        MOV OSR, NULL
        OUT NULL, 8
        IN X, 8                 ; only now may the host queue a retry
        JMP rst

.program link
; SM2, two ticks per bit at 25 % and 75 % (CLKDIV = clocks per bit / 2, rs_phase half of
; that), resynchronized on every falling edge of RXD. One destuffed bit per RX FIFO entry.
; Side-set uo_out[1]. Restart at end, then wrap = bit with wrap_cond 1.
; A tick in the very clock of the SOF edge would see it before the divider reloads and
; sample the frame half a bit early. The parser's signal comes a few clocks later.
idle:   WAIT 1 ABS 10 side 0    ; 25 % of SOF
bit:    IN PINS, 1 BTU [1]      ; until six equal bits: end of frame, or an error
        WAIT 1 PIN 0
end:    JMP FLAG wake side 1    ; (clears the flag)
wake:   IN PINS, 1 BTU          ; two recessive bits release the parser wherever it is,
        IN PINS, 1 BTU          ; and SOF then starts a new run in the destuffer
        JMP idle

.program parse
; SM3, CLKDIV 1. OSR <- link (tx_src 3, autopull 1, shift right), ISR -> DMA-B (autopush 8,
; shift left). JMP PIN = uo_out[1], in_base = uo_out[2], out_base = uio4, side-set
; uo_out[3]. CRC-15, residue 0x4599 = CRC 0 followed by a 1 delimiter.
; Restart at start, then wrap = last to body.
; Record: 11111 id[10:0] RTR IDE r0 DLC own, then n+1 (4 bits) 111, n data bytes, CRC, 1
; with the last seven bits right aligned in a byte. A 29-bit identifier puts id[17:13]
; after IDE, then a second header 000 id[12:0] RTR r1 r0 DLC own.
; A frame cut short leaves a partial record. The host finds the next one by its CRC.
; OUT PC lands on 0, 2 or 6 = {IDE, RTR, 0}.
        JMP Y-- count           ; 0: data frame. Y = ~DLC, never 0
        JMP start               ; 1: unused
        SET Y, 30               ; 2: remote frame, as DLC 0
count:  MOV Y, ~Y               ; DLC + 1
        IN Y, 4
last:   IN X, 3                 ; ones: 8 * (DLC + 2) bits = data, CRC and delimiter
        IN NULL, 3              ; 6: extended
        SET Y, 19
        JMP copy
body:   MOV Y, ISR              ; these seven bits stay in the record
        JMP X-- copy            ; X = 254: body
check:  MOV PINS, PINS          ; crc_ok (pin 15) to uo_out[3]
        IRQ SET 1               ; END
start:  OUT NULL, 1 side 0      ; keep the link running until it sees the end of frame
        JMP PIN over
        JMP start
over:   IRQ BTU_RST
        PUSH                    ; the last seven bits, or what a cut-off frame left
        WAIT 0 ABS 1 side 1     ; SOF
hunt:   OUT X, 1                ; skip the recessive bits before it
        JMP X-- hunt
        IN X, 5                 ; X = 255 now
        SET Y, 17
copy:   IN OSR, 1
        OUT NULL, 1 BTU
        JMP PIN start           ; frame cut short
        JMP Y-- copy
        JMP X!=Y check          ; Y = 255 after the loop, X = 255 after a header
        MOV Y, ~ISR
        MOV OSR, ::ISR
        IN PINS, 1              ; own
        OUT PC, 3
