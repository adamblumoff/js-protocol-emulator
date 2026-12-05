; Low-speed USB 1.5 Mb/s device: an autonomous SIE on two 64-word engine pairs.
; 40 MHz chip clock. Pins: uio0 = D-, uio1 = D+ (J = D- high, K = D+ high).
;
; flags  0 EOPF  link -> proto   a packet record is complete in the link RX FIFO
;        1 PEND  proto -> link   a handshake decision is pending (IN token for us, or an
;                                expected data stage); cleared when decided
;        2 KA    proto -> link   answer ACK (data stage with a good CRC16)
;        3 KD    proto -> link   answer the IN token (DATA, or NAK if TRIG is unconsumed)
;        4 DMA_A_DONE            (hardware, unused)
;        5 TRIG  proto -> DMA-A  queue the next 8-byte chunk (chunk mode; consumed at once
;                                when the host has armed an IN transfer). DMA_B_DONE
;                                shares it: the host re-arms the SETUP ring before it fills.
;        6 LA_DONE               (hardware: host-side bus reset watch)
;        7 CMT   proto -> DMA-A  host ACKed our DATA: commit the chunk (stays set for the
;                                host to see when DMA-A has cmt_en = 0: a status stage)
; uo_out[7]   DATA toggle of the next IN data packet (proto side-set, link JMP PIN).
; uo_out[5:1] proto state: the handler address for the next DATA packet.

.program link
; SM2+SM3 pair. CLKDIV 8, CLKFRAC 228/256 -> 8.89 clocks/tick, 3 ticks per bit
; (a, b, c). The DPLL resyncs on both D- edges (rs_phase 6) so b samples mid-bit;
; edges the link drives itself are ignored. tap_internal = 1, JMP PIN = uo_out[7].
; BTU: NRZI, USB stuffing after six ones, reflected CRC16 0xA001 seeded 0xFFFF,
; rx_pair (SE0 = both low), complemented CRC out, flag = SE0/EOP only.
; Shift right, autopush/autopull 8, wrap = pay with wrap_cond 2 (while bytes remain).
; Y = 0 whenever the link hunts. Outside a transmission the OSR holds a byte, which
; blocks autopull: a chunk queued by DMA-A waits in the TX FIFO.
wait0:  WAIT 0 PIN 0            ; a0: D- low = first K of SYNC (or an SE0)
        IN PINS, 1 BTU          ; b0: NRZI history is stale: bit 0 of byte S is junk
        SET X, 13 [1]           ; c0 a1
sp:     IN PINS, 1 BTU          ; b1..b14: SYNC bits 1..7, PID bits 0..6
        JMP X-- sp [1]
        IN PINS, 1 BTU          ; b15: PID bit 7
        IRQ CRC_RST [1]         ; c15 a16: the CRC16 covers what follows the PID
data:   IN PINS, 1 BTU
        JMP FLAG eop            ; two SE0 samples: end of packet
        JMP data
hpid:   OUT DIFF, 1 BTU         ; handshake PID bits 0..6
        JMP Y-- hpid [1]
        OUT DIFF, 1 BTU         ; bit 7
        JMP eopx [1]
        JMP wait0               ; (unused: keeps eopx at the end of the image)
; Six instructions from here to wait0: the host may start its next packet 2 bit times
; after SE0 -> J.
eop:    PUSH CRC_LO             ; record trailer = CRC16 register (residue 0xB001)
        MOV ISR, ::CRC_TS       ; CRC_HI, and drop the SE0 samples from the ISR
        PUSH
        WAIT 1 IRQ 1 TIMEOUT    ; decision pending? (sampled before EOPF: no race)
        IRQ SET 0               ; EOPF
        JMP FLAG wait0          ; no: hunt
        WAIT 1 IRQ 11 TIMEOUT   ; KD: answer an IN token
        JMP FLAG nd
        WAIT 1 IRQ 13 TIMEOUT   ; TRIG unconsumed: nothing armed -> NAK
        JMP FLAG dat
        SET X, 26
        SET X_HI, 2             ; 0x5A NAK
        JMP hs
nd:     WAIT 0 IRQ 1            ; data stage: wait for the CRC16 verdict
        WAIT 1 IRQ 10 TIMEOUT   ; KA
        JMP FLAG wait0          ; bad packet: no handshake
        SET X, 18
        SET X_HI, 6             ; 0xD2 ACK
hs:     MOV OSR, X
        SET X, 0                ; class: handshake
        JMP sync
dat:    JMP PIN d1              ; DATA toggle
        SET X, 3
        SET X_HI, 6             ; 0xC3 DATA0
        JMP dw
d1:     SET X, 11
        SET X_HI, 2             ; 0x4B DATA1
dw:     MOV OSR, X              ; X != 0: class data
sync:   SET SE0, 2 [2]          ; SYNC: K J K J K J K K
        SET SE0, 1 [2]
        SET SE0, 2 [2]
        SET SE0, 1 [2]
        SET SE0, 2 [2]
        SET SE0, 1 [2]
        SET SE0, 2 [3]
        SET Y, 6
        JMP !X hpid
dpid:   OUT DIFF, 1 BTU         ; data PID bits 0..6 (BTU NRZI starts at K)
        JMP Y-- dpid [1]
        OUT DIFF, 1 BTU         ; bit 7
        IRQ CRC_RST [1]
pay:    OUT DIFF, 1 BTU [2]     ; payload from DMA-A (skipped for a zero-length packet)
        OUT DIFF, CRC_ALL [2]   ; complemented CRC16 + any stuffed bit it leaves pending
eopx:   SET SE0, 0 [4]          ; EOP: 2 bit times SE0 ...
        IRQ BTU_RST             ; (NRZI back to K, runs 0)
        SET SE0, 1 [2]          ; ... 1 bit time J
        SET PINDIRS, 0          ; release the bus
        MOV OSR, NULL
        SET Y, 0                ; falls through to wait0 (pc 63 -> 0)

.program proto
; SM0+SM1 pair, CLKDIV 1. OSR <- link records (tx_src 2, autopull 8, shift right).
; ISR -> host ring (autopush 8, shift left) drained by DMA-B into bank 0.
; CRC register = expected token bytes {byte 2, byte 1} for (address, EP0), written by
; the host through CRC_INIT. With poly 1 MSB-first, CRC_FEED XORs bits into it; CRC_RES
; = that value after the CRC16 residue bytes 0x01 0xB0 (host computed).
; A record is S, PID, payload..., CRC_LO, CRC_HI; EOPF marks its end. PID[5:0] of a PID
; whose check field is valid selects a landing pad (OUT 33, IN 41, SETUP 45, DATA0 3,
; DATA1 11, ACK 18). An LS device never sees the other ten valid PIDs.
dr:     OUT NULL, 8             ; 0: drain loop body (wrap, while bytes remain)
        JMP FLAG fw
        JMP top
pD0:    MOV PC, PINS            ; 3: DATA0 -> data-stage handler
top:    OUT NULL, 8             ; S
        OUT X, 8                ; PID
        MOV ISR, ~X
        IN X, 4                 ; ISR = {~type, type}
        MOV Y, ISR
        JMP X!=Y junk           ; check field is not the complement of the type
        MOV PC, X
pD1:    MOV PC, PINS            ; 11: DATA1
dsetup: IRQ SET 1               ; SETUP data stage: decision pending
        SET Y, 9
fwd:    IN OSR, 8               ; 8 request bytes + CRC16 into the host ring
        OUT NULL, 8
        JMP Y-- fwd
        JMP chk
pACK:   IRQ SET 7 side tog      ; 18: host ACK: commit the chunk, flip the toggle
        SET PINS, junk
        JMP tw
dout:   IRQ SET 1               ; OUT data stage (zero-length status packet)
        OUT NULL, 8             ; its CRC16
        OUT NULL, 8
chk:    SET Y, 15
fd:     OUT CRC_FEED, 1         ; trailer into the CRC: crc_ok = residue 0xB001
        JMP Y-- fd
        JMP PIN good
        JMP done
junk:   IRQ CLEAR 1             ; no handshake
        SET PINS, junk          ; a DATA packet now is not ours either
        JMP drain
        JMP junk                ; 32 (unused)
pOUT:   SET PINS, dout          ; 33
        JMP tok
good:   IRQ SET 2 side 1        ; ACK; the next IN data stage starts with DATA1
done:   WAIT 1 IRQ 8            ; after EOPF, so the link has sampled PEND
        IRQ CRC_RST             ; restore the address pattern from CRC_INIT
        IRQ CLEAR 1
        SET PINS, junk
        JMP top
pIN:    IRQ SET 1               ; 41: IN: decision pending
        SET PINS, junk
        JMP tok
        JMP junk                ; 44 (unused)
pSETUP: SET PINS, dsetup        ; 45
tok:    OUT X, 8                ; address | endpoint bit 0
        MOV Y, CRC_TS
        JMP X!=Y junk
        OUT X, 8                ; endpoint bits 3:1 | CRC5
        MOV Y, ::CRC_TS
        JMP X!=Y junk
tw:     SET Y, 0                ; token / ACK: wait for EOP, drop the trailer
        WAIT 1 IRQ 8            ; EOPF
        OUT NULL, 8
        OUT NULL, 8
        WAIT 1 IRQ 1 TIMEOUT    ; an IN token for us?
        JMP FLAG top
        IRQ SET 5               ; TRIG: DMA-A queues the chunk at once if armed
        IRQ SET 3               ; KD
        IRQ CLEAR 1
        JMP top
drain:  SET Y, 0                ; wait for EOPF, then empty the FIFO
fw:     WAIT 1 IRQ 8 TIMEOUT    ; 63, falls into dr at 0
