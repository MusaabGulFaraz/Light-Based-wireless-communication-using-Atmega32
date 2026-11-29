;===================================================================
; optolink.inc  -  shared optical link routines (used by BOTH boards)
; ATmega32 @ 8 MHz
;
;   PB0  -> LED of OUR optocoupler      (HIGH = light ON)
;   PD2  <- output of the OTHER optocoupler (pull-up, LOW = light ON)
;
; Bit encoding (pulse width):
;   '0'  = 1 ms light ON , 1 ms OFF
;   '1'  = 2 ms light ON , 1 ms OFF
;   SYNC = 4 ms light ON , 1 ms OFF   (marks the start of a frame/ACK)
;
; Timer0 : CTC, /64, OCR0=124 -> 1 ms ticks for sending (DELAY_MS)
; Timer2 : free running /1024 -> 128 us ticks for measuring pulses
;
; Registers used: R16-R19, R24 (scratch), R20=SEQ, R21=DATA (CHECKSUM)
;===================================================================

.EQU THR_01 = 12        ; < 12 ticks (~1.5 ms)  -> bit '0'
.EQU THR_1S = 23        ; < 23 ticks (~3.0 ms)  -> bit '1', else SYNC

;------------------------------------------------------------------
LINK_INIT:
    SBI  DDRB,0                 ; PB0 = output (LED)
    CBI  PORTB,0                ; light OFF
    CBI  DDRD,2                 ; PD2 = input (photo side)
    SBI  PORTD,2                ; internal pull-up
    LDI  R16,(1<<WGM01)|(1<<CS01)|(1<<CS00)   ; Timer0 CTC, /64
    OUT  TCCR0,R16
    LDI  R16,124                ; 8MHz/64 = 125 kHz -> 125 counts = 1 ms
    OUT  OCR0,R16
    LDI  R16,(1<<CS22)|(1<<CS21)|(1<<CS20)    ; Timer2 /1024
    OUT  TCCR2,R16
    RET

;------------------------------------------------------------------
; DELAY_MS : wait R24 milliseconds (polls OCF0)
DELAY_MS:
    CLR  R17
    OUT  TCNT0,R17
    LDI  R17,(1<<OCF0)
    OUT  TIFR,R17               ; clear flag (write 1)
DLY_WAIT:
    IN   R17,TIFR
    SBRS R17,OCF0
    RJMP DLY_WAIT
    LDI  R17,(1<<OCF0)
    OUT  TIFR,R17
    DEC  R24
    BRNE DLY_WAIT
    RET

;------------------------------------------------------------------
; TX_PULSE : light ON for R24 ms, then OFF for 1 ms
TX_PULSE:
    SBI  PORTB,0
    RCALL DELAY_MS
    CBI  PORTB,0
    LDI  R24,1
    RCALL DELAY_MS
    RET

TX_SYNC:
    LDI  R24,4
    RJMP TX_PULSE

;------------------------------------------------------------------
; TX_BYTE : send R16, MSB first  (R16 is destroyed)
TX_BYTE:
    LDI  R18,8
TXB_LOOP:
    LDI  R24,1                  ; assume '0' -> 1 ms
    LSL  R16                    ; next bit -> carry
    BRCC TXB_SEND
    LDI  R24,2                  ; '1' -> 2 ms
TXB_SEND:
    RCALL TX_PULSE
    DEC  R18
    BRNE TXB_LOOP
    RET

;------------------------------------------------------------------
; RX_PULSE : wait for light, measure how long it stays ON
;   out: R16 = width in 128 us ticks, C=0
;        C=1 on timeout (no light for ~32 ms, or ON for > 32 ms)
RX_PULSE:
    CLR  R17
    OUT  TCNT2,R17
    LDI  R17,(1<<TOV2)
    OUT  TIFR,R17
RXP_WAIT_ON:
    SBIS PIND,2                 ; pin HIGH = dark -> skip
    RJMP RXP_ON
    IN   R17,TIFR
    SBRS R17,TOV2
    RJMP RXP_WAIT_ON
    SEC                         ; timeout
    RET
RXP_ON:
    CLR  R17
    OUT  TCNT2,R17              ; start measuring
    LDI  R17,(1<<TOV2)
    OUT  TIFR,R17
RXP_WAIT_OFF:
    SBIC PIND,2                 ; pin LOW = still light -> skip
    RJMP RXP_OFF
    IN   R17,TIFR
    SBRS R17,TOV2
    RJMP RXP_WAIT_OFF
    SEC                         ; pulse too long
    RET
RXP_OFF:
    IN   R16,TCNT2
    CLC
    RET

;------------------------------------------------------------------
; RX_SYNC : C=0 if the next pulse is a SYNC pulse, C=1 otherwise
RX_SYNC:
    RCALL RX_PULSE
    BRCS RXS_RET
    CPI  R16,THR_1S             ; C=1 if shorter than a sync
RXS_RET:
    RET

;------------------------------------------------------------------
; RX_BYTE : receive 8 bits MSB first -> R16, C=1 on error
RX_BYTE:
    LDI  R18,8
    CLR  R19
RXB_LOOP:
    RCALL RX_PULSE
    BRCS RXB_FAIL
    CPI  R16,THR_1S
    BRSH RXB_FAIL               ; sync in the middle of a byte = error
    LSL  R19
    CPI  R16,THR_01
    BRLO RXB_ZERO
    ORI  R19,0x01
RXB_ZERO:
    DEC  R18
    BRNE RXB_LOOP
    MOV  R16,R19
    CLC
    RET
RXB_FAIL:
    SEC
    RET

;------------------------------------------------------------------
; CHECKSUM : R16 = ~(R20 + R21) with end-around carry
;            (same scheme as the proposal: SEQ + DATA + CHK = 0xFF)
CHECKSUM:
    MOV  R16,R21
    ADD  R16,R20
    BRCC CK_NC
    INC  R16
CK_NC:
    COM  R16
    RET
