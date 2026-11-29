;===================================================================
; transmitter.asm  -  Wireless Optical Command System (TX board)
; ATmega32 @ 8 MHz
;
;   PA0 button -> send 'F' (motor forward)     buttons pull PA low
;   PA1 button -> send 'R' (motor reverse)
;   PA2 button -> send 'S' (motor stop)
;   PA7 switch -> ERROR INJECTION: corrupts checksum on 1st attempt
;   PB0        -> data optocoupler LED (to receiver)
;   PD2        <- ACK optocoupler output (from receiver)
;   PB1        -> green LED : ACK received
;   PB2        -> red LED   : no ACK, retransmitting / gave up
;
; Frame: [SYNC] 0x00 | SEQ | DATA | CHK | 0xFF
;===================================================================
.INCLUDE "M32DEF.INC"

.DEF SEQ   = R20
.DEF DATA  = R21
.DEF TRIES = R22

.EQU FRAME     = 0x0060         ; frame buffer in SRAM
.EQU MAX_TRIES = 5
.EQU ACK_BYTE  = 0xAA           ; ACK = SYNC + 0xAA + 0xAA

.ORG 0x0000
    RJMP RESET

.INCLUDE "optolink.inc"

RESET:
    LDI  R16,HIGH(RAMEND)
    OUT  SPH,R16
    LDI  R16,LOW(RAMEND)
    OUT  SPL,R16

    RCALL LINK_INIT
    CLR  R16
    OUT  DDRA,R16               ; PORTA = inputs
    LDI  R16,0xFF
    OUT  PORTA,R16              ; pull-ups on
    SBI  DDRB,1                 ; green LED
    SBI  DDRB,2                 ; red LED
    CLR  SEQ                    ; sequence starts at 0x00

;---------------- wait for a button --------------------------------
MAIN:
    LDI  DATA,'F'
    SBIS PINA,0
    RJMP SEND
    LDI  DATA,'R'
    SBIS PINA,1
    RJMP SEND
    LDI  DATA,'S'
    SBIS PINA,2
    RJMP SEND
    RJMP MAIN

;---------------- build frame in SRAM, send, wait for ACK ----------
SEND:
    CBI  PORTB,1
    CBI  PORTB,2
    LDI  XL,LOW(FRAME)
    LDI  XH,HIGH(FRAME)
    LDI  R16,0x00               ; START
    ST   X+,R16
    ST   X+,SEQ                 ; SEQ
    ST   X+,DATA                ; DATA
    RCALL CHECKSUM
    ST   X+,R16                 ; CHK
    LDI  R16,0xFF               ; STOP
    ST   X+,R16

    LDI  TRIES,MAX_TRIES
RETRY:
    RCALL TX_FRAME
    RCALL WAIT_ACK
    BRCC GOT_ACK
    SBI  PORTB,2                ; red: timed out -> retransmit
    DEC  TRIES
    BRNE RETRY
    RJMP RELEASE                ; gave up, red stays on

GOT_ACK:
    CBI  PORTB,2
    SBI  PORTB,1                ; green
    COM  SEQ                    ; flip SEQ only AFTER a good ACK

RELEASE:                        ; wait until PA0..PA2 are released
    IN   R16,PINA
    ANDI R16,0x07
    CPI  R16,0x07
    BRNE RELEASE
    RJMP MAIN

;------------------------------------------------------------------
; TX_FRAME : SYNC pulse + the 5 bytes from the SRAM buffer
TX_FRAME:
    RCALL TX_SYNC
    LDI  XL,LOW(FRAME)
    LDI  XH,HIGH(FRAME)
    LDI  R25,5
TXF_LOOP:
    LD   R16,X+
    CPI  R25,2                  ; byte 4 = checksum?
    BRNE TXF_SEND
    CPI  TRIES,MAX_TRIES        ; only on the first attempt
    BRNE TXF_SEND
    SBIC PINA,7                 ; error switch closed (low)?
    RJMP TXF_SEND
    LDI  R17,0x01
    EOR  R16,R17                ; flip one bit -> bad checksum
TXF_SEND:
    RCALL TX_BYTE
    DEC  R25
    BRNE TXF_LOOP
    RET

;------------------------------------------------------------------
; WAIT_ACK : C=0 if SYNC+0xAA+0xAA arrives within ~260 ms
WAIT_ACK:
    LDI  R25,8                  ; 8 x ~32 ms windows
WA_LOOP:
    RCALL RX_SYNC
    BRCC WA_SYNC
    DEC  R25
    BRNE WA_LOOP
    SEC
    RET
WA_SYNC:
    RCALL RX_BYTE
    BRCS WA_RET
    CPI  R16,ACK_BYTE
    BRNE WA_FAIL
    RCALL RX_BYTE
    BRCS WA_RET
    CPI  R16,ACK_BYTE
    BRNE WA_FAIL
    CLC
WA_RET:
    RET
WA_FAIL:
    SEC
    RET
