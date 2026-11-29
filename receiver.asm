;===================================================================
; receiver.asm  -  Wireless Optical Command System (RX board)
; ATmega32 @ 8 MHz
;
;   PD2        <- data optocoupler output (from transmitter)
;   PB0        -> ACK optocoupler LED (back to transmitter)
;   PC0, PC1   -> L293D IN1, IN2 (DC motor)
;   PB1        -> red LED : last frame was bad (no ACK sent)
;   PORTA      -> last accepted DATA byte (LED bar, for debugging)
;
; Frame: [SYNC] 0x00 | SEQ | DATA | CHK | 0xFF
;===================================================================
.INCLUDE "M32DEF.INC"

.DEF SEQ     = R20
.DEF DATA    = R21
.DEF LASTSEQ = R22

.EQU FRAME    = 0x0060
.EQU ACK_BYTE = 0xAA

.ORG 0x0000
    RJMP RESET

.INCLUDE "optolink.inc"

RESET:
    LDI  R16,HIGH(RAMEND)
    OUT  SPH,R16
    LDI  R16,LOW(RAMEND)
    OUT  SPL,R16

    RCALL LINK_INIT
    LDI  R16,0xFF
    OUT  DDRA,R16               ; PORTA = debug output
    SBI  DDRC,0                 ; motor IN1
    SBI  DDRC,1                 ; motor IN2
    SBI  DDRB,1                 ; error LED
    LDI  LASTSEQ,0x55           ; "nothing received yet"

;---------------- wait for SYNC, read 5 bytes into SRAM ------------
MAIN:
    RCALL RX_SYNC
    BRCS MAIN

    LDI  XL,LOW(FRAME)
    LDI  XH,HIGH(FRAME)
    LDI  R25,5
RD_LOOP:
    RCALL RX_BYTE
    BRCS BAD_FRAME
    ST   X+,R16
    DEC  R25
    BRNE RD_LOOP

;---------------- check the whole frame -----------------------------
    LDI  XL,LOW(FRAME)
    LDI  XH,HIGH(FRAME)
    LD   R16,X+                 ; START
    CPI  R16,0x00
    BRNE BAD_FRAME
    LD   SEQ,X+
    LD   DATA,X+
    LD   R23,X+                 ; received checksum
    LD   R16,X+                 ; STOP
    CPI  R16,0xFF
    BRNE BAD_FRAME
    RCALL CHECKSUM              ; R16 = expected checksum
    CP   R16,R23
    BRNE BAD_FRAME

;---------------- good frame ----------------------------------------
    CBI  PORTB,1
    RCALL TX_ACK
    CP   SEQ,LASTSEQ
    BREQ MAIN                   ; duplicate (our ACK was lost): don't redo
    MOV  LASTSEQ,SEQ
    OUT  PORTA,DATA
    RCALL EXECUTE
    RJMP MAIN

BAD_FRAME:
    SBI  PORTB,1                ; no ACK -> transmitter will retransmit
    RJMP MAIN

;------------------------------------------------------------------
; TX_ACK : SYNC + 0xAA + 0xAA on the return link
TX_ACK:
    LDI  R24,5
    RCALL DELAY_MS              ; give the TX time to start listening
    RCALL TX_SYNC
    LDI  R16,ACK_BYTE
    RCALL TX_BYTE
    LDI  R16,ACK_BYTE
    RCALL TX_BYTE
    RET

;------------------------------------------------------------------
; EXECUTE : 'F' forward, 'R' reverse, anything else = stop
EXECUTE:
    CPI  DATA,'F'
    BRNE EX_R
    SBI  PORTC,0
    CBI  PORTC,1
    RET
EX_R:
    CPI  DATA,'R'
    BRNE EX_S
    CBI  PORTC,0
    SBI  PORTC,1
    RET
EX_S:
    CBI  PORTC,0
    CBI  PORTC,1
    RET
