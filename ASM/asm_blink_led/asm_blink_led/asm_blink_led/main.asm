;
; asm_blink_led.asm
;
; Created: 14-04-2026 12.13.55 PM
; Author : ABHIJITH
;


; Replace with your application code
.include "m328pdef.inc"

; ===== RESET VECTOR =====
.org 0x0000
    rjmp main

; ===== MAIN PROGRAM =====
main:
    ; Set PB5 (Arduino pin 13) as output
    ldi r16, (1<<DDB5)
    out DDRB, r16

loop:
    ; Toggle LED (PINB5)
    sbi PINB, 5

    ; Delay
    rcall delay

    rjmp loop

; ===== DELAY FUNCTION =====
delay:
    ldi r18, 255
d1:
    ldi r19, 255
d2:
    dec r19
    brne d2
    dec r18
    brne d1
    ret