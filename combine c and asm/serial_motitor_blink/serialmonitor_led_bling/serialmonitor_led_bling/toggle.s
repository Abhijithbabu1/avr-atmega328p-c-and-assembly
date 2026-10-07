
/*
 * toggle.s
 *
 * Created: 14-04-2026 2.54.54 PM
 *  Author: ABHIJITH
 */ 
 .global toggle_led
toggle_led:
    SBI 0x03, 5   ; Toggle PB5 via PINB
    RET
