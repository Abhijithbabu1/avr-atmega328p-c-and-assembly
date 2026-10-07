
/*
 * toggle.s
 *
 * Created: 14-04-2026 10.55.32 AM
 *  Author: ABHIJITH
 */ 
 .global toggle_led

toggle_led:
    SBI 0x03, 5   ; Toggle pin using PINB
    RET