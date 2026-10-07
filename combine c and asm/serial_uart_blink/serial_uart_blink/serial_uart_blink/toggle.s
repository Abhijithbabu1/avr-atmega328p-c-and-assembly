/*
 * toggle.s
 * Author: ABHIJITH
 */
.global toggle_led
toggle_led:
    SBI 0x03, 5     ; Toggle PB5 via PINB
    RET