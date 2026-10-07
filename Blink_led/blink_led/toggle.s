.global toggle_led

toggle_led:
    SBI 0x03, 5   ; Toggle pin using PINB
    RET