/*
 * main.c
 * Created: 14-04-2026
 * Author : ABHIJITH
 */

#define F_CPU 16000000UL
#include <avr/io.h>
#include <util/delay.h>
#include <stdio.h>
#include <string.h>

extern void toggle_led(void);

/* ?? UART FUNCTIONS ?? */
void uart_init(void) {
    UBRR0H = 0;
    UBRR0L = 103;          // 9600 baud @ 16MHz
    UCSR0B = (1<<TXEN0);   // Enable TX only
    UCSR0C = (1<<UCSZ01) | (1<<UCSZ00);  // 8N1
}

void uart_putchar(char c) {
    while (!(UCSR0A & (1<<UDRE0)));  // Wait until buffer empty
    UDR0 = c;
}

void uart_print(const char *str) {
    while (*str) {
        uart_putchar(*str++);
    }
}

void uart_println(const char *str) {
    uart_print(str);
    uart_putchar('\r');
    uart_putchar('\n');
}

// Print unsigned integer
void uart_print_uint(uint16_t num) {
    char buf[6];
    itoa(num, buf, 10);
    uart_print(buf);
}

/* ?? MAIN ?? */
int main(void) {
    DDRB |= (1<<5);    // PB5 as output
    uart_init();

    uint16_t count = 1;

    while (1) {
        toggle_led();

        // Print: "ABHIJITH LED BLINK 1"
        uart_print("ABHIJITH LED BLINK ");
        uart_print_uint(count);
        uart_println("");   // newline

        count++;

        _delay_ms(500);    // 500ms blink interval
    }
}