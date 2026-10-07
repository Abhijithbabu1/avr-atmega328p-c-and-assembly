#define F_CPU 16000000UL
#include <avr/io.h>

extern void toggle_led(void);

int main(void)
{
	DDRB |= (1<<5);   // LED output

	/* ?? UART 1 Mbps ?? */
	UCSR0A = (1<<U2X0);   // Double speed mode

	UBRR0H = 0;
	UBRR0L = 1;           // 1 Mbps @16MHz

	UCSR0B = (1<<TXEN0);  // Enable TX
	UCSR0C = (1<<UCSZ01) | (1<<UCSZ00); // 8N1

	while (1)
	{
		toggle_led();   // ASM (2 cycles)

		// ?? MAX SPEED SEND
		while (!(UCSR0A & (1<<UDRE0)));
		UDR0 = 'A';
	}
}