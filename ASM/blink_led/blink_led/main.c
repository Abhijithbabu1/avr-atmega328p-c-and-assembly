/*
 * blink_led.c
 *
 * Created: 14-04-2026 12.03.34 PM
 * Author : ABHIJITH
 */ 

#define F_CPU 16000000UL

#include <avr/io.h>
#include <util/delay.h>

int main(void)
{
	DDRB |= (1<<5);   // Set pin 13 as output

	while (1)
	{
		asm volatile ("sbi 0x03, 5");  // Toggle PINB5 (fastest)
		_delay_ms(500);
	}
}