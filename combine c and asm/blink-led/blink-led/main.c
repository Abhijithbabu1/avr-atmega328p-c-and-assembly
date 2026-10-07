/*
 * blink-led.c
 *
 * Created: 14-04-2026 10.33.19 AM
 * Author : ABHIJITH
 */ 

#define F_CPU 16000000UL

#include <avr/io.h>
#include <util/delay.h>

extern void toggle_led(void);

int main(void)
{
	DDRB |= (1<<5);

	while (1)
	{
		toggle_led();
		_delay_ms(50000000);
	}
}