/*
 * blink_led.c
 *
 * Created: 13-04-2026 5.13.09 PM
 * Author : ABHIJITH
 */ 

#include <avr/io.h>


int main(void)
{
    /* Replace with your application code */
	DDRB |= (1<<5);  // Pin 13 output
    while (1) 
    {
		PORTB ^= (1<<5);  // Toggle LED
    }
}

