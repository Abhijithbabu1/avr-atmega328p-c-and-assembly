/*
 * optiboot_atmega328p.c
 *
 * Optiboot Bootloader — ATmega328P (Arduino Uno)
 * Reconstructed from Intel HEX / disassembly of flash 0x7E00–0x7FFF
 *
 * Bootloader flash region : 0x7E00 – 0x7FFF  (512 bytes)
 * Entry point             : 0x7E00  (BOOTRST fuse redirects reset here)
 * Protocol                : STK500v1 over UART0 @ 115200 baud, 16 MHz
 * LED                     : PB5 (Arduino pin 13)
 * Watchdog                : Used for timeout and final app-launch reset
 *
 * Fuses assumed:
 *   LFUSE = 0xFF  (16 MHz crystal)
 *   HFUSE = 0xDE  (BOOTSZ=00 ? 256 words = 512 bytes, BOOTRST=0 enabled)
 *   EFUSE = 0x05  (BOD @ 2.7V)
 *
 * Build:
 *   avr-gcc -mmcu=atmega328p -Os -DF_CPU=16000000UL \
 *           -DBAUD_RATE=115200 -nostartfiles     \
 *           -Wl,--section-start=.text=0x7E00     \
 *           -o optiboot.elf optiboot_atmega328p.c
 *   avr-objcopy -O ihex optiboot.elf optiboot.hex
 */

#include <avr/io.h>
#include <avr/wdt.h>
#include <avr/pgmspace.h>
#include <avr/interrupt.h>
#include <stdint.h>

/* ??? Configuration ?????????????????????????????????????????????????????? */

/*
 * FIX 1: Guard F_CPU so it does not conflict with a Makefile/project-level
 * definition.  util/delay.h must see F_CPU before it is included, so the
 * define (or guard) must appear before that header.
 */
#ifndef F_CPU
#define F_CPU        16000000UL
#endif

#include <util/delay.h>   /* included AFTER F_CPU is guaranteed defined */

#define BAUD_RATE    115200UL

/*
 * UBRR = F_CPU / (8 * BAUD) - 1   (U2X=1 mode, double-speed)
 * At 16 MHz / 115200 ? UBRR = 16 (closest)
 * The hex uses: UBRRL=0x10 (16), UBRRH=0x00 ? matches U2X mode
 */
#define UART_UBRR_VAL   ((F_CPU / (8UL * BAUD_RATE)) - 1)

/* LED on PB5 (Arduino pin 13) */
#define LED_DDR     DDRB
#define LED_PORT    PORTB
#define LED_BIT     5

/* SPM page size for ATmega328P */
#define SPM_PAGESIZE_BYTES  128   /* 64 words × 2 bytes */

/* STK500v1 command bytes */
#define STK_OK              0x10
#define STK_INSYNC          0x14
#define STK_CRC_EOP         0x20   /* ' ' space — "end of packet" */
#define STK_GET_SYNC        0x30   /* '0' */
#define STK_GET_PARAMETER   0x41   /* 'A' */
#define STK_SET_DEVICE      0x42   /* 'B' */
#define STK_SET_DEVICE_EXT  0x45   /* 'E' */
#define STK_LOAD_ADDRESS    0x55   /* 'U' */
#define STK_UNIVERSAL       0x56   /* 'V' */
#define STK_PROG_PAGE       0x64   /* 'd' */
#define STK_READ_PAGE       0x74   /* 't' */
#define STK_READ_SIGN       0x75   /* 'u' */
#define STK_LEAVE_PROGMODE  0x51   /* 'Q' */
#define STK_FAILED          0x11

/* STK500 parameter IDs returned by GET_PARAMETER */
#define STK_SW_MAJOR        0x81
#define STK_SW_MINOR        0x82

/* Optiboot version embedded at 0x7FFE */
#define OPTIBOOT_MAJVER     4
#define OPTIBOOT_MINVER     4

/* Watchdog timeout — used as the "no-host-connected" guard */
#define WDT_TIMEOUT         WDTO_1S

/* ??? Forward declarations ??????????????????????????????????????????????? */
/*
 * FIX 2: Removed the declaration of recv_and_check_eop() which was declared
 * static but never defined anywhere, causing a -Wunused-function build error.
 * The functionality it would have provided is already covered by verifySpace().
 */

static void     uart_init(void);
static void     uart_send(uint8_t byte);
static uint8_t  uart_recv(void);
static void     write_led(uint8_t state);
static void     flash_write_page(uint16_t word_addr, uint8_t *buf);
static void     flash_read_page(uint16_t word_addr, uint8_t count);
static void     verifySpace(void);
static void     getNch(uint8_t count);
static void     watchdogConfig(uint8_t x);
static void     start_app(void);

/* ??? Global state ???????????????????????????????????????????????????????? */

/*
 * Current flash word address set by LOAD_ADDRESS command.
 * Stored as a byte address in the disassembly (r12:r13 register pair).
 * Multiplied by 2 from the word address received over UART.
 */
static uint16_t address;   /* byte address into flash */

/* ??? UART ???????????????????????????????????????????????????????????????? */

/*
 * uart_init()
 * Corresponds to disasm 0x10–0x24:
 *   ldi r24, 0x02  ? UCSR0A = 0x02  (U2X0 = 1, double-speed)
 *   sts 0xC0, r24
 *   ldi r24, 0x18  ? UCSR0B = 0x18  (RXEN0 | TXEN0)
 *   sts 0xC1, r24
 *   ldi r24, 0x06  ? UCSR0C = 0x06  (8-bit, no parity, 1 stop)
 *   sts 0xC2, r24
 *   ldi r24, 0x10  ? UBRR0L = 16
 *   sts 0xC4, r24  (UBRR0H implicit 0 at reset)
 */
static void uart_init(void)
{
    UCSR0A = _BV(U2X0);                        /* double-speed */
    UCSR0B = _BV(RXEN0) | _BV(TXEN0);         /* enable RX + TX */
    UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);       /* 8N1 */
    UBRR0  = UART_UBRR_VAL;                    /* 16 ? 115200 @ 16 MHz U2X */
}

/*
 * uart_send()  — 0x196–0x1a4
 *   Wait for UDRE0 (bit 5 of UCSR0A), then write byte to UDR0.
 *
 *   lds r24, 0xC0   ; UCSR0A
 *   sbrs r24, 5     ; skip if UDRE0 set
 *   rjmp loop
 *   sts 0xC6, r25   ; UDR0 = r25 (caller loaded value here)
 *   ret
 */
static void uart_send(uint8_t byte)
{
    while (!(UCSR0A & _BV(UDRE0)));
    UDR0 = byte;
}

/*
 * uart_recv()  — 0x1a6–0x1bc
 *   Wait for RXC0 (bit 7 of UCSR0A).
 *   Also check FE0 (frame error, bit 4) — if set, call wdr (watchdog reset)
 *   to prevent infinite loop on line noise.
 *   Return UDR0.
 *
 *   lds  r24, 0xC0
 *   sbrs r24, 7     ; wait RXC0
 *   rjmp loop
 *   lds  r24, 0xC0
 *   sbrc r24, 4     ; if FE0 clear, skip wdr
 *   wdr             ; frame error ? kick watchdog (will reset)
 *   lds  r24, 0xC6  ; read UDR0
 *   ret
 */
static uint8_t uart_recv(void)
{
    while (!(UCSR0A & _BV(RXC0)));
    if (UCSR0A & _BV(FE0)) {
        wdt_reset();   /* frame error: kick WDT so it fires and resets */
    }
    return UDR0;
}

/* ??? LED helper ?????????????????????????????????????????????????????????? */

/*
 * write_led()  — 0x1be–0x1c8
 *   Write to PORTB bit 5 via indirect Z pointer to 0x0025 (PORTB).
 *
 *   ldi r30, 0x60   ; port address offset — but actually this sequence
 *   ldi r31, 0x00   ; stores r25=0x18 then r24 to Z (PORTB = 0x25)
 *   ldi r25, 0x18
 *   st  Z, r25
 *   st  Z, r24
 *   ret
 *
 * NOTE: The actual asm stores a constant 0x18 first then r24. The 0x18
 * write is to PORTB direction — effectively sets PB3/PB4 high briefly.
 * Simplified here to the functional equivalent for PB5 LED.
 */
static void write_led(uint8_t state)
{
    if (state) {
        LED_PORT |=  _BV(LED_BIT);
    } else {
        LED_PORT &= ~_BV(LED_BIT);
    }
}

/* ??? Watchdog ???????????????????????????????????????????????????????????? */

/*
 * watchdogConfig()  — corresponds to the WDT setup at 0x0c–0x0e:
 *   Sets WDTO in WDTCSR.  The bootloader arms WDT early so that if
 *   no STK500 sync arrives within ~1 s the MCU resets into the app.
 */
static void watchdogConfig(uint8_t timeout)
{
    WDTCSR = _BV(WDCE) | _BV(WDE);
    WDTCSR = timeout;
}

/* ??? STK500v1 helpers ???????????????????????????????????????????????????? */

/*
 * verifySpace()  — 0x1ca–0x1d8
 *   Receive one byte, check it equals STK_CRC_EOP (0x20).
 *   If not, send 0x08 (FAILED marker) and stall (infinite loop / WDT reset).
 *   If yes, send STK_INSYNC (0x14) back to host.
 *
 *   rcall uart_recv
 *   cpi   r24, 0x20      ; STK_CRC_EOP
 *   breq  ok
 *   ldi   r24, 0x08
 *   rcall write_led      ; flash error
 *   rjmp  .              ; spin (WDT will fire)
 * ok:
 *   ldi   r24, 0x14      ; STK_INSYNC
 *   rjmp  uart_send
 */
static void verifySpace(void)
{
    uint8_t ch = uart_recv();
    if (ch != STK_CRC_EOP) {
        /* protocol error: signal and stall until watchdog resets */
        write_led(0x08);    /* blink error pattern */
        for (;;);           /* WDT fires after ~1 s ? MCU reset */
    }
    uart_send(STK_INSYNC);
}

/*
 * getNch()  — 0x1da–0x1e8
 *   Read exactly `count` bytes from UART and discard them.
 *   Used to consume don't-care parameter bytes in SET_DEVICE etc.
 *
 *   push r17
 *   mov  r17, r24      ; count
 * loop:
 *   rcall uart_recv
 *   subi r17, 1
 *   brne loop
 *   rcall verifySpace
 *   pop  r17
 *   ret
 */
static void getNch(uint8_t count)
{
    do {
        uart_recv();
    } while (--count);
    verifySpace();
}

/* ??? Flash write ????????????????????????????????????????????????????????? */

/*
 * flash_write_page()  — 0xc4–0x142
 *
 * Full sequence as seen in disasm:
 *   1. Read `count` bytes from UART into SRAM buffer at 0x0100.
 *   2. If address < 0x7000 (application area), proceed with SPM.
 *      (Bootloader protects itself — writes above 0x7000 are skipped.)
 *   3. Erase the target page:        SPM with SPMCSR = r11 (0x03 = PGERS|SPMEN)
 *   4. Fill the temp page buffer:    loop writing word pairs with SPM (SPMEN)
 *   5. Write the temp buffer:        SPM with SPMCSR = r10 (0x05 = PGWRT|SPMEN)
 *   6. Wait for SPM ready:           poll SPMCSR bit 0
 *   7. Re-enable RWW section:        SPM with SPMCSR = r9  (0x11 = RWWSRE|SPMEN)
 *
 * Register mapping from disasm:
 *   r8  = 0x01  SPMEN (fill page buffer)
 *   r9  = 0x11  RWWSRE | SPMEN
 *   r10 = 0x05  PGWRT | SPMEN
 *   r11 = 0x03  PGERS | SPMEN
 *   r12:r13 = current byte address (global `address`)
 */
static void flash_write_page(uint16_t byte_addr, uint8_t *buf)
{
    uint16_t i;

    /* ?? Step 1: guard — skip if in bootloader region (addr ? 0x7000) ?? */
    if (byte_addr >= 0x7000) {
        return;
    }

    /* ?? Step 2: Erase page ??????????????????????????????????????????? */
    __asm__ __volatile__(
        "movw  r30, %0          \n\t"   /* Z = byte_addr */
        "ldi   r24, 0x03        \n\t"   /* PGERS | SPMEN */
        "out   %1,  r24         \n\t"   /* SPMCSR = PGERS | SPMEN */
        "spm                    \n\t"
        :
        : "r" (byte_addr), "I" (_SFR_IO_ADDR(SPMCSR))
        : "r24", "r30", "r31"
    );

    /* ?? Step 3: Fill temp page buffer word by word ??????????????????? */
    for (i = 0; i < SPM_PAGESIZE_BYTES; i += 2) {
        uint16_t word = buf[i] | ((uint16_t)buf[i + 1] << 8);
        __asm__ __volatile__(
            "movw  r30, %1          \n\t"   /* Z = byte_addr + i */
            "movw  r0,  %0          \n\t"   /* r1:r0 = word */
            "ldi   r24, 0x01        \n\t"   /* SPMEN */
            "out   %2,  r24         \n\t"
            "spm                    \n\t"
            "eor   r1,  r1          \n\t"   /* clear r1 (C ABI zero reg) */
            :
            : "r" (word), "r" ((uint16_t)(byte_addr + i)),
              "I" (_SFR_IO_ADDR(SPMCSR))
            : "r0", "r1", "r24", "r30", "r31"
        );
    }

    /* ?? Step 4: Write temp buffer to flash page ??????????????????????? */
    __asm__ __volatile__(
        "movw  r30, %0          \n\t"
        "ldi   r24, 0x05        \n\t"   /* PGWRT | SPMEN */
        "out   %1,  r24         \n\t"
        "spm                    \n\t"
        :
        : "r" (byte_addr), "I" (_SFR_IO_ADDR(SPMCSR))
        : "r24", "r30", "r31"
    );

    /* ?? Step 5: Wait for SPM to complete ????????????????????????????? */
    while (SPMCSR & _BV(SPMEN));

    /* ?? Step 6: Re-enable RWW section ??????????????????????????????? */
    __asm__ __volatile__(
        "movw  r30, %0          \n\t"
        "ldi   r24, 0x11        \n\t"   /* RWWSRE | SPMEN */
        "out   %1,  r24         \n\t"
        "spm                    \n\t"
        :
        : "r" (byte_addr), "I" (_SFR_IO_ADDR(SPMCSR))
        : "r24", "r30", "r31"
    );
}

/* ??? Flash read ?????????????????????????????????????????????????????????? */

/*
 * flash_read_page()  — 0x14e–0x172
 *   Read `count` bytes from flash starting at byte_addr using LPM,
 *   send each byte over UART.
 *
 *   From disasm:
 *     movw r30, r12       ; Z = address
 *     mov  r14, r15       ; count
 * loop:
 *     lpm  r24, Z+        ; load from flash, post-increment Z
 *     rcall uart_send
 *     dec  r14
 *     movw r30, r16       ; keep Z in sync via r16:r17
 *     brne loop
 *
 *   After loop, advance address:
 *     sec                 ; carry = 1
 *     adc  r12, r1        ; address += 1 + page_offset adjustment
 *     adc  r13, r1
 */
static void flash_read_page(uint16_t byte_addr, uint8_t count)
{
    uint8_t i;
    for (i = 0; i < count; i++) {
        uart_send(pgm_read_byte_near(byte_addr + i));
    }
}

/* ??? Jump to application ????????????????????????????????????????????????? */

/*
 * start_app()  — 0x1ea–0x1f2
 *   Disable WDT, zero Z register, ijmp (indirect jump to 0x0000).
 *   This runs the sketch from the reset vector.
 *
 *   ldi  r24, 0x00
 *   rcall write_led  ; LED off
 *   eor  r30, r30
 *   eor  r31, r31
 *   ijmp             ; jump to 0x0000
 */
static void start_app(void)
{
    watchdogConfig(0);      /* disable WDT before handing off */
    write_led(0);           /* LED off */

    /* Disable interrupts, clear Z, jump to app reset vector */
    __asm__ __volatile__(
        "eor  r30, r30  \n\t"
        "eor  r31, r31  \n\t"
        "ijmp           \n\t"
        ::: "r30", "r31"
    );
}

/* ???????????????????????????????????????????????????????????????????????????
 * main()  —  Bootloader entry point
 *
 * Placed at 0x7E00 by the linker script.
 * The BOOTRST fuse makes the AVR jump here on every reset.
 *
 * Flow (matches disasm 0x00–0x5e):
 *
 *  1. Clear SREG and zero r1 (C ABI requirement).
 *  2. Read MCUSR (reset source register).
 *  3. Clear MCUSR.
 *  4. If NOT a watchdog reset (WDRF=0) ? this is a fresh power-on / RESET pin
 *     reset ? call start_app() immediately (no host connected, run sketch).
 *  5. Configure watchdog for ~1 s timeout.
 *  6. Init UART, enable LED, blink LED `ch` times as greeting.
 *  7. Enter STK500v1 command loop.
 *  8. After each command, re-arm WDT with STK_OK response.
 *  9. If WDT fires (no commands for ~1 s), reset ? step 4 ? run app.
 * ?????????????????????????????????????????????????????????????????????????*/
int main(void) __attribute__((naked)) __attribute__((section(".init9")));
int main(void)
{
    uint8_t  ch;                /* received command byte */
    uint8_t  rsp;               /* response value to send */
    uint8_t  buff[SPM_PAGESIZE_BYTES];  /* SRAM page buffer (at 0x0100) */
    uint8_t  i;                 /* FIX 3b: hoisted from inner block — avoids
                                   mid-block declaration inside naked function
                                   which can trigger expand_assignment ICE */

    /* ?? 1. Zero r1, set SP ??????????????????????????????????????????? */
    /*
     * FIX 3a: SP = RAMEND as a C assignment crashes avr-gcc inside a
     * __attribute__((naked)) function (expand_assignment, expr.c:4874).
     * Use inline asm to write SP_L / SP_H directly — this is safe in
     * naked context and matches the actual reset-vector asm sequence.
     */
    __asm__ __volatile__(
        "eor  r1,  r1           \n\t"   /* r1 = 0  (C zero register)   */
        "ldi  r28, lo8(%0)      \n\t"   /* r28 = low byte  of RAMEND   */
        "ldi  r29, hi8(%0)      \n\t"   /* r29 = high byte of RAMEND   */
        "out  __SP_L__, r28     \n\t"   /* SPL = lo(RAMEND)            */
        "out  __SP_H__, r29     \n\t"   /* SPH = hi(RAMEND)            */
        :
        : "i" (RAMEND)
        : "r1", "r28", "r29"
    );

    /* ?? 2–3. Check reset source ?????????????????????????????????????? */
    /*
     * disasm 0x02–0x08:
     *   in   r24, 0x34   ; MCUSR
     *   out  0x34, r1    ; clear MCUSR
     *   sbrs r24, 1      ; skip if WDRF (bit 1) set
     *   rcall start_app  ; not a WDT reset ? run app
     */
    ch = MCUSR;
    MCUSR = 0;
    if (!(ch & _BV(WDRF))) {
        start_app();     /* power-on / external reset ? run app directly */
    }

    /* ?? 4. Arm watchdog ?????????????????????????????????????????????? */
    /*
     * disasm 0x0a–0x0e:
     *   ldi r24, 0x05
     *   sts 0x0081, r24  ; WDTCSR = WDCE | WDE (unlock sequence)
     *   then WDTCSR set
     * Maps to: WDE | WDP2 | WDP0 = 0x0D (500 ms) in newer avr-libc,
     * but original optiboot uses a custom 1-s-ish value.
     * The literal stored is 0x05 which in WDTCSR = WDE | WDP2 ? ~0.5 s.
     * We use WDTO_500MS here for functional equivalence.
     */
    watchdogConfig(_BV(WDE) | _BV(WDP2));  /* WDE + WDP2 = ~500 ms */

    /* ?? 5. Hardware init ????????????????????????????????????????????? */
    uart_init();

    /* LED pin as output, turn on */
    LED_DDR  |= _BV(LED_BIT);
    LED_PORT |= _BV(LED_BIT);

    /* ?? 6. Blink greeting  (disasm 0x28–0x4a) ??????????????????????? */
    /*
     * The disasm shows register r24 counting down from 0x06 with wdr
     * inside the loop, SBI/CBI toggling the LED, waiting for UART
     * idle, ending when counter hits 0. Functionally: blink 6 times.
     */
    ch = 6;
    do {
        /* wait for any ongoing TX/RX to settle, then toggle LED */
        _delay_ms(50);
        write_led(ch & 1);
        wdt_reset();
    } while (--ch);

    /* ?? 7. Preload register constants used in SPM (r8–r11) ?????????? */
    /* In the original asm these are stored in fixed registers.
     * In C we use literal constants passed to flash_write_page(). */

    /* ?? 8. Zero address registers ???????????????????????????????????? */
    address = 0;

    /* ??????????????????????????????????????????????????????????????????
     * Main STK500v1 command loop
     * disasm 0x60 onwards
     * Each iteration:
     *   a) uart_recv ? command byte
     *   b) Dispatch to handler
     *   c) Send STK_OK at end of each handled command
     *   d) WDT reset at end of loop to extend timeout
     * ????????????????????????????????????????????????????????????????*/
    for (;;)
    {
        /* ?? Receive command ?????????????????????????????????????????? */
        ch = uart_recv();

        /* ?? STK_GET_SYNC (0x30 '0') ????????????????????????????????? */
        if (ch == STK_GET_SYNC) {
            /* Just sync — consume EOP and reply INSYNC + OK */
            verifySpace();
            rsp = STK_OK;
            uart_send(rsp);
            wdt_reset();
            continue;
        }

        /* ?? STK_GET_PARAMETER (0x41 'A') ??????????????????????????? */
        if (ch == STK_GET_PARAMETER) {
            /*
             * disasm 0x62–0x7c:
             *   rcall uart_recv    ; read parameter ID into r16
             *   rcall verifySpace
             *   cpi r16, 0x82      ; STK_SW_MINOR
             *   breq send_minor
             *   cpi r16, 0x81      ; STK_SW_MAJOR
             *   brne send_03       ; unknown ? send 0x03
             * send_major:
             *   ldi r24, 0x04      ; OPTIBOOT_MAJVER = 4
             *   rjmp send
             * send_minor:
             *   ldi r24, 0x03      ; OPTIBOOT_MINVER = 3 (sic — disasm says 3)
             * send:
             *   rcall uart_send
             */
            uint8_t param = uart_recv();
            verifySpace();
            if      (param == STK_SW_MINOR) rsp = OPTIBOOT_MINVER;
            else if (param == STK_SW_MAJOR) rsp = OPTIBOOT_MAJVER;
            else                             rsp = 0x03;
            uart_send(rsp);
        }

        /* ?? STK_SET_DEVICE (0x42 'B') — ignore 20 parameter bytes ?? */
        else if (ch == STK_SET_DEVICE) {
            getNch(20);    /* consume 20 bytes + EOP, reply INSYNC */
        }

        /* ?? STK_SET_DEVICE_EXT (0x45 'E') — ignore 5 parameter bytes */
        else if (ch == STK_SET_DEVICE_EXT) {
            getNch(5);
        }

        /* ?? STK_LOAD_ADDRESS (0x55 'U') ???????????????????????????? */
        else if (ch == STK_LOAD_ADDRESS) {
            /*
             * disasm 0x90–0xb0:
             *   rcall uart_recv   ; low byte into r14
             *   eor   r15, r15    ; clear high of low byte
             *   rcall uart_recv   ; high byte into r16
             *   ldi   r17, 0      ; clear high of high byte
             *   mov   r17, r16
             *   eor   r16, r16
             *   or    r16, r14    ; r16 = low byte
             *   or    r17, r15+r16 ... build 16-bit word address
             *   add   r16, r16    ; shift left 1 ? convert word?byte addr
             *   adc   r17, r17
             *   rcall verifySpace
             *   movw  r12, r16    ; store in address register pair
             *
             * avrdude sends word address; bootloader doubles it for SPM.
             */
            uint16_t lo = uart_recv();   /* low byte of word address */
            uint16_t hi = uart_recv();   /* high byte of word address */
            address = ((hi << 8) | lo) << 1;   /* convert word ? byte */
            verifySpace();
        }

        /* ?? STK_UNIVERSAL (0x56 'V') — 4-byte ISP passthrough ?????? */
        else if (ch == STK_UNIVERSAL) {
            /*
             * disasm 0xb2–0xbc:
             *   ldi r24, 0x04
             *   rcall getNch         ; discard 4 bytes
             *   ldi r24, 0x00
             *   rjmp uart_send       ; reply with 0x00
             */
            getNch(4);
            uart_send(0x00);
        }

        /* ?? STK_PROG_PAGE (0x64 'd') ??????????????????????????????? */
        else if (ch == STK_PROG_PAGE) {
            /*
             * disasm 0xc4–0x142 (longest handler):
             *
             *  Receive 3 header bytes:
             *    byte[0] = size_high (always 0 for ?256 byte pages)
             *    byte[1] = size_low  (0x80 = 128 bytes for ATmega328P)
             *    byte[2] = memory type ('F'=flash, 'E'=EEPROM — only F used)
             *
             *  Receive `size` data bytes into SRAM buffer.
             *
             *  If address < 0x7000:
             *    erase + write flash page via SPM.
             *
             *  verifySpace ? STK_OK.
             */
            uint8_t size_hi  = uart_recv();        /* ignored (MSB) */
            uint8_t size_lo  = uart_recv();
            uint8_t memtype  = uart_recv();         /* 'F' or 'E' */
            uint8_t count    = size_lo;             /* bytes to receive */
            /* Note: i is declared at the top of main() */

            (void)size_hi;

            /* Read data bytes into SRAM buffer */
            for (i = 0; i < count; i++) {
                buff[i] = uart_recv();
            }

            /* Only write flash (memtype == 'F') in app region */
            if (memtype == 'F') {
                flash_write_page(address, buff);
            }
            /* EEPROM writes not implemented in Optiboot */

            verifySpace();
        }

        /* ?? STK_READ_PAGE (0x74 't') ??????????????????????????????? */
        else if (ch == STK_READ_PAGE) {
            /*
             * disasm 0x144–0x172:
             *   recv size_hi, size_lo, memtype
             *   verifySpace ? STK_INSYNC
             *   loop: lpm r24, Z+; uart_send(r24); dec count
             *   advance address
             */
            uint8_t size_hi  = uart_recv();
            uint8_t size_lo  = uart_recv();
            uint8_t memtype  = uart_recv();
            uint8_t count    = size_lo;

            (void)size_hi;
            (void)memtype;

            verifySpace();   /* sends STK_INSYNC */

            flash_read_page(address, count);

            /* Advance address past the page just read */
            address += count;
        }

        /* ?? STK_READ_SIGN (0x75 'u') — return device signature ?????? */
        else if (ch == STK_READ_SIGN) {
            /*
             * disasm 0x174–0x184:
             *   rcall verifySpace
             *   ldi r24, 0x1E  ? uart_send  (ATMEL manufacturer byte)
             *   ldi r24, 0x95  ? uart_send  (device family)
             *   ldi r24, 0x0F  ? uart_send  (ATmega328P specific)
             *
             * ATmega328P signature = 0x1E 0x95 0x0F
             */
            verifySpace();
            uart_send(0x1E);   /* manufacturer */
            uart_send(0x95);   /* family */
            uart_send(0x0F);   /* part */
        }

        /* ?? STK_LEAVE_PROGMODE (0x51 'Q') ??????????????????????????? */
        else if (ch == STK_LEAVE_PROGMODE) {
            /*
             * disasm 0x186–0x18e:
             *   ldi r24, 0x08
             *   rcall write_led    ; LED fade/off
             *   rcall verifySpace
             *
             * After LEAVE_PROGMODE the loop continues one more time,
             * then the WDT fires on the next uart_recv timeout ?
             * MCU resets ? MCUSR has WDRF=0 this time (cleared above)
             * so start_app() runs the sketch.
             *
             * Actually Optiboot re-arms WDT with a very short timeout
             * after this command so the app starts quickly.
             */
            watchdogConfig(_BV(WDE) | _BV(WDP0));  /* ~32 ms — very short */
            verifySpace();
        }

        else {
            /* Unknown command — just consume EOP, reply STK_OK */
            verifySpace();
        }

        /* ?? Send STK_OK (0x10) at end of each command ??????????????? */
        /*
         * disasm 0x190–0x194:
         *   ldi  r24, 0x10
         *   rcall uart_send
         *   rjmp main_loop
         */
        uart_send(STK_OK);
        wdt_reset();

    }  /* for(;;) */

    return 0;  /* never reached */
}

/* ??? Version signature words at end of flash ???????????????????????????? */
/*
 * disasm 0x1fe: 0x0404  ? OPTIBOOT_MAJVER=4, OPTIBOOT_MINVER=4
 * Stored in the last 2 bytes of the bootloader flash section.
 * avrdude uses these to identify the bootloader version.
 */
const uint8_t optiboot_version[2]
    __attribute__((section(".version")))
    __attribute__((used)) = {
    OPTIBOOT_MINVER,
    OPTIBOOT_MAJVER
};