/*
 * uart_cmd.h
 *
 * USART1 (PA9 TX, PA10 RX) ASCII command interface for the mouseum mouse
 * emulator. Lines are terminated by \r or \n; tokens are whitespace-separated.
 *
 * Command set (case-insensitive):
 *   M <dx> <dy>     Relative move. dx/dy clamped to [-127, 127].
 *   H <dx> <dy>     Human-like Bezier move (blocks until finished).
 *   L | R | C       Left / right / middle click (press + 20 ms + release).
 *   D <mask>        Press buttons. Bitmask: 1=L, 2=R, 4=M (so 3 = L+R).
 *   U <mask>        Release the specified buttons.
 *   Z               Release all buttons.
 *   W <delta>       Scroll wheel. delta clamped to [-127, 127].
 *   A               Toggle autowalk demo. Off after reset.
 *   ?               Print this help.
 *
 * Every command replies with one line: "OK\r\n" or "ERR <reason>\r\n".
 * Serial settings: 115200 8N1, no flow control.
 */

#ifndef UART_CMD_H
#define UART_CMD_H

#include <stdint.h>
#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Bring up USART1 + GPIO + NVIC and arm RX interrupts. Call once after
 * MX_GPIO_Init() and the USB stack init in main(). */
void    UartCmd_Init(void);

/* Drain the RX ring buffer in the main loop, execute any complete commands.
 * Non-blocking: returns immediately if no full line is available. */
void    UartCmd_Poll(void);

/* Reprint the welcome banner periodically (every ~1.5 s) until the host has
 * sent at least one byte. Lets the user open PuTTY at any time and still see
 * a prompt within a second or two, without needing to reset the board. */
void    UartCmd_Announce(void);

/* Called from the USART1 ISR with each freshly received byte. */
void    UartCmd_OnRxByte(uint8_t b);

/* Send a NUL-terminated string out USART1 (blocking, short timeout). */
void    UartCmd_Print(const char *s);

/* Current chord of held buttons (1=L, 2=R, 4=M). MoveMouseHuman() reads this
 * so that buttons held via UART stay pressed across a long move. */
uint8_t UartCmd_Buttons(void);

/* Whether the autowalk demo is currently enabled. */
uint8_t UartCmd_AutoWalkEnabled(void);

#ifdef __cplusplus
}
#endif

#endif /* UART_CMD_H */
