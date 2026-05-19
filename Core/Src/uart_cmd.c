/*
 * uart_cmd.c — see uart_cmd.h for the command grammar.
 *
 * Design notes:
 *  - RX is interrupt-driven (RXNE), pushing bytes into a lock-free SPSC ring.
 *    Producer = ISR; consumer = main-loop UartCmd_Poll().
 *  - TX is plain blocking HAL_UART_Transmit with a short timeout: replies are
 *    tiny ("OK\r\n") so blocking is cheap and avoids ISR/TX state machine.
 *  - The parser sits in main context, so calling HAL_Delay() (e.g. for click
 *    debounce or USBD_BUSY backoff) is safe.
 */

#include "uart_cmd.h"
#include "usbd_hid.h"
#include "usb_device.h"
#include <stdlib.h>
#include <string.h>

/* ---- Externals from main.c ---- */
extern USBD_HandleTypeDef hUsbDeviceFS;
extern void MoveMouseHuman(int16_t targetX, int16_t targetY);

/* ---- HID report layout (mirror of main.c's Mouse_Report) ---- */
typedef struct {
    uint8_t buttons;
    int8_t  x;
    int8_t  y;
    int8_t  wheel;
} HidMouseReport;

/* ---- Module state ---- */
UART_HandleTypeDef huart1;

#define RX_BUF_SIZE    256u   /* must be power of 2 for the mask trick below */
#define RX_BUF_MASK    (RX_BUF_SIZE - 1u)
#define LINE_BUF_SIZE   64u

static volatile uint8_t  rx_buf[RX_BUF_SIZE];
static volatile uint16_t rx_head;  /* written by ISR  */
static volatile uint16_t rx_tail;  /* written by main */

static char     line_buf[LINE_BUF_SIZE];
static uint16_t line_len;
static uint8_t  last_was_cr;       /* swallow the \n in a CRLF pair */

static uint8_t  current_buttons;   /* held-button chord, see UartCmd_Buttons() */
static uint8_t  autowalk_enabled;  /* toggled by 'A' command */

/* Periodic-banner state. rx_seen latches the moment the host sends anything
 * (set in the ISR-side byte handler); after that, UartCmd_Announce() becomes
 * a no-op so the terminal isn't spammed during normal use. */
static volatile uint8_t rx_seen;
static uint32_t         last_announce_tick;
#define ANNOUNCE_PERIOD_MS  1500u

/* ---- Internal helpers ---- */

static void send_report(int8_t dx, int8_t dy, int8_t wheel)
{
    HidMouseReport r = { current_buttons, dx, dy, wheel };
    uint8_t status;
    /* Retry while the IN endpoint is still busy so we don't drop edges. */
    do {
        status = USBD_HID_SendReport(&hUsbDeviceFS, (uint8_t *)&r, sizeof(r));
        if (status == USBD_BUSY) {
            HAL_Delay(1);
        }
    } while (status == USBD_BUSY);
}

static void click(uint8_t mask)
{
    current_buttons |= mask;
    send_report(0, 0, 0);
    HAL_Delay(20);                 /* short debounce so the host registers it */
    current_buttons &= (uint8_t)~mask;
    send_report(0, 0, 0);
}

static int clamp_i8(long v)
{
    if (v < -127) return -127;
    if (v >  127) return  127;
    return (int)v;
}

static char up(char c)
{
    return (c >= 'a' && c <= 'z') ? (char)(c - 'a' + 'A') : c;
}

static void print_help(void)
{
    UartCmd_Print(
        "mouseum UART commands (115200 8N1):\r\n"
        "  M <dx> <dy>   relative move, dx/dy in [-127..127]\r\n"
        "  H <dx> <dy>   human-like Bezier move\r\n"
        "  L | R | C     left / right / middle click\r\n"
        "  D <mask>      press buttons (1=L 2=R 4=M, sum for chord)\r\n"
        "  U <mask>      release the specified buttons\r\n"
        "  Z             release all buttons\r\n"
        "  W <delta>     scroll wheel, delta in [-127..127]\r\n"
        "  A             toggle autowalk demo (off after reset)\r\n"
        "  ?             this help\r\n"
    );
}

/* Parse a single complete (NUL-terminated, no \r/\n) command line. */
static void parse_line(char *line)
{
    while (*line == ' ' || *line == '\t') line++;
    if (*line == '\0') return;

    char cmd = up(*line++);
    char *p  = line;

    switch (cmd) {
    case 'M': {
        char *end;
        long dx = strtol(p, &end, 10); if (end == p) goto bad;
        p = end;
        long dy = strtol(p, &end, 10); if (end == p) goto bad;
        send_report((int8_t)clamp_i8(dx), (int8_t)clamp_i8(dy), 0);
        UartCmd_Print("OK\r\n");
        break;
    }
    case 'H': {
        char *end;
        long dx = strtol(p, &end, 10); if (end == p) goto bad;
        p = end;
        long dy = strtol(p, &end, 10); if (end == p) goto bad;
        MoveMouseHuman((int16_t)dx, (int16_t)dy);
        UartCmd_Print("OK\r\n");
        break;
    }
    case 'L': click(0x01); UartCmd_Print("OK\r\n"); break;
    case 'R': click(0x02); UartCmd_Print("OK\r\n"); break;
    case 'C': click(0x04); UartCmd_Print("OK\r\n"); break;

    case 'D': {
        char *end;
        long m = strtol(p, &end, 10); if (end == p) goto bad;
        current_buttons |= (uint8_t)(m & 0x07);
        send_report(0, 0, 0);
        UartCmd_Print("OK\r\n");
        break;
    }
    case 'U': {
        char *end;
        long m = strtol(p, &end, 10); if (end == p) goto bad;
        current_buttons &= (uint8_t)~(m & 0x07);
        send_report(0, 0, 0);
        UartCmd_Print("OK\r\n");
        break;
    }
    case 'Z':
        current_buttons = 0;
        send_report(0, 0, 0);
        UartCmd_Print("OK\r\n");
        break;

    case 'W': {
        char *end;
        long w = strtol(p, &end, 10); if (end == p) goto bad;
        send_report(0, 0, (int8_t)clamp_i8(w));
        UartCmd_Print("OK\r\n");
        break;
    }
    case 'A':
        autowalk_enabled = !autowalk_enabled;
        UartCmd_Print(autowalk_enabled ? "OK autowalk=on\r\n"
                                       : "OK autowalk=off\r\n");
        break;

    case '?':
        print_help();
        break;

    default:
        UartCmd_Print("ERR unknown\r\n");
        break;
    }
    return;

bad:
    UartCmd_Print("ERR args\r\n");
}

/* ---- Public API ---- */

void UartCmd_Init(void)
{
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* PA9 = USART1_TX, PA10 = USART1_RX, both AF7. */
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin       = GPIO_PIN_9 | GPIO_PIN_10;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;     /* idle-high; avoids spurious break */
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &gpio);

    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = 115200;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) {
        /* If UART fails to start we still want the rest of the firmware
         * (USB HID + PA0 button) to keep working — just skip ISR enable. */
        return;
    }

    /* USB OTG_FS sits at priority 0 (preempt). Keep UART strictly lower so
     * USB packet timing wins arbitration. */
    HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_RXNE);

    UartCmd_Print("\r\nmouseum ready. type ? for help.\r\n");
    /* Seed the periodic-banner pacer so it waits a full period before the
     * next reprint instead of double-printing immediately. */
    last_announce_tick = HAL_GetTick();
}

void UartCmd_OnRxByte(uint8_t b)
{
    /* Latch first-byte-from-host so the periodic banner shuts up. We set
     * this even if the ring is full and we drop the byte — what matters is
     * that *something* arrived, meaning the user is connected. */
    rx_seen = 1;

    uint16_t head = rx_head;
    uint16_t next = (uint16_t)((head + 1u) & RX_BUF_MASK);
    if (next != rx_tail) {           /* drop byte if buffer is full */
        rx_buf[head] = b;
        rx_head = next;
    }
}

void UartCmd_Announce(void)
{
    if (rx_seen) return;
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_announce_tick) < ANNOUNCE_PERIOD_MS) return;
    last_announce_tick = now;
    UartCmd_Print("\r\nmouseum ready. type ? for help.\r\n");
}

void UartCmd_Poll(void)
{
    while (rx_tail != rx_head) {
        uint8_t b = rx_buf[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1u) & RX_BUF_MASK);

        /* CRLF: if we just processed a \r and the next byte is \n, swallow
         * it so the terminal doesn't get an extra blank line and the parser
         * doesn't see a phantom empty command. */
        if (b == '\n' && last_was_cr) {
            last_was_cr = 0;
            continue;
        }
        last_was_cr = (b == '\r');

        if (b == '\r' || b == '\n') {
            /* Always echo a clean CRLF regardless of what we received. */
            UartCmd_Print("\r\n");
            if (line_len > 0) {
                line_buf[line_len] = '\0';
                parse_line(line_buf);
                line_len = 0;
            }
        } else if (b == '\b' || b == 0x7F) {
            /* Destructive backspace: erase from buffer AND from screen.
             * "\b \b" = move-back, overwrite-with-space, move-back. */
            if (line_len > 0) {
                line_len--;
                UartCmd_Print("\b \b");
            }
        } else if (b >= 0x20 && b < 0x7F) {
            /* Printable ASCII only — store and echo. Drop silently when
             * the line buffer is full so a long paste can't overrun. */
            if (line_len < LINE_BUF_SIZE - 1u) {
                line_buf[line_len++] = (char)b;
                HAL_UART_Transmit(&huart1, &b, 1, 10);
            }
        }
        /* Other control bytes (Ctrl-C, escape sequences, etc.) are dropped
         * with no echo so they can't poison the pending line. */
    }
}

void UartCmd_Print(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

uint8_t UartCmd_Buttons(void)         { return current_buttons; }
uint8_t UartCmd_AutoWalkEnabled(void) { return autowalk_enabled; }
