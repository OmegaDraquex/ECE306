//==============================================================================
// File Name: serial.c
// Description: Dual-UART communication subsystem and ECE 306 Project 09
//              ESP32-WROOM IoT implementation for MSP430FR2355:
//              - eUSCI_A0: J9 header interface (ESP32-WROOM IoT Module)
//              - eUSCI_A1: J14 header interface (eZ-FET USB Backchannel to PC)
//              - P3.7 IOT_EN active-low hardware reset sequencing (>= 100ms)
//              - UCA1 PC receive gate (pc_tx_enabled blocks FRAM->PC TX until
//                first character is received from the PC per Project 9 Step 13)
//              - Transparent UCA1 <-> UCA0 passthrough with '^' FRAM command
//                interception (^^, ^F 115,200, ^S 9,600)
//              - Automatic ESP32 TCP Server initialization (AT+SYSSTORE=0,
//                AT+CIPMUX=1, AT+CIPSERVER=1,8181, AT+CWJAP?, AT+CIFSR)
//              - SSID and split IPv4 address parsing & centered 4-line display
//              - +IPD PIN-authenticated motion command queue (^1234F/B/R/Lxxxx)
//                supporting single and multi-command packets with lcd_BIG_mid()
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+ / TI CGT MSP430 v21.6+
//==============================================================================

#include "msp430.h"
#include <string.h>
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/serial.h"
#include "Include/menus.h"

//------------------------------------------------------------------------------
// Centered 10-character baud display strings for DOGS104 LCD
//------------------------------------------------------------------------------
const char baud_disp_115k[] = " 115,200  ";
const char baud_disp_460k[] = " 460,800  ";
const char baud_disp_9600[] = "  9,600   ";

//------------------------------------------------------------------------------
// Circular Ring Buffers for eUSCI_A0 (J9 IoT) and eUSCI_A1 (J14 PC)
//------------------------------------------------------------------------------
static Serial_Ring_t uca0_rx_ring;
static Serial_Ring_t uca0_tx_ring;
static Serial_Ring_t uca1_rx_ring;
static Serial_Ring_t uca1_tx_ring;

//------------------------------------------------------------------------------
// Global Serial & Project 09 State Variables
//------------------------------------------------------------------------------
volatile unsigned char current_baud_idx = BAUD_INDEX_115200;
volatile unsigned char pc_tx_enabled    = FALSE;
volatile unsigned char iot_fsm_state    = IOT_STATE_RESET_LOW;

// Formatted 10-character LCD strings (+ null terminator)
char iot_ssid[11]           = "   ncsu   ";
char iot_ip_line1[11]       = " 000.000  ";
char iot_ip_line2[11]       = " 000.000  ";
char iot_active_cmd_str[11] = "  READY   ";

// Motion Command Queue State
static IoT_Motion_Cmd_t iot_cmd_queue[IOT_CMD_QUEUE_SIZE];
static unsigned char iot_cmd_head        = 0;
static unsigned char iot_cmd_tail        = 0;
unsigned char iot_cmd_queue_count        = 0;

// Timing & Line Parser State
static unsigned int iot_state_ticks      = 0;
static unsigned int iot_last_ticks       = 0;
static unsigned int iot_cmd_ticks_left   = 0;
static unsigned int iot_hold_ticks_left  = 0;

// Line accumulation buffers for UCA0 (IoT responses) and UCA1 ('^' FRAM cmds)
static char uca0_line_buf[IOT_LINE_BUF_SIZE];
static unsigned char uca0_line_len       = 0;

static char uca1_cmd_buf[IOT_LINE_BUF_SIZE];
static unsigned char uca1_cmd_len        = 0;
static volatile unsigned char uca1_caret_mode = FALSE;
static char iot_active_dir               = 'S';

// External display & timer variables
extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;
extern volatile unsigned int time_ticks_5ms;

// Compile-time check for power-of-two ring buffer size
STATIC_ASSERT((SERIAL_RING_SIZE & (SERIAL_RING_SIZE - 1)) == 0, ring_size_must_be_power_of_two);

//------------------------------------------------------------------------------
// Function: Init_Serial_Ring
// Description: Clears indices and zeroes buffer contents for a UART ring buffer.
// Inputs: ring - Pointer to Serial_Ring_t structure
// Outputs: None
// Globals: None
//------------------------------------------------------------------------------
static void Init_Serial_Ring(Serial_Ring_t *ring)
{
    unsigned int i;
    ring->head = 0;
    ring->tail = 0;
    for (i = 0; i < SERIAL_RING_SIZE; i++)
    {
        ring->buffer[i] = 0;
    }
}

//------------------------------------------------------------------------------
// Function: Center_String_10
// Description: Centers a null-terminated string of up to 10 characters into a
//              10-character LCD buffer padded with spaces on both sides.
// Inputs: dst - 11-byte destination buffer
//         src - Source string (not necessarily 10 chars)
//         max_src_len - Maximum characters to copy from src
// Outputs: None
// Globals: None
//------------------------------------------------------------------------------
static void Center_String_10(char *dst, const char *src, unsigned char max_src_len)
{
    unsigned char len = 0;
    unsigned char pad_left;
    unsigned char i;

    while (src[len] != '\0' && src[len] != '"' && src[len] != '\r' &&
           src[len] != '\n' && len < max_src_len && len < LAST_CHAR_INDEX)
    {
        len++;
    }

    for (i = 0; i < LAST_CHAR_INDEX; i++)
    {
        dst[i] = ' ';
    }
    dst[LAST_CHAR_INDEX] = '\0';

    if (len == 0)
    {
        return;
    }

    pad_left = (unsigned char)((LAST_CHAR_INDEX - len) >> 1);
    for (i = 0; i < len; i++)
    {
        dst[pad_left + i] = src[i];
    }
}

//------------------------------------------------------------------------------
// Function: Init_Serial_UCA0
// Description: Configures eUSCI_A0 (P1.6/P1.7, J9 IoT header) in 8-N-1 UART
//              mode clocked from SMCLK (8.0 MHz) at the specified baud index.
// Inputs: baud_idx - BAUD_INDEX_115200, BAUD_INDEX_460800, or BAUD_INDEX_9600
// Outputs: None
// Globals: UCA0CTLW0, UCA0BRW, UCA0MCTLW, UCA0IE
//------------------------------------------------------------------------------
void Init_Serial_UCA0(unsigned char baud_idx)
{
    UCA0CTLW0 = UCSWRST;
    UCA0CTLW0 |= UCSSEL__SMCLK;

    if (baud_idx == BAUD_INDEX_115200)
    {
        UCA0BRW   = BAUD_115200_BRW;
        UCA0MCTLW = BAUD_115200_MCTLW;
    }
    else if (baud_idx == BAUD_INDEX_460800)
    {
        UCA0BRW   = BAUD_460800_BRW;
        UCA0MCTLW = BAUD_460800_MCTLW;
    }
    else
    {
        UCA0BRW   = BAUD_9600_BRW;
        UCA0MCTLW = BAUD_9600_MCTLW;
    }

    UCA0CTLW0 &= ~UCSWRST;
    UCA0IE |= UCRXIE;
}

//------------------------------------------------------------------------------
// Function: Init_Serial_UCA1
// Description: Configures eUSCI_A1 (P4.2/P4.3, J14 USB Backchannel) in 8-N-1
//              UART mode clocked from SMCLK (8.0 MHz). Initializes pc_tx_enabled
//              to FALSE per Project 9 Step 13 so no characters are transmitted
//              to the PC until the PC sends its first character.
// Inputs: baud_idx - BAUD_INDEX_115200, BAUD_INDEX_460800, or BAUD_INDEX_9600
// Outputs: None
// Globals: UCA1CTLW0, UCA1BRW, UCA1MCTLW, UCA1IE, pc_tx_enabled
//------------------------------------------------------------------------------
void Init_Serial_UCA1(unsigned char baud_idx)
{
    pc_tx_enabled = FALSE;

    UCA1CTLW0 = UCSWRST;
    UCA1CTLW0 |= UCSSEL__SMCLK;

    if (baud_idx == BAUD_INDEX_115200)
    {
        UCA1BRW   = BAUD_115200_BRW;
        UCA1MCTLW = BAUD_115200_MCTLW;
    }
    else if (baud_idx == BAUD_INDEX_460800)
    {
        UCA1BRW   = BAUD_460800_BRW;
        UCA1MCTLW = BAUD_460800_MCTLW;
    }
    else
    {
        UCA1BRW   = BAUD_9600_BRW;
        UCA1MCTLW = BAUD_9600_MCTLW;
    }

    UCA1CTLW0 &= ~UCSWRST;
    UCA1IE |= UCRXIE;
}

//------------------------------------------------------------------------------
// Function: Init_Serial
// Description: Initializes ring buffers, configures both UART peripherals at
//              115,200 baud, and initializes the Project 09 IoT state machine.
// Inputs: None
// Outputs: None
// Globals: current_baud_idx, uca0_rx_ring, uca0_tx_ring, uca1_rx_ring, uca1_tx_ring
//------------------------------------------------------------------------------
void Init_Serial(void)
{
    Init_Serial_Ring(&uca0_rx_ring);
    Init_Serial_Ring(&uca0_tx_ring);
    Init_Serial_Ring(&uca1_rx_ring);
    Init_Serial_Ring(&uca1_tx_ring);

    current_baud_idx = BAUD_INDEX_115200;

    Init_Serial_UCA0(current_baud_idx);
    Init_Serial_UCA1(current_baud_idx);

    Init_Project_9_State();
}

//------------------------------------------------------------------------------
// Function: Set_UCA0_Baud
// Description: Dynamically reconfigures the eUSCI_A0 (IoT) baud rate (e.g.
//              between 115,200 for ^F and 9,600 for ^S) without disturbing UCA1.
// Inputs: baud_idx - BAUD_INDEX_115200, BAUD_INDEX_460800, or BAUD_INDEX_9600
// Outputs: None
// Globals: current_baud_idx, UCA0CTLW0, UCA0BRW, UCA0MCTLW, UCA0IE
//------------------------------------------------------------------------------
void Set_UCA0_Baud(unsigned char baud_idx)
{
    UCA0CTLW0 |= UCSWRST;

    if (baud_idx == BAUD_INDEX_115200)
    {
        UCA0BRW   = BAUD_115200_BRW;
        UCA0MCTLW = BAUD_115200_MCTLW;
    }
    else if (baud_idx == BAUD_INDEX_460800)
    {
        UCA0BRW   = BAUD_460800_BRW;
        UCA0MCTLW = BAUD_460800_MCTLW;
    }
    else
    {
        UCA0BRW   = BAUD_9600_BRW;
        UCA0MCTLW = BAUD_9600_MCTLW;
    }

    current_baud_idx = baud_idx;
    Init_Serial_Ring(&uca0_rx_ring);
    Init_Serial_Ring(&uca0_tx_ring);

    UCA0CTLW0 &= ~UCSWRST;
    UCA0IE |= UCRXIE;
}

//------------------------------------------------------------------------------
// Function: Set_Serial_Baud
// Description: Dynamically switches the baud rate for both eUSCI_A0 and eUSCI_A1.
// Inputs: baud_idx - Target baud rate index
// Outputs: None
// Globals: current_baud_idx
//------------------------------------------------------------------------------
void Set_Serial_Baud(unsigned char baud_idx)
{
    Set_UCA0_Baud(baud_idx);

    UCA1CTLW0 |= UCSWRST;
    if (baud_idx == BAUD_INDEX_115200)
    {
        UCA1BRW   = BAUD_115200_BRW;
        UCA1MCTLW = BAUD_115200_MCTLW;
    }
    else if (baud_idx == BAUD_INDEX_460800)
    {
        UCA1BRW   = BAUD_460800_BRW;
        UCA1MCTLW = BAUD_460800_MCTLW;
    }
    else
    {
        UCA1BRW   = BAUD_9600_BRW;
        UCA1MCTLW = BAUD_9600_MCTLW;
    }

    Init_Serial_Ring(&uca1_rx_ring);
    Init_Serial_Ring(&uca1_tx_ring);

    UCA1CTLW0 &= ~UCSWRST;
    UCA1IE |= UCRXIE;
}

//------------------------------------------------------------------------------
// Function: Serial_Putc
// Description: Enqueues a single byte into the target port's transmit ring.
//              Enforces the Project 9 Step 13 PC transmit gate on UCA1.
// Inputs: port - SERIAL_PORT_UCA0 or SERIAL_PORT_UCA1
//         c    - Byte to transmit
// Outputs: TRUE if queued/sent, FALSE if blocked or ring full
// Globals: uca0_tx_ring, uca1_tx_ring, pc_tx_enabled
//------------------------------------------------------------------------------
unsigned char Serial_Putc(unsigned char port, unsigned char c)
{
    Serial_Ring_t *ring;
    unsigned short sr;
    unsigned int next_head;

    if (port == SERIAL_PORT_UCA1 && !pc_tx_enabled)
    {
        return FALSE;
    }

    ring = (port == SERIAL_PORT_UCA0) ? &uca0_tx_ring : &uca1_tx_ring;
    sr = __get_SR_register();

    __bic_SR_register(GIE);

    next_head = (ring->head + 1) & SERIAL_RING_MASK;
    if (next_head == ring->tail)
    {
        __bis_SR_register(sr & GIE);
        return FALSE;
    }

    if (port == SERIAL_PORT_UCA0)
    {
        if (!(UCA0IE & UCTXIE) && (UCA0IFG & UCTXIFG))
        {
            UCA0TXBUF = c;
            UCA0IE |= UCTXIE;
        }
        else
        {
            ring->buffer[ring->head] = c;
            ring->head = next_head;
            UCA0IE |= UCTXIE;
        }
    }
    else
    {
        if (!(UCA1IE & UCTXIE) && (UCA1IFG & UCTXIFG))
        {
            UCA1TXBUF = c;
            UCA1IE |= UCTXIE;
        }
        else
        {
            ring->buffer[ring->head] = c;
            ring->head = next_head;
            UCA1IE |= UCTXIE;
        }
    }

    __bis_SR_register(sr & GIE);
    return TRUE;
}

//------------------------------------------------------------------------------
// Function: Serial_Puts
// Description: Queues a null-terminated string for asynchronous transmission.
// Inputs: port - SERIAL_PORT_UCA0 or SERIAL_PORT_UCA1
//         str  - Null-terminated string
// Outputs: None
// Globals: None
//------------------------------------------------------------------------------
void Serial_Puts(unsigned char port, const char *str)
{
    if (port == SERIAL_PORT_UCA1 && !pc_tx_enabled)
    {
        return;
    }

    while (*str)
    {
        if (!Serial_Putc(port, (unsigned char)(*str)))
        {
            break;
        }
        str++;
    }
}

//------------------------------------------------------------------------------
// Function: Serial_Getc
// Description: Dequeues a single character from the receive ring if available.
// Inputs: port - SERIAL_PORT_UCA0 or SERIAL_PORT_UCA1
//         c    - Pointer to destination byte
// Outputs: TRUE if a byte was dequeued, FALSE if ring was empty
// Globals: uca0_rx_ring, uca1_rx_ring
//------------------------------------------------------------------------------
unsigned char Serial_Getc(unsigned char port, unsigned char *c)
{
    Serial_Ring_t *ring = (port == SERIAL_PORT_UCA0) ? &uca0_rx_ring : &uca1_rx_ring;

    if (ring->head != ring->tail)
    {
        if (c)
        {
            *c = ring->buffer[ring->tail];
        }
        ring->tail = (ring->tail + 1) & SERIAL_RING_MASK;
        return TRUE;
    }

    return FALSE;
}

//------------------------------------------------------------------------------
// Function: Serial_Broadcast
// Description: Transmits a null-terminated string out BOTH eUSCI_A0 and eUSCI_A1.
// Inputs: str - Null-terminated string
// Outputs: None
// Globals: None
//------------------------------------------------------------------------------
void Serial_Broadcast(const char *str)
{
    Serial_Puts(SERIAL_PORT_UCA0, str);
    Serial_Puts(SERIAL_PORT_UCA1, str);
}

//------------------------------------------------------------------------------
// Function: eUSCI_A0_ISR
// Description: Hardware ISR for eUSCI_A0 (J9 ESP32-WROOM IoT port).
//              - UCRXIFG: Enqueues incoming IoT byte into uca0_rx_ring for AT /
//                +IPD parsing, and forwards to UCA1 (PC) if pc_tx_enabled is TRUE.
//              - UCTXIFG: Streams queued bytes from uca0_tx_ring to UCA0TXBUF.
// Inputs: None
// Outputs: None
// Globals: uca0_rx_ring, uca0_tx_ring, uca1_tx_ring, pc_tx_enabled
//------------------------------------------------------------------------------
#pragma vector = EUSCI_A0_VECTOR
__interrupt void eUSCI_A0_ISR(void)
{
    unsigned char rx_byte;
    switch (__even_in_range(UCA0IV, 0x08))
    {
        case 0x00:
            break;

        case 0x02: // Vector 2: UCRXIFG (Byte received from ESP32 IoT)
            rx_byte = (unsigned char)UCA0RXBUF;

            // 1. Enqueue into UCA0 receive ring for foreground parser
            {
                unsigned int next_head = (uca0_rx_ring.head + 1) & SERIAL_RING_MASK;
                if (next_head != uca0_rx_ring.tail)
                {
                    uca0_rx_ring.buffer[uca0_rx_ring.head] = rx_byte;
                    uca0_rx_ring.head = next_head;
                }
            }

            // 2. Forward to PC (UCA1) only if PC has sent at least 1 byte (Step 13/19)
            if (pc_tx_enabled)
            {
                if (!(UCA1IE & UCTXIE) && (UCA1IFG & UCTXIFG))
                {
                    UCA1TXBUF = rx_byte;
                    UCA1IE |= UCTXIE;
                }
                else
                {
                    unsigned int next_tx = (uca1_tx_ring.head + 1) & SERIAL_RING_MASK;
                    if (next_tx != uca1_tx_ring.tail)
                    {
                        uca1_tx_ring.buffer[uca1_tx_ring.head] = rx_byte;
                        uca1_tx_ring.head = next_tx;
                        UCA1IE |= UCTXIE;
                    }
                }
            }
            break;

        case 0x04: // Vector 4: UCTXIFG (Transmit buffer empty)
            if (uca0_tx_ring.head != uca0_tx_ring.tail)
            {
                UCA0TXBUF = uca0_tx_ring.buffer[uca0_tx_ring.tail];
                uca0_tx_ring.tail = (uca0_tx_ring.tail + 1) & SERIAL_RING_MASK;
            }
            else
            {
                UCA0IE &= ~UCTXIE;
                UCA0IFG |= UCTXIFG;
            }
            break;

        default:
            break;
    }
}

//------------------------------------------------------------------------------
// Function: eUSCI_A1_ISR
// Description: Hardware ISR for eUSCI_A1 (J14 USB Backchannel to PC).
//              - UCRXIFG: Unlocks pc_tx_enabled on first PC character (Step 13).
//                Intercepts '^' FRAM commands (^^, ^F, ^S) so they are handled
//                locally by the MSP430, while transparently forwarding all other
//                PC characters (e.g. AT commands) directly to UCA0 (IoT TX).
//              - UCTXIFG: Streams queued bytes from uca1_tx_ring to UCA1TXBUF.
// Inputs: None
// Outputs: None
// Globals: pc_tx_enabled, uca1_rx_ring, uca1_tx_ring, uca0_tx_ring, uca1_caret_mode
//------------------------------------------------------------------------------
#pragma vector = EUSCI_A1_VECTOR
__interrupt void eUSCI_A1_ISR(void)
{
    unsigned char rx_byte;
    switch (__even_in_range(UCA1IV, 0x08))
    {
        case 0x00:
            break;

        case 0x02: // Vector 2: UCRXIFG (Byte received from PC USB)
            rx_byte = (unsigned char)UCA1RXBUF;

            // Step 13-14: Enable FRAM -> PC transmission once PC sends a byte
            pc_tx_enabled = TRUE;

            // Enqueue into UCA1 RX ring for foreground command inspection
            {
                unsigned int next_head = (uca1_rx_ring.head + 1) & SERIAL_RING_MASK;
                if (next_head != uca1_rx_ring.tail)
                {
                    uca1_rx_ring.buffer[uca1_rx_ring.head] = rx_byte;
                    uca1_rx_ring.head = next_head;
                }
            }

            // Check if this byte begins or continues a '^' FRAM command
            // uca1_caret_mode: 0 = AT passthrough, 1 = inside '^' command,
            //                  2 = consuming trailing CR/LF of '^' command
            if (rx_byte == IOT_CMD_PREFIX)
            {
                uca1_caret_mode = 1;
            }
            else if (uca1_caret_mode == 1)
            {
                if (rx_byte == '\r' || rx_byte == '\n')
                {
                    uca1_caret_mode = 2;
                }
            }
            else if (uca1_caret_mode == 2)
            {
                if (rx_byte != '\r' && rx_byte != '\n')
                {
                    uca1_caret_mode = 0;
                }
            }

            if (uca1_caret_mode == 0)
            {
                // Transparent passthrough of PC AT commands to IoT (UCA0 TX)
                if (!(UCA0IE & UCTXIE) && (UCA0IFG & UCTXIFG))
                {
                    UCA0TXBUF = rx_byte;
                    UCA0IE |= UCTXIE;
                }
                else
                {
                    unsigned int next_tx = (uca0_tx_ring.head + 1) & SERIAL_RING_MASK;
                    if (next_tx != uca0_tx_ring.tail)
                    {
                        uca0_tx_ring.buffer[uca0_tx_ring.head] = rx_byte;
                        uca0_tx_ring.head = next_tx;
                        UCA0IE |= UCTXIE;
                    }
                }
            }
            break;

        case 0x04: // Vector 4: UCTXIFG (Transmit buffer empty)
            if (uca1_tx_ring.head != uca1_tx_ring.tail)
            {
                UCA1TXBUF = uca1_tx_ring.buffer[uca1_tx_ring.tail];
                uca1_tx_ring.tail = (uca1_tx_ring.tail + 1) & SERIAL_RING_MASK;
            }
            else
            {
                UCA1IE &= ~UCTXIE;
                UCA1IFG |= UCTXIFG;
            }
            break;

        default:
            break;
    }
}

//------------------------------------------------------------------------------
// Function: Parse_IPv4_Two_Lines
// Description: Splits an IPv4 string (e.g. "10.154.45.88" or "192.168.1.102")
//              at the second dot ('.') into two centered 10-character LCD lines
//              per Project 9 Step 55.
// Inputs: ip_str - Pointer to start of IPv4 digits after opening quote
// Outputs: None
// Globals: iot_ip_line1, iot_ip_line2, display_changed
//------------------------------------------------------------------------------
static void Parse_IPv4_Two_Lines(const char *ip_str)
{
    char group1[11];
    char group2[11];
    unsigned char dot_count = 0;
    unsigned char g1_len = 0;
    unsigned char g2_len = 0;
    unsigned char i = 0;

    while (ip_str[i] != '\0' && ip_str[i] != '"' && ip_str[i] != '\r' &&
           ip_str[i] != '\n' && i < IOT_IP_MAX_LEN)
    {
        if (ip_str[i] == '.')
        {
            dot_count++;
            if (dot_count == 2)
            {
                i++;
                break;
            }
        }
        if (g1_len < LAST_CHAR_INDEX)
        {
            group1[g1_len++] = ip_str[i];
        }
        i++;
    }
    group1[g1_len] = '\0';

    while (ip_str[i] != '\0' && ip_str[i] != '"' && ip_str[i] != '\r' &&
           ip_str[i] != '\n' && i < IOT_IP_MAX_LEN)
    {
        if (g2_len < LAST_CHAR_INDEX)
        {
            group2[g2_len++] = ip_str[i];
        }
        i++;
    }
    group2[g2_len] = '\0';

    if (g1_len > 0)
    {
        Center_String_10(iot_ip_line1, group1, LAST_CHAR_INDEX);
        Center_String_10(iot_ip_line2, group2, LAST_CHAR_INDEX);
        display_changed = TRUE;
    }
}

//------------------------------------------------------------------------------
// Function: IoT_Parse_And_Enqueue_Commands
// Description: Scans a payload string for one or more PIN-authenticated motion
//              commands of the form ^1234<Dir><4digits> (e.g., ^1234F0002 or
//              concatenated ^1234F0002^1234R0090 per Step 65e) and enqueues
//              each valid command into iot_cmd_queue.
// Inputs: payload - Null-terminated string from +IPD or UART command line
// Outputs: None
// Globals: iot_cmd_queue, iot_cmd_head, iot_cmd_tail, iot_cmd_queue_count
//------------------------------------------------------------------------------
void IoT_Parse_And_Enqueue_Commands(const char *payload)
{
    const char *p = payload;

    if (p == NULL)
    {
        return;
    }

    while (*p != '\0')
    {
        if (*p == IOT_CMD_PREFIX)
        {
            // Check 4-digit PIN ("1234")
            if (strncmp(p + 1, IOT_CMD_PIN, IOT_CMD_PIN_LEN) == 0)
            {
                char dir = p[1 + IOT_CMD_PIN_LEN];
                const char *digits = &p[2 + IOT_CMD_PIN_LEN];

                if (dir == 'S' || dir == 's')
                {
                    // Immediate emergency stop command
                    iot_active_dir = 'S';
                    All_Motors_Off();
                    iot_cmd_head = 0;
                    iot_cmd_tail = 0;
                    iot_cmd_queue_count = 0;
                    iot_cmd_ticks_left = 0;
                    strcpy(iot_active_cmd_str, "   STOP   ");
                    display_changed = TRUE;
                    p += (2 + IOT_CMD_PIN_LEN);
                    continue;
                }

                if ((dir == 'F' || dir == 'B' || dir == 'R' || dir == 'L') &&
                    digits[0] >= '0' && digits[0] <= '9' &&
                    digits[1] >= '0' && digits[1] <= '9' &&
                    digits[2] >= '0' && digits[2] <= '9' &&
                    digits[3] >= '0' && digits[3] <= '9')
                {
                    unsigned int val =
                        (unsigned int)(digits[0] - '0') * 1000U +
                        (unsigned int)(digits[1] - '0') * 100U +
                        (unsigned int)(digits[2] - '0') * 10U +
                        (unsigned int)(digits[3] - '0');
                    unsigned int ticks;

                    if (val == 0)
                    {
                        ticks = 1;
                    }
                    else if ((dir == 'R' || dir == 'L') && val == IOT_TURN_90_DEG_VAL)
                    {
                        ticks = IOT_TURN_90_TICKS;
                    }
                    else if ((dir == 'R' || dir == 'L') && val == IOT_TURN_45_DEG_VAL)
                    {
                        ticks = IOT_TURN_45_TICKS;
                    }
                    else if (val <= IOT_SECONDS_MAX_THRESHOLD)
                    {
                        // Values 1..20 represent whole seconds (e.g. 0002 = 2.0s)
                        ticks = val * IOT_TICKS_PER_SEC;
                    }
                    else
                    {
                        // Values > 20 represent 10ms hundredths (e.g. 0200 = 2.0s)
                        ticks = val << 1;
                    }

                    if (iot_cmd_queue_count < IOT_CMD_QUEUE_SIZE)
                    {
                        IoT_Motion_Cmd_t *slot = &iot_cmd_queue[iot_cmd_head];
                        slot->direction = dir;
                        slot->raw_value = val;
                        slot->duration_ticks = ticks;

                        // Format 10-char big-middle display string: "  F 0002  "
                        slot->display_text[0] = ' ';
                        slot->display_text[1] = ' ';
                        slot->display_text[2] = dir;
                        slot->display_text[3] = ' ';
                        slot->display_text[4] = digits[0];
                        slot->display_text[5] = digits[1];
                        slot->display_text[6] = digits[2];
                        slot->display_text[7] = digits[3];
                        slot->display_text[8] = ' ';
                        slot->display_text[9] = ' ';
                        slot->display_text[10] = '\0';

                        iot_cmd_head = (unsigned char)((iot_cmd_head + 1U) & (IOT_CMD_QUEUE_SIZE - 1U));
                        iot_cmd_queue_count++;
                    }

                    p += (6 + IOT_CMD_PIN_LEN);
                    continue;
                }
            }
        }
        p++;
    }
}

//------------------------------------------------------------------------------
// Function: Process_UCA0_Line
// Description: Parses a complete or partial line received from the ESP32-WROOM
//              on eUSCI_A0 for Wi-Fi status, SSID (+CWJAP), IP (+CIFSR), and
//              incoming TCP client commands (+IPD / ^1234...).
// Inputs: line - Null-terminated string from uca0_line_buf
// Outputs: None
// Globals: iot_ssid, iot_ip_line1, iot_ip_line2, display_changed
//------------------------------------------------------------------------------
static void Process_UCA0_Line(const char *line)
{
    const char *match;

    if (strstr(line, "WIFI GOT IP") != NULL)
    {
        P3OUT |= IOT_LINK_CPU;
    }

    // Parse SSID from +CWJAP:"<ssid>"
    match = strstr(line, "+CWJAP:\"");
    if (match != NULL)
    {
        Center_String_10(iot_ssid, match + 8, IOT_SSID_MAX_LEN);
        P3OUT |= IOT_LINK_CPU;
        display_changed = TRUE;
    }

    // Parse IPv4 address from +CIFSR:STAIP,"<ip>" or +CIFSR:APIP,"<ip>"
    match = strstr(line, "STAIP,\"");
    if (match != NULL)
    {
        Parse_IPv4_Two_Lines(match + 7);
        P3OUT |= IOT_LINK_CPU;
    }
    else
    {
        match = strstr(line, "APIP,\"");
        if (match != NULL)
        {
            Parse_IPv4_Two_Lines(match + 6);
        }
    }

    // Parse any ^1234<Dir><4digits> commands in the line (from +IPD or direct)
    if (strchr(line, IOT_CMD_PREFIX) != NULL)
    {
        IoT_Parse_And_Enqueue_Commands(line);
    }
}

//------------------------------------------------------------------------------
// Function: Process_UCA1_Command
// Description: Executes FRAM-specific '^' commands sent from the PC over UCA1
//              (Steps 31-42):
//              - ^^ -> Responds "I'm here\r\n"
//              - ^F -> Sets UCA0 to 115,200 baud and responds "115,200\r\n"
//              - ^S -> Sets UCA0 to 9,600 baud and responds "9,600\r\n"
//              - ^1234<Dir><4digits> -> Enqueues motion command for local test
// Inputs: cmd - Null-terminated command string starting with '^'
// Outputs: None
// Globals: display_changed
//------------------------------------------------------------------------------
static void Process_UCA1_Command(const char *cmd)
{
    if (cmd[0] != IOT_CMD_PREFIX)
    {
        return;
    }

    if (cmd[1] == IOT_CMD_PREFIX)
    {
        Serial_Puts(SERIAL_PORT_UCA1, "I'm here\r\n");
    }
    else if (cmd[1] == 'F' || cmd[1] == 'f')
    {
        Set_UCA0_Baud(BAUD_INDEX_115200);
        Serial_Puts(SERIAL_PORT_UCA1, "115,200\r\n");
        display_changed = TRUE;
    }
    else if (cmd[1] == 'S' || cmd[1] == 's')
    {
        Set_UCA0_Baud(BAUD_INDEX_9600);
        Serial_Puts(SERIAL_PORT_UCA1, "9,600\r\n");
        display_changed = TRUE;
    }
    else if (strncmp(cmd + 1, IOT_CMD_PIN, IOT_CMD_PIN_LEN) == 0)
    {
        IoT_Parse_And_Enqueue_Commands(cmd);
    }
}

//------------------------------------------------------------------------------
// Function: Process_Serial_IO
// Description: Foreground serial dispatcher called every main loop iteration.
//              Drains UCA0 and UCA1 receive rings, assembles lines, and invokes
//              the Project 09 AT/+IPD and '^' FRAM command parsers.
// Inputs: None
// Outputs: None
// Globals: uca0_line_buf, uca0_line_len, uca1_cmd_buf, uca1_cmd_len
//------------------------------------------------------------------------------
void Process_Serial_IO(void)
{
    unsigned char byte;

    // 1. Drain UCA0 (ESP32 IoT) RX ring
    while (Serial_Getc(SERIAL_PORT_UCA0, &byte))
    {
        if (byte == '\r' || byte == '\n')
        {
            if (uca0_line_len > 0)
            {
                uca0_line_buf[uca0_line_len] = '\0';
                Process_UCA0_Line(uca0_line_buf);
                uca0_line_len = 0;
            }
        }
        else if (byte >= ' ' && byte <= '~')
        {
            if (uca0_line_len < (IOT_LINE_BUF_SIZE - 1))
            {
                uca0_line_buf[uca0_line_len++] = (char)byte;
                uca0_line_buf[uca0_line_len] = '\0';

                // Also check immediately if a full 10-char ^1234Xdddd command
                // or 6-char ^1234S emergency stop arrived without a trailing newline
                if (uca0_line_len >= 6 && strchr(uca0_line_buf, IOT_CMD_PREFIX) != NULL)
                {
                    const char *caret = strchr(uca0_line_buf, IOT_CMD_PREFIX);
                    unsigned int c_len = (unsigned int)strlen(caret);
                    if ((c_len >= 10 || (c_len >= 6 && (caret[5] == 'S' || caret[5] == 's'))) &&
                        strncmp(caret + 1, IOT_CMD_PIN, IOT_CMD_PIN_LEN) == 0)
                    {
                        IoT_Parse_And_Enqueue_Commands(caret);
                        uca0_line_len = 0;
                    }
                }
            }
            else
            {
                // Buffer full: process and reset
                uca0_line_buf[uca0_line_len] = '\0';
                Process_UCA0_Line(uca0_line_buf);
                uca0_line_len = 0;
            }
        }
    }

    // 2. Drain UCA1 (PC USB Backchannel) RX ring for '^' FRAM commands
    while (Serial_Getc(SERIAL_PORT_UCA1, &byte))
    {
        if (byte == IOT_CMD_PREFIX)
        {
            if (uca1_cmd_len == 1 && uca1_cmd_buf[0] == IOT_CMD_PREFIX)
            {
                // Second '^' of "^^" FRAM ping command
                uca1_cmd_buf[uca1_cmd_len++] = (char)byte;
                uca1_cmd_buf[uca1_cmd_len] = '\0';
            }
            else
            {
                uca1_cmd_len = 0;
                uca1_cmd_buf[uca1_cmd_len++] = (char)byte;
                uca1_cmd_buf[uca1_cmd_len] = '\0';
            }
        }
        else if (uca1_cmd_len > 0)
        {
            if (byte == '\r' || byte == '\n')
            {
                uca1_cmd_buf[uca1_cmd_len] = '\0';
                Process_UCA1_Command(uca1_cmd_buf);
                uca1_cmd_len = 0;
            }
            else if (byte >= ' ' && byte <= '~' && uca1_cmd_len < (IOT_LINE_BUF_SIZE - 1))
            {
                uca1_cmd_buf[uca1_cmd_len++] = (char)byte;
                uca1_cmd_buf[uca1_cmd_len] = '\0';
            }
        }
    }
}

//------------------------------------------------------------------------------
// Function: Init_Project_9_State
// Description: Initializes the Project 09 ESP32-WROOM hardware reset sequence
//              (pulling P3.7 IOT_EN low for >= 100ms while keeping P5.4 IOT_BOOT
//              high) and clears the motion command queue.
// Inputs: None
// Outputs: None
// Globals: iot_fsm_state, iot_state_ticks, iot_last_ticks, iot_cmd_head,
//          iot_cmd_tail, iot_cmd_queue_count, P3OUT, P5OUT, P2OUT
//------------------------------------------------------------------------------
void Init_Project_9_State(void)
{
    // Ensure P5.4 (IOT_BOOT_CPU) stays HIGH and pull P3.7 (IOT_EN_CPU) LOW
    P5OUT |= IOT_BOOT_CPU;
    P3OUT &= ~IOT_EN_CPU;
    P2OUT &= ~IOT_RUN_CPU;
    P3OUT &= ~IOT_LINK_CPU;

    iot_fsm_state       = IOT_STATE_RESET_LOW;
    iot_state_ticks     = 0;
    iot_last_ticks      = time_ticks_5ms;
    iot_cmd_head        = 0;
    iot_cmd_tail        = 0;
    iot_cmd_queue_count = 0;
    iot_cmd_ticks_left  = 0;
    iot_hold_ticks_left = 0;
    uca0_line_len       = 0;
    uca1_cmd_len        = 0;
    uca1_caret_mode     = FALSE;
    iot_active_dir      = 'S';

    strcpy(iot_active_cmd_str, "  READY   ");
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Apply_IoT_Motion
// Description: Applies the active Project 09 wheel motion command on each tick
//              so the motors.c 25ms H-bridge reversal dead-time state machine
//              automatically transitions from dead-time to active drive.
// Inputs: dir - 'F', 'B', 'R', 'L', or 'S'
// Outputs: None
// Globals: None
//------------------------------------------------------------------------------
static void Apply_IoT_Motion(char dir)
{
    switch (dir)
    {
        case 'F':
            Move_Forward(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
            break;
        case 'B':
            Move_Reverse(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
            break;
        case 'R':
            Spin_Clockwise(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
            break;
        case 'L':
            Spin_Counterclockwise(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
            break;
        default:
            All_Motors_Off();
            break;
    }
}

//------------------------------------------------------------------------------
// Function: Start_Next_Queued_Command
// Description: Dequeues the next motion command from iot_cmd_queue, configures
//              DAC cruise voltage and wheel H-bridges, and switches the LCD to
//              lcd_BIG_mid() per Project 9 Step 63.
// Inputs: None
// Outputs: None
// Globals: iot_cmd_queue, iot_cmd_tail, iot_cmd_queue_count, iot_cmd_ticks_left,
//          iot_active_cmd_str, iot_active_dir, iot_fsm_state, display_changed
//------------------------------------------------------------------------------
static void Start_Next_Queued_Command(void)
{
    IoT_Motion_Cmd_t *cmd = &iot_cmd_queue[iot_cmd_tail];
    iot_cmd_tail = (unsigned char)((iot_cmd_tail + 1U) & (IOT_CMD_QUEUE_SIZE - 1U));
    iot_cmd_queue_count--;

    iot_active_dir     = cmd->direction;
    iot_cmd_ticks_left = cmd->duration_ticks;
    strcpy(iot_active_cmd_str, cmd->display_text);

    Set_DAC_Target(DAC_CRUISE_VALUE);
    Apply_IoT_Motion(iot_active_dir);

    Ensure_LCD_Big_Mid();
    iot_fsm_state = IOT_STATE_EXECUTING_CMD;
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Run_Project_9
// Description: Non-blocking executive for Project 09 ESP32-WROOM initialization,
//              AT server setup, and queued Wi-Fi motion command execution.
// Inputs: None
// Outputs: None
// Globals: iot_fsm_state, iot_state_ticks, iot_last_ticks, iot_cmd_ticks_left,
//          iot_hold_ticks_left, iot_cmd_queue_count
//------------------------------------------------------------------------------
void Run_Project_9(void)
{
    unsigned int cur_ticks = time_ticks_5ms;
    unsigned int elapsed = cur_ticks - iot_last_ticks;

    if (elapsed == 0)
    {
        return;
    }
    iot_last_ticks = cur_ticks;
    iot_state_ticks += elapsed;

    // 1. Check if we are currently executing a queued motion command
    if (iot_fsm_state == IOT_STATE_EXECUTING_CMD)
    {
        if (iot_cmd_ticks_left > elapsed)
        {
            iot_cmd_ticks_left -= elapsed;
            Apply_IoT_Motion(iot_active_dir);
        }
        else
        {
            iot_cmd_ticks_left = 0;

            if (iot_cmd_queue_count > 0)
            {
                // Chain directly into next command so motors.c enforces 25ms
                // dead-time if wheel polarity reverses between commands
                Start_Next_Queued_Command();
            }
            else
            {
                iot_active_dir = 'S';
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                iot_hold_ticks_left = IOT_CMD_DISPLAY_HOLD_TICKS;
                iot_fsm_state = IOT_STATE_READY;
                display_changed = TRUE;
            }
        }
        return;
    }

    // 2. If a new motion command was queued, start it immediately
    if (iot_cmd_queue_count > 0)
    {
        Start_Next_Queued_Command();
        return;
    }

    // 3. Post-command big-middle display hold timer before restoring 4-line IP view
    if (iot_hold_ticks_left > 0)
    {
        if (iot_hold_ticks_left > elapsed)
        {
            iot_hold_ticks_left -= elapsed;
        }
        else
        {
            iot_hold_ticks_left = 0;
            Ensure_LCD_4Line();
            display_changed = TRUE;
        }
    }

    // 4. Non-blocking ESP32 reset and AT command initialization state machine
    switch (iot_fsm_state)
    {
        case IOT_STATE_RESET_LOW:
            if (iot_state_ticks >= IOT_RESET_LOW_TICKS)
            {
                // Release P3.7 IOT_EN high after >= 125ms low pulse
                P3OUT |= IOT_EN_CPU;
                P2OUT |= IOT_RUN_CPU;
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_BOOT_WAIT;
                display_changed = TRUE;
            }
            break;

        case IOT_STATE_BOOT_WAIT:
            if (iot_state_ticks >= IOT_BOOT_WAIT_TICKS)
            {
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_SEND_SYSSTORE;
            }
            break;

        case IOT_STATE_SEND_SYSSTORE:
            Serial_Puts(SERIAL_PORT_UCA0, "AT+SYSSTORE=0\r\n");
            iot_state_ticks = 0;
            iot_fsm_state = IOT_STATE_SEND_CIPMUX;
            break;

        case IOT_STATE_SEND_CIPMUX:
            if (iot_state_ticks >= IOT_AT_STEP_TICKS)
            {
                Serial_Puts(SERIAL_PORT_UCA0, "AT+CIPMUX=1\r\n");
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_SEND_CIPSERVER;
            }
            break;

        case IOT_STATE_SEND_CIPSERVER:
            if (iot_state_ticks >= IOT_AT_STEP_TICKS)
            {
                Serial_Puts(SERIAL_PORT_UCA0, "AT+CIPSERVER=1," IOT_SERVER_PORT "\r\n");
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_QUERY_SSID;
            }
            break;

        case IOT_STATE_QUERY_SSID:
            if (iot_state_ticks >= IOT_AT_STEP_TICKS)
            {
                Serial_Puts(SERIAL_PORT_UCA0, "AT+CWJAP?\r\n");
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_QUERY_IP;
            }
            break;

        case IOT_STATE_QUERY_IP:
            if (iot_state_ticks >= IOT_AT_STEP_TICKS)
            {
                Serial_Puts(SERIAL_PORT_UCA0, "AT+CIFSR\r\n");
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_READY;
                display_changed = TRUE;
            }
            break;

        case IOT_STATE_READY:
        default:
            break;
    }
}

//------------------------------------------------------------------------------
// Function: Project_9_Handle_SW1
// Description: Pressing SW1 in Project 09 mode triggers an on-demand AT query
//              of the ESP32 TCP server, SSID (AT+CWJAP?), and IP (AT+CIFSR) per
//              Project 9 Step 53, and restores the 4-line SSID/IP display.
// Inputs: None
// Outputs: None
// Globals: iot_fsm_state, iot_state_ticks, iot_hold_ticks_left, display_changed
//------------------------------------------------------------------------------
void Project_9_Handle_SW1(void)
{
    Ensure_LCD_4Line();
    iot_hold_ticks_left = 0;
    iot_state_ticks = 0;
    iot_fsm_state = IOT_STATE_SEND_CIPMUX;
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Project_9_Handle_SW2
// Description: Pressing SW2 in Project 09 mode immediately stops all motors,
//              clears queued commands, and performs a fresh hardware reset of
//              the ESP32-WROOM module via P3.7 IOT_EN.
// Inputs: None
// Outputs: None
// Globals: None
//------------------------------------------------------------------------------
void Project_9_Handle_SW2(void)
{
    All_Motors_Off();
    Ensure_LCD_4Line();
    Init_Project_9_State();
}

//------------------------------------------------------------------------------
// Function: Project9_Process_Display
// Description: Formats the 4x10 DOGS104 LCD for Project 09:
//              - While executing a motion command (or during post-command hold):
//                Displays the command (direction + duration) on Line 2 in
//                lcd_BIG_mid() mode per Project 9 Step 63.
//              - In normal 4-line status mode (Step 55):
//                Line 1: Centered Wi-Fi SSID (e.g. "   ncsu   ")
//                Line 2: "IP Address"
//                Line 3: Centered first two octets of IPv4 address
//                Line 4: Centered last two octets of IPv4 address
// Inputs: None
// Outputs: None
// Globals: display_line, iot_fsm_state, iot_hold_ticks_left, iot_ssid,
//          iot_ip_line1, iot_ip_line2, iot_active_cmd_str
//------------------------------------------------------------------------------
void Project9_Process_Display(void)
{
    if (iot_fsm_state == IOT_STATE_EXECUTING_CMD || iot_hold_ticks_left > 0)
    {
        Ensure_LCD_Big_Mid();
        strcpy(display_line[LINE_1], " IOT CMD  ");
        strcpy(display_line[LINE_2], iot_active_cmd_str);
        strcpy(display_line[LINE_3], "  PORT8181");
        strcpy(display_line[LINE_4], "          ");
    }
    else
    {
        Ensure_LCD_4Line();
        strcpy(display_line[LINE_1], iot_ssid);
        strcpy(display_line[LINE_2], "IP Address");
        strcpy(display_line[LINE_3], iot_ip_line1);
        strcpy(display_line[LINE_4], iot_ip_line2);
    }
}
