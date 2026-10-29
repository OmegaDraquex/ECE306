//==============================================================================
// File Name: serial.c
// Description: Dual-UART communication subsystem implementation for MSP430FR2355:
//              - eUSCI_A0: J9 header interface (External IoT / Digilent AD2)
//              - eUSCI_A1: J14 header interface (eZ-FET USB Backchannel to PC)
//              - Circular FIFO ring buffers with single-cycle power-of-two masking
//              - Non-blocking character transmission and command string assembly
//              - Dynamic runtime baud rate reconfiguration (115,200 & 460,800 Baud)
//              - Cross-forwarding relay mode for PC Termite and J9 loopback testing
//              - Full state machines for ECE 306 Homework 8 & Project 8
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+ / TI CGT MSP430 v21.6+
//==============================================================================

#include "msp430.h"
#include <string.h>
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/serial.h"

//------------------------------------------------------------------------------
// Standard HW8 Required Constant Character Arrays (HW8 Specification Section 5.1)
// Note: test_string MUST contain exactly two space characters between 'U' and '#'
//------------------------------------------------------------------------------
const char test_string[] = "NCSU  #1";
const char baud_115k[]   = "115,200";
const char baud_460k[]   = "460,800";

// Centered 10-character display strings for DOGS104 LCD
const char baud_disp_115k[] = " 115,200  ";
const char baud_disp_460k[] = " 460,800  ";
const char baud_disp_9600[] = "  9,600   ";

//------------------------------------------------------------------------------
// Circular Ring Buffers for eUSCI_A0 (J9) and eUSCI_A1 (J14)
//------------------------------------------------------------------------------
static Serial_Ring_t uca0_rx_ring;
static Serial_Ring_t uca0_tx_ring;
static Serial_Ring_t uca1_rx_ring;
static Serial_Ring_t uca1_tx_ring;

// Global Serial Subsystem States
volatile unsigned char current_baud_idx  = BAUD_INDEX_115200;
volatile unsigned char serial_relay_mode = FALSE;

// Project 8 State Machine Variables
volatile unsigned char p8_fsm_state      = P8_STATE_WAITING;
char p8_received_cmd[P8_BUF_SIZE]        = {0};
char p8_transmit_cmd[P8_BUF_SIZE]        = {0};
static char p8_rx_accumulator[P8_BUF_SIZE] = {0};
static unsigned char p8_rx_count         = 0;

// Homework 8 State Machine Variables
volatile unsigned char hw8_fsm_state     = HW8_STATE_SPLASH;
char hw8_received_str[P8_BUF_SIZE]       = {0};
static unsigned int hw8_timer_ticks      = 0;
static unsigned int hw8_countdown_ticks  = 0;
static unsigned int hw8_last_ticks       = 0;
static char hw8_rx_accumulator[P8_BUF_SIZE] = {0};
static unsigned char hw8_rx_count        = 0;

// External display variables
extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;
extern volatile unsigned int time_ticks_5ms;

// Compile-time checks for buffer sizing and power-of-two alignment
STATIC_ASSERT((SERIAL_RING_SIZE & (SERIAL_RING_SIZE - 1)) == 0, ring_size_must_be_power_of_two);
STATIC_ASSERT(sizeof(test_string) == 9, ncsu_string_must_be_8_chars_plus_null);

//------------------------------------------------------------------------------
// Function: Init_Serial_Ring
// Description: Clears indices and flushes buffer contents for a ring buffer.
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
// Function: Init_Serial_UCA0
// Description: Configures eUSCI_A0 (P1.6/P1.7, J9 header) in 8-N-1 UART mode
//              clocked from SMCLK (8.0 MHz) at the specified baud rate index.
//------------------------------------------------------------------------------
void Init_Serial_UCA0(unsigned char baud_idx)
{
    // Place eUSCI_A0 into software reset
    UCA0CTLW0 = UCSWRST;

    // Select SMCLK as peripheral clock source; 8-bit data, 1 stop bit, no parity
    UCA0CTLW0 |= UCSSEL__SMCLK;

    // Set prescalers and oversampling modulation based on baud index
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

    // Release software reset to begin normal operation
    UCA0CTLW0 &= ~UCSWRST;

    // Enable receive interrupt
    UCA0IE |= UCRXIE;
}

//------------------------------------------------------------------------------
// Function: Init_Serial_UCA1
// Description: Configures eUSCI_A1 (P4.2/P4.3, J14 header) in 8-N-1 UART mode
//              clocked from SMCLK (8.0 MHz) at the specified baud rate index.
//------------------------------------------------------------------------------
void Init_Serial_UCA1(unsigned char baud_idx)
{
    // Place eUSCI_A1 into software reset
    UCA1CTLW0 = UCSWRST;

    // Select SMCLK as peripheral clock source; 8-bit data, 1 stop bit, no parity
    UCA1CTLW0 |= UCSSEL__SMCLK;

    // Set prescalers and oversampling modulation based on baud index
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

    // Release software reset to begin normal operation
    UCA1CTLW0 &= ~UCSWRST;

    // Enable receive interrupt
    UCA1IE |= UCRXIE;
}

//------------------------------------------------------------------------------
// Function: Init_Serial
// Description: Initializes ring buffers and brings up both UART peripherals.
//------------------------------------------------------------------------------
void Init_Serial(void)
{
    Init_Serial_Ring(&uca0_rx_ring);
    Init_Serial_Ring(&uca0_tx_ring);
    Init_Serial_Ring(&uca1_rx_ring);
    Init_Serial_Ring(&uca1_tx_ring);

    current_baud_idx = BAUD_INDEX_115200;
    serial_relay_mode = FALSE;

    Init_Serial_UCA0(current_baud_idx);
    Init_Serial_UCA1(current_baud_idx);

    Init_Project_8_State();
    Init_Homework_8_State();
}

//------------------------------------------------------------------------------
// Function: Set_Serial_Baud
// Description: Dynamically switches the baud rate for both eUSCI_A0 and
//              eUSCI_A1 without resetting the microcontroller.
//------------------------------------------------------------------------------
void Set_Serial_Baud(unsigned char baud_idx)
{
    // Hold both modules in reset during register modification
    UCA0CTLW0 |= UCSWRST;
    UCA1CTLW0 |= UCSWRST;

    if (baud_idx == BAUD_INDEX_115200)
    {
        UCA0BRW   = BAUD_115200_BRW;
        UCA0MCTLW = BAUD_115200_MCTLW;
        UCA1BRW   = BAUD_115200_BRW;
        UCA1MCTLW = BAUD_115200_MCTLW;
    }
    else if (baud_idx == BAUD_INDEX_460800)
    {
        UCA0BRW   = BAUD_460800_BRW;
        UCA0MCTLW = BAUD_460800_MCTLW;
        UCA1BRW   = BAUD_460800_BRW;
        UCA1MCTLW = BAUD_460800_MCTLW;
    }
    else
    {
        UCA0BRW   = BAUD_9600_BRW;
        UCA0MCTLW = BAUD_9600_MCTLW;
        UCA1BRW   = BAUD_9600_BRW;
        UCA1MCTLW = BAUD_9600_MCTLW;
    }

    current_baud_idx = baud_idx;

    // Release reset
    UCA0CTLW0 &= ~UCSWRST;
    UCA1CTLW0 &= ~UCSWRST;

    // Re-enable receive interrupts
    UCA0IE |= UCRXIE;
    UCA1IE |= UCRXIE;
}

//------------------------------------------------------------------------------
// Function: Serial_Putc
// Description: Enqueues a single byte into the target port's transmit ring.
//              Enables the transmit interrupt to begin streaming data out.
//------------------------------------------------------------------------------
unsigned char Serial_Putc(unsigned char port, unsigned char c)
{
    Serial_Ring_t *ring = (port == SERIAL_PORT_UCA0) ? &uca0_tx_ring : &uca1_tx_ring;
    unsigned int next_head = (ring->head + 1) & SERIAL_RING_MASK;

    if (next_head == ring->tail)
    {
        return FALSE; // Ring buffer full
    }

    ring->buffer[ring->head] = c;
    ring->head = next_head;

    // Enable transmit interrupt so ISR pushes byte into TXBUF.
    // Note: Because UCTXIE is disabled when the ring empties, UCTXIFG may
    // already be set (1) while UCTXIE is 0. Explicitly ensure UCTXIFG is set
    // before enabling UCTXIE so the eUSCI_A hardware vector triggers immediately.
    if (port == SERIAL_PORT_UCA0)
    {
        if (!(UCA0IE & UCTXIE))
        {
            UCA0IFG |= UCTXIFG;
        }
        UCA0IE |= UCTXIE;
    }
    else
    {
        if (!(UCA1IE & UCTXIE))
        {
            UCA1IFG |= UCTXIFG;
        }
        UCA1IE |= UCTXIE;
    }

    return TRUE;
}

//------------------------------------------------------------------------------
// Function: Serial_Puts
// Description: Queues a null-terminated string for asynchronous transmission.
//------------------------------------------------------------------------------
void Serial_Puts(unsigned char port, const char *str)
{
    while (*str)
    {
        while (!Serial_Putc(port, (unsigned char)(*str)))
        {
            // Yield if ring is momentarily full
        }
        str++;
    }
}

//------------------------------------------------------------------------------
// Function: Serial_Getc
// Description: Dequeues a single character from the receive ring if available.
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
//------------------------------------------------------------------------------
void Serial_Broadcast(const char *str)
{
    Serial_Puts(SERIAL_PORT_UCA0, str);
    Serial_Puts(SERIAL_PORT_UCA1, str);
}

//------------------------------------------------------------------------------
// Function: Serial_Set_Relay_Mode
// Description: Enables or disables bidirectional forwarding between UCA0 and UCA1.
//------------------------------------------------------------------------------
void Serial_Set_Relay_Mode(unsigned char enable)
{
    serial_relay_mode = enable;
}

//------------------------------------------------------------------------------
// Function: eUSCI_A0_ISR
// Description: Hardware interrupt service routine for eUSCI_A0 (J9 / IoT / AD2).
//------------------------------------------------------------------------------
#pragma vector = EUSCI_A0_VECTOR
__interrupt void eUSCI_A0_ISR(void)
{
    unsigned char rx_byte;
    switch (__even_in_range(UCA0IV, 0x08))
    {
        case 0x00: // Vector 0: No interrupt pending
            break;

        case 0x02: // Vector 2: UCRXIFG (Data received in RXBUF)
            rx_byte = (unsigned char)UCA0RXBUF;

            // Enqueue into UCA0 receive ring
            {
                unsigned int next_head = (uca0_rx_ring.head + 1) & SERIAL_RING_MASK;
                if (next_head != uca0_rx_ring.tail)
                {
                    uca0_rx_ring.buffer[uca0_rx_ring.head] = rx_byte;
                    uca0_rx_ring.head = next_head;
                }
            }

            // In Homework 8 cross-forwarding relay mode: forward to UCA1 TX
            if (serial_relay_mode)
            {
                unsigned int next_tx = (uca1_tx_ring.head + 1) & SERIAL_RING_MASK;
                if (next_tx != uca1_tx_ring.tail)
                {
                    uca1_tx_ring.buffer[uca1_tx_ring.head] = rx_byte;
                    uca1_tx_ring.head = next_tx;
                    UCA1IE |= UCTXIE;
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
                // Ring empty: disable TX interrupt to avoid spinning
                UCA0IE &= ~UCTXIE;
            }
            break;

        default:
            break;
    }
}

//------------------------------------------------------------------------------
// Function: eUSCI_A1_ISR
// Description: Hardware interrupt service routine for eUSCI_A1 (J14 / USB Backchannel).
//------------------------------------------------------------------------------
#pragma vector = EUSCI_A1_VECTOR
__interrupt void eUSCI_A1_ISR(void)
{
    unsigned char rx_byte;
    switch (__even_in_range(UCA1IV, 0x08))
    {
        case 0x00: // Vector 0: No interrupt pending
            break;

        case 0x02: // Vector 2: UCRXIFG (Data received in RXBUF)
            rx_byte = (unsigned char)UCA1RXBUF;

            // Enqueue into UCA1 receive ring
            {
                unsigned int next_head = (uca1_rx_ring.head + 1) & SERIAL_RING_MASK;
                if (next_head != uca1_rx_ring.tail)
                {
                    uca1_rx_ring.buffer[uca1_rx_ring.head] = rx_byte;
                    uca1_rx_ring.head = next_head;
                }
            }

            // In Homework 8 cross-forwarding relay mode: forward to UCA0 TX
            if (serial_relay_mode)
            {
                unsigned int next_tx = (uca0_tx_ring.head + 1) & SERIAL_RING_MASK;
                if (next_tx != uca0_tx_ring.tail)
                {
                    uca0_tx_ring.buffer[uca0_tx_ring.head] = rx_byte;
                    uca0_tx_ring.head = next_tx;
                    UCA0IE |= UCTXIE;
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
                // Ring empty: disable TX interrupt to avoid spinning
                UCA1IE &= ~UCTXIE;
            }
            break;

        default:
            break;
    }
}

//------------------------------------------------------------------------------
// Function: Process_Serial_IO
// Description: Background task polling RX ring buffers to assemble command
//              packets and dispatch state machines. Called in main loop.
//------------------------------------------------------------------------------
void Process_Serial_IO(void)
{
    unsigned char byte;

    // Check UCA0 (J9 / AD2) receive buffer
    while (Serial_Getc(SERIAL_PORT_UCA0, &byte))
    {
        // Ignore carriage return or line feed when assembling command
        if (byte == '\r' || byte == '\n')
        {
            if (p8_rx_count > 0)
            {
                p8_rx_accumulator[p8_rx_count] = '\0';
                strncpy(p8_received_cmd, p8_rx_accumulator, P8_BUF_SIZE - 1);
                p8_received_cmd[P8_BUF_SIZE - 1] = '\0';
                p8_rx_count = 0;
                p8_fsm_state = P8_STATE_RECEIVED;
                display_changed = TRUE;
            }
        }
        else if (byte >= ' ' && byte <= '~')
        {
            if (p8_rx_count < P8_MAX_CMD_LEN)
            {
                p8_rx_accumulator[p8_rx_count++] = (char)byte;
                if (p8_rx_count == P8_MAX_CMD_LEN)
                {
                    p8_rx_accumulator[P8_MAX_CMD_LEN] = '\0';
                    strncpy(p8_received_cmd, p8_rx_accumulator, P8_BUF_SIZE - 1);
                    p8_received_cmd[P8_BUF_SIZE - 1] = '\0';
                    p8_rx_count = 0;
                    p8_fsm_state = P8_STATE_RECEIVED;
                    display_changed = TRUE;
                }
            }
        }

        // Homework 8 Loopback Assembly (checks for "NCSU  #1" once full 8 chars arrive)
        if (byte == '\r' || byte == '\n')
        {
            if (hw8_rx_count > 0)
            {
                hw8_rx_accumulator[hw8_rx_count] = '\0';
                if (strstr(hw8_rx_accumulator, "NCSU") != NULL)
                {
                    strncpy(hw8_received_str, hw8_rx_accumulator, P8_BUF_SIZE - 1);
                    hw8_received_str[P8_BUF_SIZE - 1] = '\0';
                    hw8_fsm_state = HW8_STATE_RECEIVED;
                    display_changed = TRUE;
                }
                hw8_rx_count = 0;
            }
        }
        else if (byte >= ' ' && byte <= '~')
        {
            if (hw8_rx_count < P8_MAX_CMD_LEN)
            {
                hw8_rx_accumulator[hw8_rx_count++] = (char)byte;
                hw8_rx_accumulator[hw8_rx_count] = '\0';
                if (strstr(hw8_rx_accumulator, "NCSU  #1") != NULL || hw8_rx_count >= 8)
                {
                    if (strstr(hw8_rx_accumulator, "NCSU") != NULL)
                    {
                        strncpy(hw8_received_str, hw8_rx_accumulator, P8_BUF_SIZE - 1);
                        hw8_received_str[P8_BUF_SIZE - 1] = '\0';
                        hw8_fsm_state = HW8_STATE_RECEIVED;
                        display_changed = TRUE;
                    }
                }
            }
            else
            {
                // Roll buffer if full without newline so subsequent frames are never dropped
                hw8_rx_accumulator[0] = (char)byte;
                hw8_rx_accumulator[1] = '\0';
                hw8_rx_count = 1;
            }
        }
    }

    // Check UCA1 (J14 / USB Backchannel) receive buffer
    while (Serial_Getc(SERIAL_PORT_UCA1, &byte))
    {
        if (byte == '\r' || byte == '\n')
        {
            if (p8_rx_count > 0)
            {
                p8_rx_accumulator[p8_rx_count] = '\0';
                strncpy(p8_received_cmd, p8_rx_accumulator, P8_BUF_SIZE - 1);
                p8_received_cmd[P8_BUF_SIZE - 1] = '\0';
                p8_rx_count = 0;
                p8_fsm_state = P8_STATE_RECEIVED;
                display_changed = TRUE;
            }
        }
        else if (byte >= ' ' && byte <= '~')
        {
            if (p8_rx_count < P8_MAX_CMD_LEN)
            {
                p8_rx_accumulator[p8_rx_count++] = (char)byte;
                if (p8_rx_count == P8_MAX_CMD_LEN)
                {
                    p8_rx_accumulator[P8_MAX_CMD_LEN] = '\0';
                    strncpy(p8_received_cmd, p8_rx_accumulator, P8_BUF_SIZE - 1);
                    p8_received_cmd[P8_BUF_SIZE - 1] = '\0';
                    p8_rx_count = 0;
                    p8_fsm_state = P8_STATE_RECEIVED;
                    display_changed = TRUE;
                }
            }
        }

        if (byte == '\r' || byte == '\n')
        {
            if (hw8_rx_count > 0)
            {
                hw8_rx_accumulator[hw8_rx_count] = '\0';
                if (strstr(hw8_rx_accumulator, "NCSU") != NULL)
                {
                    strncpy(hw8_received_str, hw8_rx_accumulator, P8_BUF_SIZE - 1);
                    hw8_received_str[P8_BUF_SIZE - 1] = '\0';
                    hw8_fsm_state = HW8_STATE_RECEIVED;
                    display_changed = TRUE;
                }
                hw8_rx_count = 0;
            }
        }
        else if (byte >= ' ' && byte <= '~')
        {
            if (hw8_rx_count < P8_MAX_CMD_LEN)
            {
                hw8_rx_accumulator[hw8_rx_count++] = (char)byte;
                hw8_rx_accumulator[hw8_rx_count] = '\0';
                if (strstr(hw8_rx_accumulator, "NCSU  #1") != NULL || hw8_rx_count >= 8)
                {
                    if (strstr(hw8_rx_accumulator, "NCSU") != NULL)
                    {
                        strncpy(hw8_received_str, hw8_rx_accumulator, P8_BUF_SIZE - 1);
                        hw8_received_str[P8_BUF_SIZE - 1] = '\0';
                        hw8_fsm_state = HW8_STATE_RECEIVED;
                        display_changed = TRUE;
                    }
                }
            }
            else
            {
                hw8_rx_accumulator[0] = (char)byte;
                hw8_rx_accumulator[1] = '\0';
                hw8_rx_count = 1;
            }
        }
    }
}

//------------------------------------------------------------------------------
// Function: Init_Project_8_State
// Description: Sets Project 8 into initial Waiting state.
//------------------------------------------------------------------------------
void Init_Project_8_State(void)
{
    p8_fsm_state = P8_STATE_WAITING;
    p8_received_cmd[0] = '\0';
    p8_transmit_cmd[0] = '\0';
    p8_rx_count = 0;
    serial_relay_mode = FALSE;
}

//------------------------------------------------------------------------------
// Function: Run_Project_8
// Description: Periodic executive for Project 8 state machine.
//------------------------------------------------------------------------------
void Run_Project_8(void)
{
    // Background polling is driven via Process_Serial_IO()
}

//------------------------------------------------------------------------------
// Function: Project_8_Handle_SW1
// Description: SW1 triggers return transmission of the received command back to
//              the external terminal (AD2 / PC).
//------------------------------------------------------------------------------
void Project_8_Handle_SW1(void)
{
    if (p8_fsm_state == P8_STATE_RECEIVED || p8_received_cmd[0] != '\0')
    {
        // Move received command to transmit buffer
        strncpy(p8_transmit_cmd, p8_received_cmd, P8_BUF_SIZE - 1);
        p8_transmit_cmd[P8_BUF_SIZE - 1] = '\0';

        // Clear received buffer
        p8_received_cmd[0] = '\0';

        // Transition state to Transmit
        p8_fsm_state = P8_STATE_TRANSMIT;

        // Transmit command with CRLF out both J9 (AD2) and J14 (PC)
        Serial_Broadcast(p8_transmit_cmd);
        Serial_Broadcast("\r\n");

        display_changed = TRUE;
    }
}

//------------------------------------------------------------------------------
// Function: Project_8_Handle_SW2
// Description: SW2 alternates baud rate dynamically between 115,200 and 460,800.
//------------------------------------------------------------------------------
void Project_8_Handle_SW2(void)
{
    if (current_baud_idx == BAUD_INDEX_115200)
    {
        Set_Serial_Baud(BAUD_INDEX_460800);
    }
    else
    {
        Set_Serial_Baud(BAUD_INDEX_115200);
    }

    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Project8_Process_Display
// Description: Updates the DOGS104 LCD according to the Project 8 specification:
//              - State 1 (Waiting): Line 1 "Waiting", Line 3 Baud, Lines 2 & 4 blank.
//              - State 2 (Received): Line 1 "Received", Line 4 10-char command.
//              - State 3 (Transmit): Line 1 "Transmit", Line 2 returned command.
//------------------------------------------------------------------------------
void Project8_Process_Display(void)
{
    const char *baud_str;

    if (current_baud_idx == BAUD_INDEX_115200)
    {
        baud_str = baud_disp_115k;
    }
    else if (current_baud_idx == BAUD_INDEX_460800)
    {
        baud_str = baud_disp_460k;
    }
    else
    {
        baud_str = baud_disp_9600;
    }

    // Line 3 always displays current centered baud rate
    strcpy(display_line[LINE_3], baud_str);

    switch (p8_fsm_state)
    {
        case P8_STATE_WAITING:
        default:
            strcpy(display_line[LINE_1], " Waiting  ");
            strcpy(display_line[LINE_2], "          ");
            strcpy(display_line[LINE_4], "          ");
            break;

        case P8_STATE_RECEIVED:
            strcpy(display_line[LINE_1], " Received ");
            strcpy(display_line[LINE_2], "          ");
            // Format received command into Line 4 padded to 10 characters
            {
                unsigned int i;
                unsigned int len = strlen(p8_received_cmd);
                for (i = 0; i < P8_MAX_CMD_LEN; i++)
                {
                    if (i < len)
                    {
                        display_line[LINE_4][i] = p8_received_cmd[i];
                    }
                    else
                    {
                        display_line[LINE_4][i] = ' ';
                    }
                }
                display_line[LINE_4][LAST_CHAR_INDEX] = '\0';
            }
            break;

        case P8_STATE_TRANSMIT:
            strcpy(display_line[LINE_1], " Transmit ");
            strcpy(display_line[LINE_4], "          ");
            // Format transmitted command into Line 2 padded to 10 characters
            {
                unsigned int i;
                unsigned int len = strlen(p8_transmit_cmd);
                for (i = 0; i < P8_MAX_CMD_LEN; i++)
                {
                    if (i < len)
                    {
                        display_line[LINE_2][i] = p8_transmit_cmd[i];
                    }
                    else
                    {
                        display_line[LINE_2][i] = ' ';
                    }
                }
                display_line[LINE_2][LAST_CHAR_INDEX] = '\0';
            }
            break;
    }
}

//------------------------------------------------------------------------------
// Function: Init_Homework_8_State
// Description: Initializes Homework 8 state machine and starts the 5-second splash.
//------------------------------------------------------------------------------
void Init_Homework_8_State(void)
{
    hw8_fsm_state = HW8_STATE_SPLASH;
    hw8_timer_ticks = HW8_SPLASH_TICKS; // 5.0 seconds (1000 * 5ms)
    hw8_countdown_ticks = 0;
    hw8_last_ticks = time_ticks_5ms;
    hw8_received_str[0] = '\0';
    hw8_rx_count = 0;
    serial_relay_mode = TRUE; // Enable cross-forwarding between UCA0 and UCA1
}

//------------------------------------------------------------------------------
// Function: Run_Homework_8
// Description: Manages the 5-second startup splash and 2.0-second transmission delay.
//------------------------------------------------------------------------------
void Run_Homework_8(void)
{
    unsigned int cur_ticks = time_ticks_5ms;
    unsigned int elapsed = cur_ticks - hw8_last_ticks;
    if (elapsed == 0)
    {
        return;
    }
    hw8_last_ticks = cur_ticks;

    // Handle initial 5.0s splash screen countdown
    if (hw8_fsm_state == HW8_STATE_SPLASH)
    {
        if (hw8_timer_ticks > elapsed)
        {
            hw8_timer_ticks -= elapsed;
        }
        else
        {
            hw8_timer_ticks = 0;
            hw8_fsm_state = HW8_STATE_IDLE;
            display_changed = TRUE;
        }
    }

    // Handle 2.0s transmission countdown
    if (hw8_fsm_state == HW8_STATE_WAIT_TX)
    {
        if (hw8_countdown_ticks > elapsed)
        {
            hw8_countdown_ticks -= elapsed;
        }
        else
        {
            hw8_countdown_ticks = 0;
            hw8_rx_count = 0;
            hw8_rx_accumulator[0] = '\0';

            // Flush any stale bytes from RX ring buffers before transmitting
            {
                unsigned char dummy;
                while (Serial_Getc(SERIAL_PORT_UCA0, &dummy)) {}
                while (Serial_Getc(SERIAL_PORT_UCA1, &dummy)) {}
            }

            hw8_fsm_state = HW8_STATE_IDLE;

            // Transmit "NCSU  #1" out UCA1 (and UCA0)
            Serial_Puts(SERIAL_PORT_UCA1, test_string);
            Serial_Puts(SERIAL_PORT_UCA1, "\r\n");
            Serial_Puts(SERIAL_PORT_UCA0, test_string);
            Serial_Puts(SERIAL_PORT_UCA0, "\r\n");

            display_changed = TRUE;
        }
    }
}

//------------------------------------------------------------------------------
// Function: Homework_8_Handle_SW1
// Description: Configures 115,200 Baud, clears Lines 1 & 2, centers "115,200" on
//              Line 4, and initiates 2.0s delay before sending "NCSU  #1".
//------------------------------------------------------------------------------
void Homework_8_Handle_SW1(void)
{
    Set_Serial_Baud(BAUD_INDEX_115200);
    hw8_received_str[0] = '\0';
    hw8_rx_count = 0;
    hw8_rx_accumulator[0] = '\0';
    hw8_last_ticks = time_ticks_5ms;
    hw8_fsm_state = HW8_STATE_WAIT_TX;
    hw8_countdown_ticks = HW8_DELAY_2S_TICKS; // 2.0 seconds (400 * 5ms)
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Homework_8_Handle_SW2
// Description: Configures 460,800 Baud, clears Lines 1 & 2, centers "460,800" on
//              Line 4, and initiates 2.0s delay before sending "NCSU  #1".
//------------------------------------------------------------------------------
void Homework_8_Handle_SW2(void)
{
    Set_Serial_Baud(BAUD_INDEX_460800);
    hw8_received_str[0] = '\0';
    hw8_rx_count = 0;
    hw8_rx_accumulator[0] = '\0';
    hw8_last_ticks = time_ticks_5ms;
    hw8_fsm_state = HW8_STATE_WAIT_TX;
    hw8_countdown_ticks = HW8_DELAY_2S_TICKS; // 2.0 seconds (400 * 5ms)
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Homework8_Process_Display
// Description: Updates the LCD display to match HW8 specification:
//              - Splash Screen (5s): Centered title and baud rate.
//              - Idle / After 5s: Lines 1 & 2 clear, Line 3 "   Baud   ", Line 4 baud.
//              - Received: Line 1 displays received string (e.g. "NCSU  #1").
//------------------------------------------------------------------------------
void Homework8_Process_Display(void)
{
    const char *baud_str;

    if (current_baud_idx == BAUD_INDEX_115200)
    {
        baud_str = baud_disp_115k;
    }
    else if (current_baud_idx == BAUD_INDEX_460800)
    {
        baud_str = baud_disp_460k;
    }
    else
    {
        baud_str = baud_disp_9600;
    }

    if (hw8_fsm_state == HW8_STATE_SPLASH)
    {
        strcpy(display_line[LINE_1], "  HW 08   ");
        strcpy(display_line[LINE_2], "SERIALCOMM");
        strcpy(display_line[LINE_3], "J9 & J14  ");
        strcpy(display_line[LINE_4], baud_str);
    }
    else if (hw8_fsm_state == HW8_STATE_RECEIVED)
    {
        // Display received string on Line 1
        unsigned int i;
        unsigned int len = strlen(hw8_received_str);
        for (i = 0; i < P8_MAX_CMD_LEN; i++)
        {
            if (i < len)
            {
                display_line[LINE_1][i] = hw8_received_str[i];
            }
            else
            {
                display_line[LINE_1][i] = ' ';
            }
        }
        display_line[LINE_1][LAST_CHAR_INDEX] = '\0';

        strcpy(display_line[LINE_2], "          ");
        strcpy(display_line[LINE_3], "   Baud   ");
        strcpy(display_line[LINE_4], baud_str);
    }
    else // HW8_STATE_IDLE or HW8_STATE_WAIT_TX
    {
        strcpy(display_line[LINE_1], "          ");
        strcpy(display_line[LINE_2], "          ");
        strcpy(display_line[LINE_3], "   Baud   ");
        strcpy(display_line[LINE_4], baud_str);
    }
}
