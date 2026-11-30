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
#include "Include/calibration.h"
#include "Include/sensor.h"
#include "Include/bno055.h"
#include "Include/vl53l0x.h"
#include "Include/optical_flow.h"
#include "Include/test_modes.h"
#include "Include/project10.h"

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
volatile unsigned char pc_tx_enabled    = TRUE;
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
static unsigned int iot_active_raw_val   = 0;
static unsigned char iot_imu_turn_active = FALSE;
static int iot_lock_heading_deg          = 0;
static unsigned int iot_turn_elapsed_ticks = 0;
static Cal_Turn_Session_t iot_turn_sess;
static unsigned char iot_home_ap_found   = FALSE;
static unsigned char iot_scan_complete   = FALSE;
static unsigned char iot_join_failed     = FALSE;
static unsigned char iot_wifi_associated = FALSE;
static unsigned char iot_dhcp_polls      = 0;
static unsigned int  iot_reconnect_jitter_ticks = 0;

// Optical Flow Rover Odometry, Stuck Guard, Arcade & Telemetry TX State
int iot_odom_x_cm                        = 0;
int iot_odom_y_cm                        = 0;
unsigned char iot_stuck_flag             = FALSE;
unsigned char iot_active_link_id         = IOT_LINK_NONE;
static long iot_odom_rem_y               = 0;
static int iot_odom_sub_x_q7             = 0;
static int iot_odom_sub_y_q7             = 0;
static long iot_dist_counts              = 0;
static long iot_dist_target_counts       = 0;
static int iot_odom_prev_hdg             = -1;
static signed char iot_arcade_thr        = 0;
static signed char iot_arcade_steer      = 0;
static signed char iot_arcade_prev_thr   = 0;
static signed char iot_arcade_prev_steer = 0;
static Cal_Speed_Tier_t iot_speed_tier   = SPEED_TIER_MED;
static int iot_cached_heading            = 0;
static int iot_cached_yaw                = 0;
static unsigned char iot_imu_miss_count  = 0;
static unsigned int iot_imu_poll_div     = 0;
static unsigned int iot_flow_poll_div    = 0;
static unsigned int iot_tof_poll_div     = 0;
static unsigned int iot_tel_stream_div   = 0;
static unsigned int iot_idle_tel_div     = 0;
static unsigned int iot_linear_run_ticks = 0;
static unsigned char iot_tof_close_hits  = 0;

// Project 10 course executive state
unsigned char p10_phase                  = P10_PHASE_WIFI_BOOT;
unsigned char p10_arrived_pad            = RESET_STATE;
unsigned int  p10_course_secs            = RESET_STATE;
unsigned char p10_timer_running          = FALSE;
unsigned char iot_tof_guard_enabled      = TRUE;
char          p10_last_cmd_5[6]          = "     ";
static unsigned int p10_sec_tick_accum   = RESET_STATE;

#define P10_TEL_BUF_SIZE                 (96U)
#define P10_TEL_MIN_BUF_LEN              (64U)
#define P10_TEL_TAG_COUNT                (13U)
#define P10_PAD_TEMPLATE                 ("Arrived 0 ")
#define IOT_TOF_POLL_TICKS_ACT           (6U)    // 30ms active forward ToF polling
#define IOT_TEL_RC_TICKS                 (30U)   // 150ms discrete RC telemetry period
#define IOT_TEL_ARCADE_TICKS             (50U)   // 250ms Arcade RC telemetry period

static unsigned int P10_Get_Tof_Stop_Mm(void)
{
    unsigned int stop_mm = car_cal.tof_stop_mm;
    if (stop_mm < TOF_STOP_MIN_MM || stop_mm > TOF_STOP_MAX_MM)
    {
        stop_mm = DEFAULT_TOF_STOP_MM;
    }
    return stop_mm;
}

typedef enum {
    TEL_TX_IDLE = 0,
    TEL_TX_PROMPT_WAIT,
    TEL_TX_WAIT_OK
} IoT_Tel_Tx_State_t;

static IoT_Tel_Tx_State_t iot_tel_state  = TEL_TX_IDLE;
static unsigned char iot_tel_pending     = FALSE;
static unsigned char iot_tel_got_prompt  = FALSE;
static unsigned char iot_tel_got_error   = FALSE;
static unsigned char iot_tel_got_send_ok = FALSE;
static unsigned int  iot_tel_timer       = 0;
static unsigned char iot_tel_retries     = 0;
static char          iot_tel_buf[P10_TEL_BUF_SIZE];
static unsigned char iot_tel_len         = 0;

extern volatile unsigned int backlight_timer_ticks;

// ntfy.sh Non-Blocking IP Push Notification State
typedef enum {
    NTFY_IDLE = 0,
    NTFY_CONNECT_WAIT,
    NTFY_PROMPT_WAIT,
    NTFY_SEND_HDR,
    NTFY_SEND_BODY,
    NTFY_DONE_WAIT
} IoT_Ntfy_State_t;

static char           iot_ip_raw[IOT_IP_MAX_LEN]           = "";
static char           iot_last_notified_ip[IOT_IP_MAX_LEN] = "";
static unsigned char  iot_ntfy_pending     = FALSE;
static IoT_Ntfy_State_t iot_ntfy_state     = NTFY_IDLE;
static unsigned int   iot_ntfy_timer       = 0;
static unsigned char  iot_ntfy_retries     = 0;
static unsigned char  iot_ntfy_got_connect = FALSE;
static unsigned char  iot_ntfy_got_prompt  = FALSE;
static unsigned char  iot_ntfy_got_error   = FALSE;
static unsigned char  iot_ntfy_got_send_ok = FALSE;
static char           iot_ntfy_hdr[112];
static char           iot_ntfy_body[48];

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
    pc_tx_enabled = TRUE;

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
// Function: Serial_Poll_UCA0_RX
// Description: Drains hardware UCA0RXBUF into uca0_rx_ring while interrupts are
//              masked during bit-banged I2C transactions to prevent 115,200-baud
//              RX overruns on incoming ESP32 +IPD / Arcade packets.
// Inputs: None
// Outputs: None
// Globals: uca0_rx_ring, UCA0IFG, UCA0RXBUF
//------------------------------------------------------------------------------
void Serial_Poll_UCA0_RX(void)
{
#ifndef HOST_TEST
    if (UCA0IFG & UCRXIFG)
    {
        unsigned char rx_byte = (unsigned char)UCA0RXBUF;
        unsigned int next_head = (uca0_rx_ring.head + 1U) & SERIAL_RING_MASK;
        if (next_head != uca0_rx_ring.tail)
        {
            uca0_rx_ring.buffer[uca0_rx_ring.head] = rx_byte;
            uca0_rx_ring.head = next_head;
        }
    }
#endif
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

static signed char sin_deg_q7(int deg)
{
    static const unsigned char q_sin[10] = { 0, 22, 43, 64, 82, 98, 111, 120, 125, 127 };
    signed char sign = 1;
    unsigned char idx = 0;
    unsigned int interp;

    while (deg < 0)    { deg += 360; }
    while (deg >= 360) { deg -= 360; }

    if (deg > 180)
    {
        deg = 360 - deg;
        sign = -1;
    }
    if (deg > 90)
    {
        deg = 180 - deg;
    }
    while (deg >= 10 && idx < 9U)
    {
        deg -= 10;
        idx++;
    }
    if (idx >= 9U)
    {
        return (signed char)(sign * (int)q_sin[9]);
    }
    interp = (unsigned int)q_sin[idx] * (unsigned int)(10 - deg) +
             (unsigned int)q_sin[idx + 1U] * (unsigned int)deg + 5U;
    interp = (unsigned int)(((unsigned long)interp * 205UL) >> 11);
    return (signed char)(sign * (int)interp);
}

static signed char cos_deg_q7(int deg)
{
    return sin_deg_q7(deg + 90);
}

static unsigned char Format_Int_Dec(char *dst, int val)
{
    unsigned char idx = 0;
    unsigned int mag;
    unsigned int places[4] = { 10000U, 1000U, 100U, 10U };
    unsigned char started = FALSE;
    unsigned char p_i;

    if (val < 0)
    {
        dst[idx++] = '-';
        mag = (unsigned int)(-val);
    }
    else
    {
        mag = (unsigned int)val;
    }

    for (p_i = 0; p_i < 4U; p_i++)
    {
        unsigned int step = places[p_i];
        unsigned char d = 0;
        while (mag >= step)
        {
            mag -= step;
            d++;
        }
        if (d > 0 || started)
        {
            dst[idx++] = (char)('0' + d);
            started = TRUE;
        }
    }
    dst[idx++] = (char)('0' + (unsigned char)mag);
    dst[idx] = '\0';
    return idx;
}

//------------------------------------------------------------------------------
// Function: IoT_Reset_Odometry
// Description: Zeroes optical flow odometry accumulators & stuck alert flag.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void IoT_Reset_Odometry(void)
{
    iot_odom_x_cm = 0;
    iot_odom_y_cm = 0;
    iot_odom_rem_y = 0;
    iot_odom_sub_x_q7 = 0;
    iot_odom_sub_y_q7 = 0;
    iot_odom_prev_hdg = bno055_present ? bno055_current_heading : -1;
    iot_stuck_flag = FALSE;
    Flow_Reset_Origin();
}

//------------------------------------------------------------------------------
// Function: P10_Set_Last_Cmd_5
// Description: Latches the 5-char summary of a command ("F0002") without PIN.
// Inputs: dir    - Single-character direction/command opcode
//         digits - Pointer to 4 ASCII digits following opcode
// Outputs: None
//------------------------------------------------------------------------------
static void P10_Set_Last_Cmd_5(char dir, const char *digits)
{
    p10_last_cmd_5[0] = dir;
    p10_last_cmd_5[1] = digits[0];
    p10_last_cmd_5[2] = digits[1];
    p10_last_cmd_5[3] = digits[2];
    p10_last_cmd_5[4] = digits[3];
    p10_last_cmd_5[5] = NULL_CHAR;
}

//------------------------------------------------------------------------------
// Function: P10_Start_Course_If_Needed
// Description: Optionally latches the 5-char summary of the current command,
//              starts the course seconds counter on first command, and enters
//              remote IoT active display phase if still in boot/waiting.
// Inputs: dir        - Single-character direction/command opcode
//         digits     - Pointer to 4 ASCII digits following opcode
//         update_cmd - TRUE to update Line-4 summary immediately
// Outputs: None
//------------------------------------------------------------------------------
static void P10_Start_Course_If_Needed(char dir, const char *digits, unsigned char update_cmd)
{
    if (update_cmd)
    {
        P10_Set_Last_Cmd_5(dir, digits);
    }

    if (!p10_timer_running && p10_phase != P10_PHASE_BL_COMPLETE)
    {
        p10_timer_running  = TRUE;
        p10_course_secs    = RESET_STATE;
        p10_sec_tick_accum = RESET_STATE;
    }
    if (p10_phase < P10_PHASE_IOT_ACTIVE)
    {
        p10_phase = P10_PHASE_IOT_ACTIVE;
    }
}

//------------------------------------------------------------------------------
// Function: IoT_Format_Telemetry_Line
// Description: Formats division-free #TEL status packet including BNO055
//              heading, ToF distance, VBAT, XY odometry, Project 10 flags,
//              BL stage/laps, course seconds, and current pad number.
// Inputs: dst - Destination buffer, max_len - Capacity in bytes
// Outputs: Formatted byte length (0 if invalid buffer)
//------------------------------------------------------------------------------
unsigned char IoT_Format_Telemetry_Line(char *dst, unsigned char max_len)
{
    unsigned char idx = 0;
    char num[8];
    unsigned char n_len;
    unsigned char flags = 0;
    int ang = bno055_present ? bno055_current_heading : -1;
    int tof = -1;
    unsigned int vbat = Get_Battery_Voltage_Atomic();
    unsigned int ir_l = 0U;
    unsigned int ir_r = 0U;

    if (dst == NULL || max_len < P10_TEL_MIN_BUF_LEN)
    {
        return 0;
    }

    Get_Line_Sensors_Atomic(&ir_l, &ir_r);

    if (vl53l0x_present)
    {
        if (vl53l0x_range_status != VL53L0X_RANGE_VALID || vl53l0x_last_distance_mm >= 2000U)
        {
            tof = 9999;
        }
        else
        {
            int d = (int)vl53l0x_last_distance_mm + car_cal.tof_offset_mm;
            tof = (d > 0) ? d : 0;
        }
    }

    if (iot_fsm_state == IOT_STATE_EXECUTING_CMD || P10_BL_Is_Active()) flags |= IOT_TEL_FLAG_MOVING;
    if (iot_stuck_flag)                                                 flags |= IOT_TEL_FLAG_STUCK;
    if (iot_imu_turn_active)                                            flags |= IOT_TEL_FLAG_TURNING;
    if (bno055_present)                                                 flags |= IOT_TEL_FLAG_IMU_VALID;
    if (iot_tof_guard_enabled)                                          flags |= IOT_TEL_FLAG_TOF_GUARD;
    if (ir_calibrated_flag)                                             flags |= IOT_TEL_FLAG_IR_CAL;

    {
        static const char *tags[P10_TEL_TAG_COUNT] = {
            "#TEL A=", " D=", " V=", " X=", " Y=", " F=", " B=", " L=", " T=", " P=", " S=", " IL=", " IR="
        };
        int vals[P10_TEL_TAG_COUNT];
        unsigned char t_i;
        vals[0] = ang;
        vals[1] = tof;
        vals[2] = (int)vbat;
        vals[3] = iot_odom_x_cm;
        vals[4] = iot_odom_y_cm;
        vals[5] = (int)flags;
        vals[6] = (int)P10_BL_Get_Stage();
        vals[7] = (int)P10_BL_Get_Lap_Count();
        vals[8] = (int)p10_course_secs;
        vals[9] = (int)p10_arrived_pad;
        vals[10] = (int)P10_Get_Tof_Stop_Mm();
        vals[11] = (int)ir_l;
        vals[12] = (int)ir_r;

        for (t_i = 0; t_i < P10_TEL_TAG_COUNT; t_i++)
        {
            const char *tg = tags[t_i];
            while (*tg != '\0' && (idx + 8U) < max_len)
            {
                dst[idx++] = *tg++;
            }
            n_len = Format_Int_Dec(num, vals[t_i]);
            if ((idx + n_len + 3U) < max_len)
            {
                memcpy(&dst[idx], num, n_len);
                idx += n_len;
            }
        }
    }

    dst[idx++] = '\r';
    dst[idx++] = '\n';
    dst[idx] = '\0';
    return idx;
}

void IoT_Request_Telemetry(void)
{
    if (iot_fsm_state != IOT_STATE_EXECUTING_CMD && !Is_Calibration_Active() &&
        !P10_BL_Is_Active() && bat_voltage_hundredths >= BAT_MIN_ENABLE_HUNDREDTHS)
    {
        if (bno055_present)      BNO055_Read_Motion_Telemetry(&iot_cached_heading, &iot_cached_yaw);
        if (vl53l0x_present)     VL53L0X_Poll_Distance_mm(0);
        if (flow_sensor_present) Flow_Update_Odometry();
    }
    iot_tel_pending = TRUE;
    iot_idle_tel_div = 0;
}

static void IoT_Parse_Link_From_Line(const char *line)
{
    const char *m;
    if (line == NULL)
    {
        return;
    }
    m = strstr(line, "+IPD,");
    if (m != NULL && m[5] >= '0' && m[5] <= '3')
    {
        iot_active_link_id = (unsigned char)(m[5] - '0');
        if (iot_fsm_state == IOT_STATE_READY)
        {
            iot_state_ticks = 0;
        }
    }
    else if (line[0] >= '0' && line[0] <= '3')
    {
        if (strncmp(line + 1, ",CONNECT", 8) == 0)
        {
            iot_active_link_id = (unsigned char)(line[0] - '0');
        }
        else if (strncmp(line + 1, ",CLOSED", 7) == 0 &&
                 (unsigned char)(line[0] - '0') == iot_active_link_id)
        {
            iot_active_link_id = IOT_LINK_NONE;
        }
    }
}

static void IoT_Clear_Queue(void)
{
    All_Motors_Off();
    iot_imu_turn_active = FALSE;
    iot_imu_miss_count = 0;
    iot_turn_elapsed_ticks = 0;
    iot_cmd_head = 0;
    iot_cmd_tail = 0;
    iot_cmd_queue_count = 0;
    iot_cmd_ticks_left = 0;
    if (iot_fsm_state == IOT_STATE_EXECUTING_CMD)
    {
        iot_fsm_state = IOT_STATE_READY;
    }
}

static unsigned char IoT_Update_Flow_Odometry(int heading, unsigned char check_stall,
                                              unsigned char integrate_xy)
{
    static unsigned char iot_flow_stall_polls = 0;
    long cpc = (car_cal.flow_counts_per_cm >= 10U) ? (long)car_cal.flow_counts_per_cm : (long)DEFAULT_FLOW_COUNTS_PER_CM;
    int delta_cm = 0;
    int d_hdg = 0;
    long rot_bias = 0L;
    long net_dy = 0L;

    if (!flow_sensor_present)
    {
        iot_flow_stall_polls = 0;
        return FALSE;
    }
    Flow_Update_Odometry();

    if (iot_odom_prev_hdg < 0)
    {
        iot_odom_prev_hdg = heading;
    }
    d_hdg = PID_Compute_Heading_Error(heading, iot_odom_prev_hdg);
    iot_odom_prev_hdg = heading;

    if (!integrate_xy)
    {
        iot_flow_stall_polls = 0;
        return FALSE;
    }

    // Left-mounted PMW3901 (~7.5 cm left of axle midline = ~0.1309 cm/deg -> 1072/8192):
    // CW rotation (+d_hdg) sweeps left-side sensor forward (+Y), so subtract that rotational arc.
    if (d_hdg != 0)
    {
        unsigned int abs_d = (unsigned int)((d_hdg < 0) ? -d_hdg : d_hdg);
        unsigned long abs_rot = (((unsigned long)abs_d * (unsigned long)cpc * 1072UL) >> 13);
        rot_bias = (d_hdg > 0) ? (long)abs_rot : -(long)abs_rot;
    }
    net_dy = (long)flow_delta_y - rot_bias;

    iot_dist_counts += (net_dy >= 0L) ? net_dy : -net_dy;
    iot_odom_rem_y += net_dy;

    while (iot_odom_rem_y >= cpc)  { delta_cm++; iot_odom_rem_y -= cpc; }
    while (iot_odom_rem_y <= -cpc) { delta_cm--; iot_odom_rem_y += cpc; }

    if (delta_cm != 0)
    {
        iot_odom_sub_x_q7 += delta_cm * (int)sin_deg_q7(heading);
        iot_odom_sub_y_q7 += delta_cm * (int)cos_deg_q7(heading);
        while (iot_odom_sub_x_q7 >= 127)  { iot_odom_x_cm++; iot_odom_sub_x_q7 -= 127; }
        while (iot_odom_sub_x_q7 <= -127) { iot_odom_x_cm--; iot_odom_sub_x_q7 += 127; }
        while (iot_odom_sub_y_q7 >= 127)  { iot_odom_y_cm++; iot_odom_sub_y_q7 -= 127; }
        while (iot_odom_sub_y_q7 <= -127) { iot_odom_y_cm--; iot_odom_sub_y_q7 += 127; }
    }

    if (check_stall && (flow_squal >= FLOW_SQUAL_MIN))
    {
        if (flow_delta_x == 0 && flow_delta_y == 0)
        {
            if (iot_flow_stall_polls < 255U) iot_flow_stall_polls++;
        }
        else
        {
            iot_flow_stall_polls = 0;
        }
        if (iot_linear_run_ticks >= 50U && iot_flow_stall_polls >= 15U)
        {
            iot_flow_stall_polls = 0;
            iot_stuck_flag = TRUE;
            iot_active_dir = 'S';
            IoT_Clear_Queue();
            Set_DAC_Target(DAC_BRAKE_VALUE);
            strcpy(iot_active_cmd_str, "  STUCK   ");
            IoT_Request_Telemetry();
            display_changed = TRUE;
            return TRUE;
        }
    }
    else
    {
        iot_flow_stall_polls = 0;
    }
    return FALSE;
}

static void Fill_IoT_Cmd_Slot(IoT_Motion_Cmd_t *slot, char dir, const char *digits,
                              unsigned int val, unsigned int ticks,
                              signed char thr, signed char str, unsigned char tier)
{
    slot->direction = dir;
    slot->raw_value = val;
    slot->duration_ticks = ticks;
    slot->thr_step = thr;
    slot->steer_step = str;
    slot->speed_tier = tier;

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
                char raw_dir = p[1 + IOT_CMD_PIN_LEN];
                char dir = (raw_dir >= 'a' && raw_dir <= 'z') ? (char)(raw_dir - ('a' - 'A')) : raw_dir;
                const char *digits = &p[2 + IOT_CMD_PIN_LEN];

                if (dir == 'S')
                {
                    // Immediate emergency stop command
                    Stop_Calibration();
                    P10_BL_Abort();
                    iot_active_dir = 'S';
                    iot_stuck_flag = FALSE;
                    IoT_Clear_Queue();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    if (p10_phase == P10_PHASE_BL_ACTIVE)
                    {
                        p10_phase = P10_PHASE_IOT_ACTIVE;
                    }
                    if (p10_phase >= P10_PHASE_IOT_ACTIVE)
                    {
                        strcpy(p10_last_cmd_5, "S0000");
                    }
                    strcpy(iot_active_cmd_str, "   STOP   ");
                    IoT_Request_Telemetry();
                    Display_Trigger_Backlight();
                    display_changed = TRUE;
                    p += (2 + IOT_CMD_PIN_LEN);
                    continue;
                }

                if (dir == 'C')
                {
                    // ^1234C0000: Master Autonomous Calibration
                    P10_BL_Abort();
                    IoT_Clear_Queue();
                    Start_Master_Autonomous_Calibration(SERIAL_PORT_UCA0);
                    p += (6 + IOT_CMD_PIN_LEN);
                    continue;
                }

                if (dir == '?' || dir == 'A')
                {
                    // ^1234?0000 / ^1234A0000: Live Angle & Telemetry Probe
                    IoT_Request_Telemetry();
                    p += (6 + IOT_CMD_PIN_LEN);
                    continue;
                }

                if (dir == 'Z')
                {
                    // ^1234Z0000: Reset Odometry / Map Origin
                    IoT_Reset_Odometry();
                    IoT_Request_Telemetry();
                    p += (6 + IOT_CMD_PIN_LEN);
                    continue;
                }

                if ((dir == 'P' || dir == 'T' || dir == 'X' ||
                     dir == 'I' || dir == 'E' || dir == 'K') &&
                    digits[0] >= '0' && digits[0] <= '9' &&
                    digits[1] >= '0' && digits[1] <= '9' &&
                    digits[2] >= '0' && digits[2] <= '9' &&
                    digits[3] >= '0' && digits[3] <= '9')
                {
                    if (dir == 'P')
                    {
                        unsigned int pad = (unsigned int)(digits[3] - '0');
                        if (digits[0] == '0' && digits[1] == '0' && digits[2] == '0' &&
                            pad <= P10_MAX_PAD_NUM)
                        {
                            p10_arrived_pad = (unsigned char)pad;
                            if (pad > 0U)
                            {
                                P10_Start_Course_If_Needed('P', digits, TRUE);
                            }
                            IoT_Request_Telemetry();
                            Display_Trigger_Backlight();
                            display_changed = TRUE;
                        }
                    }
                    else if (dir == 'T')
                    {
                        if (digits[3] == '2')
                        {
                            Stop_Calibration();
                            P10_BL_Abort();
                            IoT_Clear_Queue();
                            Set_DAC_Target(DAC_BRAKE_VALUE);
                            iot_active_dir = 'S';
                            iot_tof_close_hits = RESET_STATE;
                            Start_Tof_Stop_Calibration(SERIAL_PORT_UCA0, FALSE);
                        }
                        else if (digits[3] == '3')
                        {
                            Reset_Tof_Stop_Default();
                            iot_tof_guard_enabled = TRUE;
                            iot_tof_close_hits = RESET_STATE;
                            IoT_Request_Telemetry();
                        }
                        else
                        {
                            iot_tof_guard_enabled = (digits[3] != '0') ? TRUE : FALSE;
                            iot_tof_close_hits = RESET_STATE;
                            IoT_Request_Telemetry();
                        }
                    }
                    else if (dir == 'X')
                    {
                        Stop_Calibration();
                        P10_BL_Abort();
                        IoT_Clear_Queue();
                        IoT_Reset_Odometry();
                        Set_DAC_Target(DAC_BRAKE_VALUE);
                        iot_active_dir      = 'S';
                        p10_arrived_pad     = RESET_STATE;
                        p10_course_secs     = RESET_STATE;
                        p10_sec_tick_accum  = RESET_STATE;
                        p10_timer_running   = FALSE;
                        p10_phase           = P10_PHASE_WAITING_INPUT;
                        strcpy(p10_last_cmd_5, "     ");
                        IoT_Request_Telemetry();
                        Display_Trigger_Backlight();
                        display_changed = TRUE;
                    }
                    else if (dir == 'I')
                    {
                        unsigned char mode0 = (unsigned char)(digits[0] - '0');
                        int mag_deg = (int)(digits[1] - '0') * (int)P10_ASCII_TEN + (int)(digits[2] - '0');
                        int aim_deg = 0;
                        unsigned char line_dir = P10_BL_LINE_DIR_AUTO;
                        unsigned char blank_cm = P10_BL_BLANK_PAD8_CM;

                        if (mag_deg > P10_BL_MAX_AIM_DEG) mag_deg = P10_BL_MAX_AIM_DEG;
                        if (mode0 == P10_CMD_I_LEFT_AUTO || mode0 == P10_CMD_I_LEFT_CW || mode0 == P10_CMD_I_LEFT_CCW)
                        {
                            aim_deg = -mag_deg;
                        }
                        else if (mode0 == P10_CMD_I_RIGHT_AUTO || mode0 == P10_CMD_I_RIGHT_CW || mode0 == P10_CMD_I_RIGHT_CCW)
                        {
                            aim_deg = mag_deg;
                        }

                        if (mode0 == P10_CMD_I_LEFT_CW || mode0 == P10_CMD_I_RIGHT_CW)
                        {
                            line_dir = P10_BL_LINE_DIR_CW;
                        }
                        else if (mode0 == P10_CMD_I_LEFT_CCW || mode0 == P10_CMD_I_RIGHT_CCW)
                        {
                            line_dir = P10_BL_LINE_DIR_CCW;
                        }

                        if (digits[3] == '0')      blank_cm = P10_BL_BLANK_LAB_CM;
                        else if (digits[3] == '2') blank_cm = P10_BL_BLANK_FAR_CM;
                        else                       blank_cm = P10_BL_BLANK_PAD8_CM;

                        Stop_Calibration();
                        IoT_Clear_Queue();
                        iot_active_dir = 'S';
                        if (p10_phase == P10_PHASE_BL_COMPLETE)
                        {
                            p10_phase = P10_PHASE_IOT_ACTIVE;
                        }
                        p10_arrived_pad = RESET_STATE;
                        P10_Start_Course_If_Needed('I', digits, TRUE);
                        p10_phase = P10_PHASE_BL_ACTIVE;
                        P10_BL_Start(aim_deg, line_dir, blank_cm);
                        IoT_Request_Telemetry();
                    }
                    else if (dir == 'K')
                    {
                        if (!P10_BL_Is_Active())
                        {
                            unsigned char k_cmd = (unsigned char)(digits[3] - '0');
                            if (k_cmd >= IR_REMOTE_CMD_AMBIENT && k_cmd <= IR_REMOTE_CMD_BLACK)
                            {
                                Request_IR_Calibration_Remote(k_cmd);
                            }
                            else
                            {
                                Cancel_IR_Calibration_Delay();
                                if (k_cmd == 0U)
                                {
                                    Emitter_On();
                                }
                                else
                                {
                                    Init_Calibration();
                                    Emitter_Off();
                                }
                                IoT_Request_Telemetry();
                            }
                        }
                    }
                    else
                    {
                        if (P10_BL_Is_Active())
                        {
                            P10_Set_Last_Cmd_5('E', digits);
                            P10_BL_Request_Exit((unsigned char)(digits[3] - '0'));
                        }
                    }

                    p += (6 + IOT_CMD_PIN_LEN);
                    continue;
                }

                if ((dir == 'F' || dir == 'B' || dir == 'R' || dir == 'L' || dir == 'G' || dir == 'D') &&
                    digits[0] >= '0' && digits[0] <= '9' &&
                    digits[1] >= '0' && digits[1] <= '9' &&
                    digits[2] >= '0' && digits[2] <= '9' &&
                    digits[3] >= '0' && digits[3] <= '9')
                {
                    if (P10_BL_Is_Active())
                    {
                        // Ignore RC commands while autonomous Black Line mode owns the car
                        p += (6 + IOT_CMD_PIN_LEN);
                        continue;
                    }
                    unsigned int val =
                        (unsigned int)(digits[0] - '0') * 1000U +
                        (unsigned int)(digits[1] - '0') * 100U +
                        (unsigned int)(digits[2] - '0') * 10U +
                        (unsigned int)(digits[3] - '0');
                    unsigned int ticks;
                    signed char thr = 0;
                    signed char str = 0;
                    unsigned char tier = (unsigned char)SPEED_TIER_MED;

                    p10_arrived_pad = RESET_STATE;
                    P10_Start_Course_If_Needed(
                        dir, digits,
                        (iot_cmd_queue_count == 0U &&
                         iot_fsm_state != IOT_STATE_EXECUTING_CMD) ? TRUE : FALSE);

                    if (dir == 'G')
                    {
                        // ^1234G<S><T><Spd>0: S='1..9' (-4..+4), T='1..9' (-4..+4), Spd='0..2'
                        int raw_thr = (int)(digits[0] - '5');
                        int raw_str = (int)(digits[1] - '5');
                        if (raw_thr < -4) raw_thr = -4;
                        if (raw_thr > 4)  raw_thr = 4;
                        if (raw_str < -4) raw_str = -4;
                        if (raw_str > 4)  raw_str = 4;
                        thr = (signed char)raw_thr;
                        str = (signed char)raw_str;
                        if (digits[2] == '0')      tier = (unsigned char)SPEED_TIER_SLOW;
                        else if (digits[2] == '2') tier = (unsigned char)SPEED_TIER_FAST;
                        else                       tier = (unsigned char)SPEED_TIER_MED;
                        ticks = (thr == 0 && str == 0) ? 1U : IOT_RC_LEASE_TICKS;
                    }
                    else if (dir == 'D')
                    {
                        if (val > 500U) val = 500U;
                        ticks = (val == 0U) ? 1U : 1600U;
                    }
                    else if (val == 0)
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
                        ticks = val * IOT_TICKS_PER_SEC;
                    }
                    else
                    {
                        ticks = val << 1;
                    }

                    // Zero-buffering latest-state-wins handling for continuous Arcade ('G')
                    if (dir == 'G')
                    {
                        if (thr == 0 && str == 0)
                        {
                            iot_active_dir = 'S';
                            IoT_Clear_Queue();
                            Set_DAC_Target(DAC_BRAKE_VALUE);
                            if (iot_fsm_state == IOT_STATE_EXECUTING_CMD)
                            {
                                iot_fsm_state = IOT_STATE_READY;
                            }
                            P10_Set_Last_Cmd_5(dir, digits);
                            strcpy(iot_active_cmd_str, "   STOP   ");
                            IoT_Request_Telemetry();
                            display_changed = TRUE;
                        }
                        else if (iot_fsm_state == IOT_STATE_EXECUTING_CMD &&
                                 !iot_imu_turn_active &&
                                 iot_active_dir == 'G')
                        {
                            P10_Set_Last_Cmd_5(dir, digits);
                            iot_cmd_ticks_left = ticks;
                            iot_cmd_head = 0;
                            iot_cmd_tail = 0;
                            iot_cmd_queue_count = 0;
                            if (thr != 0 && str == 0 &&
                                (iot_arcade_prev_steer != 0 ||
                                 iot_arcade_prev_thr == 0 ||
                                 ((thr > 0) != (iot_arcade_prev_thr > 0))))
                            {
                                iot_lock_heading_deg = iot_cached_heading;
                                Cal_Reset_Straight_PID(iot_cached_heading);
                            }
                            iot_arcade_thr = thr;
                            iot_arcade_steer = str;
                            iot_arcade_prev_thr = thr;
                            iot_arcade_prev_steer = str;
                            iot_speed_tier = (Cal_Speed_Tier_t)tier;
                            iot_active_cmd_str[4] = digits[0];
                            iot_active_cmd_str[5] = digits[1];
                            iot_active_cmd_str[6] = digits[2];
                            iot_active_cmd_str[7] = digits[3];
                        }
                        else if (iot_cmd_queue_count > 0U &&
                                 iot_cmd_queue[(iot_cmd_head - 1U) & (IOT_CMD_QUEUE_SIZE - 1U)].direction == 'G')
                        {
                            unsigned char last_idx = (unsigned char)((iot_cmd_head - 1U) & (IOT_CMD_QUEUE_SIZE - 1U));
                            Fill_IoT_Cmd_Slot(&iot_cmd_queue[last_idx], dir, digits, val, ticks, thr, str, tier);
                            if (iot_fsm_state != IOT_STATE_EXECUTING_CMD)
                            {
                                P10_Set_Last_Cmd_5(dir, digits);
                            }
                        }
                        else if (iot_cmd_queue_count < IOT_CMD_QUEUE_SIZE)
                        {
                            Fill_IoT_Cmd_Slot(&iot_cmd_queue[iot_cmd_head], dir, digits, val, ticks, thr, str, tier);
                            iot_cmd_head = (unsigned char)((iot_cmd_head + 1U) & (IOT_CMD_QUEUE_SIZE - 1U));
                            iot_cmd_queue_count++;
                        }
                    }
                    else if (iot_fsm_state == IOT_STATE_EXECUTING_CMD &&
                             iot_cmd_queue_count == 0 &&
                             !iot_imu_turn_active &&
                             ((dir == 'F' || dir == 'B') && iot_active_dir == dir))
                    {
                        P10_Set_Last_Cmd_5(dir, digits);
                        iot_cmd_ticks_left = ticks;
                    }
                    else if (iot_cmd_queue_count < IOT_CMD_QUEUE_SIZE)
                    {
                        Fill_IoT_Cmd_Slot(&iot_cmd_queue[iot_cmd_head], dir, digits, val, ticks, thr, str, tier);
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

    IoT_Parse_Link_From_Line(line);

    if (strstr(line, "WIFI CONNECTED") != NULL)
    {
        iot_wifi_associated = TRUE;
    }

    if (strstr(line, "WIFI GOT IP") != NULL)
    {
        iot_wifi_associated = TRUE;
        iot_dhcp_polls = 0;
        P3OUT |= IOT_LINK_CPU;
        iot_join_failed = FALSE;
        iot_state_ticks = 0;
        iot_fsm_state = IOT_STATE_SEND_CIPMUX;
        Display_Trigger_Backlight();
        display_changed = TRUE;
    }
    else if (strstr(line, "WIFI DISCONNECT") != NULL)
    {
        P3OUT &= ~IOT_LINK_CPU;
        iot_wifi_associated = FALSE;
        iot_dhcp_polls = 0;
        iot_last_notified_ip[0] = '\0';
        iot_ntfy_pending = FALSE;
        iot_ntfy_state = NTFY_IDLE;
        // Only trigger reconnect if we were already connected/idle;
        // do not interrupt an active scan or AT+CWJAP attempt.
        if (iot_fsm_state >= IOT_STATE_SEND_CIPMUX)
        {
            iot_state_ticks = 0;
            iot_reconnect_jitter_ticks = (time_ticks_5ms ^ ADC_Thumb) & 0xFFU;
            iot_fsm_state = IOT_STATE_QUERY_WIFI;
        }
        display_changed = TRUE;
    }

    if (iot_ntfy_state != NTFY_IDLE)
    {
        if (strstr(line, IOT_NTFY_LINK_ID ",CONNECT") != NULL ||
            strstr(line, "ALREADY CONNECTED") != NULL)
        {
            iot_ntfy_got_connect = TRUE;
        }
        if (strcmp(line, "SEND OK") == 0)
        {
            iot_ntfy_got_send_ok = TRUE;
        }
        if (strcmp(line, "ERROR") == 0 || strcmp(line, "SEND FAIL") == 0 ||
            ((iot_ntfy_state == NTFY_CONNECT_WAIT || iot_ntfy_state == NTFY_PROMPT_WAIT) &&
             strstr(line, IOT_NTFY_LINK_ID ",CLOSED") != NULL))
        {
            iot_ntfy_got_error = TRUE;
        }
    }

    if (iot_tel_state != TEL_TX_IDLE)
    {
        if (strcmp(line, "SEND OK") == 0)
        {
            iot_tel_got_send_ok = TRUE;
        }
        else if (strcmp(line, "ERROR") == 0 || strcmp(line, "SEND FAIL") == 0)
        {
            iot_tel_got_error = TRUE;
        }
    }

    // Track home AP scan responses during IOT_STATE_WAIT_SCAN
    if (iot_fsm_state == IOT_STATE_WAIT_SCAN)
    {
        if (strstr(line, "+CWLAP:") != NULL && strstr(line, IOT_HOME_SSID) != NULL)
        {
            iot_home_ap_found = TRUE;
        }
        if (strcmp(line, "OK") == 0 || strcmp(line, "ERROR") == 0)
        {
            iot_scan_complete = TRUE;
        }
    }

    // Detect AT+CWJAP failure (+CWJAP:<err> without quote, or FAIL)
    if (iot_fsm_state == IOT_STATE_WAIT_HOME || iot_fsm_state == IOT_STATE_WAIT_SCHOOL)
    {
        if (strstr(line, "FAIL") != NULL ||
            (strstr(line, "+CWJAP:") != NULL && strstr(line, "+CWJAP:\"") == NULL))
        {
            iot_join_failed = TRUE;
        }
    }

    // Parse SSID from +CWJAP:"<ssid>"
    match = strstr(line, "+CWJAP:\"");
    if (match != NULL)
    {
        Center_String_10(iot_ssid, match + 8, IOT_SSID_MAX_LEN);
        display_changed = TRUE;
    }

    // Parse IPv4 address strictly from +CIFSR:STAIP,"<ip>"
    // Do NOT fall back to APIP,"192.168.4.1" and NEVER assert IOT_LINK_CPU on 0.0.0.0.
    match = strstr(line, "STAIP,\"");
    if (match != NULL)
    {
        const char *ip_start = match + 7;
        unsigned char ip_i = 0;
        while (ip_start[ip_i] != '\0' && ip_start[ip_i] != '"' && ip_i < (IOT_IP_MAX_LEN - 1))
        {
            iot_ip_raw[ip_i] = ip_start[ip_i];
            ip_i++;
        }
        iot_ip_raw[ip_i] = '\0';

        if (strncmp(ip_start, "0.0.0.0", 7) == 0)
        {
            P3OUT &= ~IOT_LINK_CPU;
            iot_ntfy_pending = FALSE;
            iot_ntfy_state = NTFY_IDLE;
            strcpy(iot_ip_line1, "  NO IP   ");
            strcpy(iot_ip_line2, "SW1: RETRY");
            display_changed = TRUE;
        }
        else if (ip_i >= 7)
        {
            Parse_IPv4_Two_Lines(ip_start);
            P3OUT |= IOT_LINK_CPU;
            iot_wifi_associated = TRUE;
            iot_dhcp_polls = 0;
            Display_Trigger_Backlight();
            if (IOT_NTFY_ENABLED && strcmp(iot_ip_raw, iot_last_notified_ip) != 0)
            {
                iot_ntfy_pending = TRUE;
                iot_ntfy_retries = 0;
                iot_ntfy_state = NTFY_IDLE;
            }
        }
    }

    // Parse any ^1234<Dir><4digits> or ^C calibration command in the line
    if (strchr(line, IOT_CMD_PREFIX) != NULL)
    {
        const char *c = strchr(line, IOT_CMD_PREFIX);
        if (c[1] == 'C' || c[1] == 'c')
        {
            IoT_Clear_Queue();
            Start_Master_Autonomous_Calibration(SERIAL_PORT_UCA0);
        }
        else
        {
            IoT_Parse_And_Enqueue_Commands(line);
        }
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
static void Serial_Print_Hex_Byte(unsigned char val)
{
    static const char hex_chars[] = "0123456789ABCDEF";
    char buf[3];
    buf[0] = hex_chars[(val >> 4) & 0x0F];
    buf[1] = hex_chars[val & 0x0F];
    buf[2] = '\0';
    Serial_Puts(SERIAL_PORT_UCA1, buf);
}

static void Serial_Print_Hex_Word(unsigned int val)
{
    Serial_Print_Hex_Byte((unsigned char)(val >> 8));
    Serial_Print_Hex_Byte((unsigned char)(val & 0xFF));
}

static void Serial_Print_Tag_Hex8(const char *tag, unsigned char val)
{
    Serial_Puts(SERIAL_PORT_UCA1, tag);
    Serial_Print_Hex_Byte(val);
}

static void Serial_Print_Tag_Hex16(const char *tag, unsigned int val)
{
    Serial_Puts(SERIAL_PORT_UCA1, tag);
    Serial_Print_Hex_Word(val);
}

static void Process_UCA1_Command(const char *cmd)
{
    char u1;
    if (cmd[0] != IOT_CMD_PREFIX)
    {
        return;
    }
    u1 = (cmd[1] >= 'a' && cmd[1] <= 'z') ? (char)(cmd[1] - ('a' - 'A')) : cmd[1];

    if (u1 == IOT_CMD_PREFIX)
    {
        Serial_Puts(SERIAL_PORT_UCA1, "I'm here\r\n");
    }
    else if (u1 == 'F')
    {
        Set_UCA0_Baud(BAUD_INDEX_115200);
        Serial_Puts(SERIAL_PORT_UCA1, "115,200\r\n");
        display_changed = TRUE;
    }
    else if (u1 == 'S')
    {
        Set_UCA0_Baud(BAUD_INDEX_9600);
        Serial_Puts(SERIAL_PORT_UCA1, "9,600\r\n");
        display_changed = TRUE;
    }
    else if (u1 == 'R')
    {
        // Hardware power-cycle the LT1935 booster rail to reset all I2C slave ICs
        P2OUT &= ~DAC_ENB;
        __delay_cycles(1600000); // 200ms power-down
        P2OUT |= DAC_ENB;
        __delay_cycles(1600000); // 200ms power-stabilize
        Init_I2C_BitBang();
        Init_BNO055();
        Init_VL53L0X();
        Init_Flow_Sensor();
        Serial_Puts(SERIAL_PORT_UCA1, "I2C_REINIT_DONE\r\n");
        display_changed = TRUE;
    }
    else if (u1 == 'C')
    {
        Start_Master_Autonomous_Calibration(SERIAL_PORT_UCA1);
    }
    else if (u1 == 'D')
    {
        unsigned char sda_hi = 0, scl_hi = 0;

        I2C_Get_Pin_States(&sda_hi, &scl_hi);
        if (sda_hi && scl_hi)
        {
            if (!bno055_present) Init_BNO055();
            if (!vl53l0x_present) Init_VL53L0X();
        }
        if (bno055_present)
        {
            BNO055_Read_Motion_Telemetry(0, 0);
        }
        if (vl53l0x_present)
        {
            VL53L0X_Read_Distance_mm();
        }
        I2C_Get_Pin_States(&sda_hi, &scl_hi);

        Serial_Print_Tag_Hex8("DIAG SDA:", sda_hi);
        Serial_Print_Tag_Hex8(" SCL:", scl_hi);
        Serial_Print_Tag_Hex8("\r\nIMU P:", bno055_present);
        Serial_Print_Tag_Hex8(" A:", bno055_active_addr);
        Serial_Print_Tag_Hex8(" ID:", bno055_chip_id);
        Serial_Print_Tag_Hex8(" M:", bno055_opr_mode);
        Serial_Print_Tag_Hex16(" H:", (unsigned int)bno055_current_heading);
        Serial_Print_Tag_Hex16(" Y:", (unsigned int)bno055_current_yaw_rate);
        Serial_Print_Tag_Hex8("\r\nTOF P:", vl53l0x_present);
        Serial_Print_Tag_Hex8(" ID:", vl53l0x_model_id);
        Serial_Print_Tag_Hex16(" D:", vl53l0x_last_distance_mm);
        Serial_Print_Tag_Hex8(" S:", vl53l0x_range_status);
        Serial_Print_Tag_Hex8("\r\nFLW P:", flow_sensor_present);
        Serial_Print_Tag_Hex16(" DX:", (unsigned int)flow_delta_x);
        Serial_Print_Tag_Hex16(" DY:", (unsigned int)flow_delta_y);
        Serial_Print_Tag_Hex16(" AX:", (unsigned int)flow_accum_x);
        Serial_Print_Tag_Hex16(" AY:", (unsigned int)flow_accum_y);
        Serial_Print_Tag_Hex8(" FL:", flow_health_flags);
        Serial_Print_Tag_Hex8(" SQ:", flow_squal);
        Serial_Print_Tag_Hex16(" SH:", flow_shutter);
        Serial_Puts(SERIAL_PORT_UCA1, "\r\nLCD: [");
        Serial_Puts(SERIAL_PORT_UCA1, display_line[0]);
        Serial_Puts(SERIAL_PORT_UCA1, "|");
        Serial_Puts(SERIAL_PORT_UCA1, display_line[1]);
        Serial_Puts(SERIAL_PORT_UCA1, "|");
        Serial_Puts(SERIAL_PORT_UCA1, display_line[2]);
        Serial_Puts(SERIAL_PORT_UCA1, "|");
        Serial_Puts(SERIAL_PORT_UCA1, display_line[3]);
        Serial_Puts(SERIAL_PORT_UCA1, "]\r\n");
    }
    else if (cmd[1] == '?')
    {
        char tel[P10_TEL_BUF_SIZE];
        IoT_Format_Telemetry_Line(tel, sizeof(tel));
        Serial_Puts(SERIAL_PORT_UCA1, tel);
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
            if (byte == ' ' && uca0_line_len == 0)
            {
                continue;
            }
            if (byte == '>' && uca0_line_len == 0)
            {
                if (iot_ntfy_state == NTFY_PROMPT_WAIT) iot_ntfy_got_prompt = TRUE;
                if (iot_tel_state  == TEL_TX_PROMPT_WAIT) iot_tel_got_prompt = TRUE;
                continue;
            }
            if (uca0_line_len < (IOT_LINE_BUF_SIZE - 1))
            {
                uca0_line_buf[uca0_line_len++] = (char)byte;
                uca0_line_buf[uca0_line_len] = '\0';

                // Check immediately if a full 10-char ^1234Xdddd command
                // or 6-char ^1234S / ^1234C arrived without a trailing newline
                if (uca0_line_len >= 6 && strchr(uca0_line_buf, IOT_CMD_PREFIX) != NULL)
                {
                    const char *caret = strchr(uca0_line_buf, IOT_CMD_PREFIX);
                    unsigned int c_len = (unsigned int)strlen(caret);
                    if ((c_len >= 10 || (c_len >= 6 && (caret[5] == 'S' || caret[5] == 's' || caret[5] == 'C' || caret[5] == 'c'))) &&
                        strncmp(caret + 1, IOT_CMD_PIN, IOT_CMD_PIN_LEN) == 0)
                    {
                        IoT_Parse_Link_From_Line(uca0_line_buf);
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
    iot_home_ap_found   = FALSE;
    iot_scan_complete   = FALSE;
    iot_join_failed     = FALSE;
    iot_wifi_associated = FALSE;
    iot_dhcp_polls      = 0;
    iot_reconnect_jitter_ticks = 0;
    iot_ip_raw[0]           = '\0';
    iot_last_notified_ip[0] = '\0';
    iot_ntfy_pending        = FALSE;
    iot_ntfy_state          = NTFY_IDLE;
    iot_ntfy_timer          = 0;
    iot_ntfy_retries        = 0;
    iot_ntfy_got_connect    = FALSE;
    iot_ntfy_got_prompt     = FALSE;
    iot_ntfy_got_error      = FALSE;
    iot_ntfy_got_send_ok    = FALSE;
    iot_active_link_id      = IOT_LINK_NONE;
    iot_tel_state           = TEL_TX_IDLE;
    iot_tel_pending         = FALSE;
    iot_tel_got_prompt      = FALSE;
    iot_tel_got_error       = FALSE;
    iot_tel_got_send_ok     = FALSE;
    iot_tel_timer           = 0;
    iot_stuck_flag          = FALSE;
    iot_speed_tier          = SPEED_TIER_MED;
    iot_arcade_thr          = 0;
    iot_arcade_steer        = 0;
    iot_arcade_prev_thr     = 0;
    iot_arcade_prev_steer   = 0;
    iot_idle_tel_div        = 0;
    iot_imu_miss_count      = 0;
    iot_tof_close_hits      = 0;

    p10_phase               = P10_PHASE_WIFI_BOOT;
    p10_arrived_pad         = RESET_STATE;
    p10_course_secs         = RESET_STATE;
    p10_timer_running       = FALSE;
    p10_sec_tick_accum      = RESET_STATE;
    iot_tof_guard_enabled   = TRUE;
    strcpy(p10_last_cmd_5, "     ");
    P10_BL_Init();

    strcpy(iot_active_cmd_str, "  READY   ");
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Apply_IoT_Motion
//------------------------------------------------------------------------------
static void Apply_IoT_Motion(char dir, int heading, int yaw_rate, unsigned char imu_ok)
{
    if (dir == 'G')
    {
        if (iot_arcade_thr != 0 && iot_arcade_steer == 0 && imu_ok)
        {
            Cal_Drive_Arcade_Locked(iot_speed_tier, iot_arcade_thr,
                                    iot_lock_heading_deg, heading, yaw_rate);
        }
        else
        {
            Cal_Drive_Arcade(iot_speed_tier, iot_arcade_thr, iot_arcade_steer);
        }
        return;
    }

    if (dir == 'F' || dir == 'D' || dir == 'B')
    {
        unsigned char is_fwd = (dir == 'B') ? FALSE : TRUE;
        if (imu_ok)
        {
            Cal_Drive_Straight_Locked(iot_speed_tier, iot_lock_heading_deg,
                                      heading, yaw_rate, is_fwd);
        }
        else
        {
            Cal_Drive_Straight_OpenLoop(iot_speed_tier, is_fwd);
        }
        return;
    }

    if (dir == 'R' || dir == 'L')
    {
        unsigned int tl = 0;
        unsigned int tr = 0;
        unsigned int pl;
        unsigned int pr;
        Cal_Get_Tier_Trim(iot_speed_tier, &tl, &tr);
        pl = (PWM_FULL > tl) ? (PWM_FULL - tl) : PWM_DRIVE_LEFT;
        pr = (PWM_FULL > tr) ? (PWM_FULL - tr) : PWM_DRIVE_RIGHT;
        if (dir == 'R')
        {
            Spin_Clockwise(pl, pr);
        }
        else
        {
            Spin_Counterclockwise(pl, pr);
        }
        return;
    }

    All_Motors_Off();
}

//------------------------------------------------------------------------------
// Function: Start_Next_Queued_Command
//------------------------------------------------------------------------------
static void Start_Next_Queued_Command(void)
{
    int h = 0;
    int yr = 0;
    IoT_Motion_Cmd_t *cmd = &iot_cmd_queue[iot_cmd_tail];
    iot_cmd_tail = (unsigned char)((iot_cmd_tail + 1U) & (IOT_CMD_QUEUE_SIZE - 1U));
    iot_cmd_queue_count--;

    iot_active_dir         = cmd->direction;
    iot_active_raw_val     = cmd->raw_value;
    iot_cmd_ticks_left     = cmd->duration_ticks;
    iot_arcade_thr         = cmd->thr_step;
    iot_arcade_steer       = cmd->steer_step;
    iot_arcade_prev_thr    = cmd->thr_step;
    iot_arcade_prev_steer  = cmd->steer_step;
    iot_speed_tier         = (Cal_Speed_Tier_t)cmd->speed_tier;
    iot_imu_turn_active    = FALSE;
    iot_imu_miss_count     = 0;
    iot_turn_elapsed_ticks = 0;
    iot_imu_poll_div       = 0;
    iot_flow_poll_div      = 0;
    iot_tof_poll_div       = 0;
    iot_tel_stream_div     = 0;
    iot_linear_run_ticks   = 0;
    iot_tof_close_hits     = 0;
    iot_stuck_flag         = FALSE;
    iot_dist_counts        = 0;
    iot_dist_target_counts = (iot_active_dir == 'D') ? Cal_Flow_Target_Cm((int)iot_active_raw_val) : 0L;
    strcpy(iot_active_cmd_str, cmd->display_text);
    P10_Set_Last_Cmd_5(cmd->direction, &cmd->display_text[4]);

    // Clear residual flow counts and stall counters before starting leg
    if (flow_sensor_present)
    {
        Flow_Update_Odometry();
    }

    if (!bno055_present && bat_voltage_hundredths >= BAT_MIN_ENABLE_HUNDREDTHS)
    {
        Init_BNO055();
    }

    if (bno055_present && BNO055_Read_Motion_Telemetry(&h, &yr))
    {
        iot_cached_heading = h;
        iot_cached_yaw = yr;
        iot_lock_heading_deg = h;
        if (iot_odom_prev_hdg < 0)
        {
            iot_odom_prev_hdg = h;
        }
        Cal_Reset_Straight_PID(h);
        if ((iot_active_dir == 'R' || iot_active_dir == 'L') &&
            iot_active_raw_val > IOT_SECONDS_MAX_THRESHOLD &&
            iot_active_raw_val <= 360U)
        {
            int delta = (iot_active_dir == 'R') ?
                        (int)iot_active_raw_val : -(int)iot_active_raw_val;
            iot_imu_turn_active = TRUE;
            Cal_Turn_Start_Tier(&iot_turn_sess, h, delta, FALSE, 900U, iot_speed_tier);

            if (iot_cmd_ticks_left < 1000U)
            {
                iot_cmd_ticks_left = 1000U;
            }
        }
    }

    if (iot_imu_turn_active)
    {
        Cal_Turn_Step(&iot_turn_sess, h, yr, 0);
    }
    else
    {
        Set_DAC_Target(Cal_Get_Speed_DAC(iot_speed_tier));
        Apply_IoT_Motion(iot_active_dir, h, yr, bno055_present);
    }

    Ensure_LCD_4Line();
    Display_Trigger_Backlight();
    iot_fsm_state = IOT_STATE_EXECUTING_CMD;
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Helper: Build ntfy.sh HTTP POST header & body without sprintf or '/' / '%'
//------------------------------------------------------------------------------
static unsigned int Build_Ntfy_Http_Request(void)
{
    unsigned int vbat = Get_Battery_Voltage_Atomic();
    unsigned char b_idx = 0;
    unsigned char s_i = 0;
    unsigned char h_len = 0;
    char num_buf[8];
    unsigned char n_len;

    while (s_i < IOT_SSID_MAX_LEN && iot_ssid[s_i] != '\0')
    {
        if (iot_ssid[s_i] != ' ')
        {
            iot_ntfy_body[b_idx++] = iot_ssid[s_i];
        }
        else if (b_idx > 0 && s_i + 1 < IOT_SSID_MAX_LEN && iot_ssid[s_i + 1] != ' ')
        {
            iot_ntfy_body[b_idx++] = ' ';
        }
        s_i++;
    }
    if (b_idx == 0)
    {
        strcpy(iot_ntfy_body, "wifi");
        b_idx = 4;
    }
    iot_ntfy_body[b_idx++] = ' ';
    s_i = 0;
    while (iot_ip_raw[s_i] != '\0' && b_idx < (sizeof(iot_ntfy_body) - 16))
    {
        iot_ntfy_body[b_idx++] = iot_ip_raw[s_i++];
    }
    strcpy(&iot_ntfy_body[b_idx], ":" IOT_SERVER_PORT " V:");
    b_idx += (unsigned char)strlen(":" IOT_SERVER_PORT " V:");

    HEXtoBCD((int)vbat);
    iot_ntfy_body[b_idx++] = hundreds;
    iot_ntfy_body[b_idx++] = '.';
    iot_ntfy_body[b_idx++] = tens;
    iot_ntfy_body[b_idx++] = ones;
    iot_ntfy_body[b_idx++] = 'V';
    iot_ntfy_body[b_idx++] = '\n';
    iot_ntfy_body[b_idx]   = '\0';

    n_len = Format_Int_Dec(num_buf, (int)b_idx);
    strcpy(iot_ntfy_hdr,
           "POST /" IOT_NTFY_TOPIC " HTTP/1.1\r\n"
           "Host: " IOT_NTFY_HOST "\r\n"
           "Connection: close\r\n"
           "Content-Length: ");
    h_len = (unsigned char)strlen(iot_ntfy_hdr);
    for (s_i = 0; s_i < n_len; s_i++)
    {
        iot_ntfy_hdr[h_len++] = num_buf[s_i];
    }
    strcpy(&iot_ntfy_hdr[h_len], "\r\n\r\n");
    h_len += 4;
    return (unsigned int)h_len + (unsigned int)b_idx;
}

//------------------------------------------------------------------------------
// Helper: Non-Blocking ntfy.sh Push Stepper inside IOT_STATE_READY
//------------------------------------------------------------------------------
static void Run_Ntfy_Push_Step(unsigned int elapsed)
{
    if (!IOT_NTFY_ENABLED || !iot_ntfy_pending)
    {
        return;
    }

    iot_ntfy_timer += elapsed;

    switch (iot_ntfy_state)
    {
        case NTFY_IDLE:
            iot_ntfy_got_connect = FALSE;
            iot_ntfy_got_prompt  = FALSE;
            iot_ntfy_got_error   = FALSE;
            iot_ntfy_got_send_ok = FALSE;
            iot_ntfy_timer       = 0;
            iot_ntfy_state       = NTFY_CONNECT_WAIT;
            Serial_Puts(SERIAL_PORT_UCA0,
                        "AT+CIPSTART=" IOT_NTFY_LINK_ID ",\"TCP\",\"" IOT_NTFY_HOST "\"," IOT_NTFY_PORT "\r\n");
            break;

        case NTFY_CONNECT_WAIT:
            if (iot_ntfy_got_connect)
            {
                unsigned int total_len = Build_Ntfy_Http_Request();
                char len_buf[8];
                Format_Int_Dec(len_buf, (int)total_len);
                iot_ntfy_got_prompt = FALSE;
                iot_ntfy_got_error  = FALSE;
                iot_ntfy_timer      = 0;
                iot_ntfy_state      = NTFY_PROMPT_WAIT;
                Serial_Puts(SERIAL_PORT_UCA0, "AT+CIPSEND=" IOT_NTFY_LINK_ID ",");
                Serial_Puts(SERIAL_PORT_UCA0, len_buf);
                Serial_Puts(SERIAL_PORT_UCA0, "\r\n");
            }
            else if (iot_ntfy_got_error || iot_ntfy_timer >= 600)
            {
                Serial_Puts(SERIAL_PORT_UCA0, "AT+CIPCLOSE=" IOT_NTFY_LINK_ID "\r\n");
                iot_ntfy_state = NTFY_IDLE;
                if (++iot_ntfy_retries > IOT_NTFY_MAX_RETRIES)
                {
                    iot_ntfy_pending = FALSE;
                }
            }
            break;

        case NTFY_PROMPT_WAIT:
            if (iot_ntfy_got_error)
            {
                Serial_Puts(SERIAL_PORT_UCA0, "AT+CIPCLOSE=" IOT_NTFY_LINK_ID "\r\n");
                iot_ntfy_state = NTFY_IDLE;
                if (++iot_ntfy_retries > IOT_NTFY_MAX_RETRIES)
                {
                    iot_ntfy_pending = FALSE;
                }
            }
            else if (iot_ntfy_got_prompt || iot_ntfy_timer >= 60)
            {
                iot_ntfy_timer = 0;
                iot_ntfy_state = NTFY_SEND_HDR;
                Serial_Puts(SERIAL_PORT_UCA0, iot_ntfy_hdr);
            }
            break;

        case NTFY_SEND_HDR:
            if (iot_ntfy_timer >= 3)
            {
                iot_ntfy_timer = 0;
                iot_ntfy_state = NTFY_SEND_BODY;
                Serial_Puts(SERIAL_PORT_UCA0, iot_ntfy_body);
            }
            break;

        case NTFY_SEND_BODY:
            iot_ntfy_timer = 0;
            iot_ntfy_state = NTFY_DONE_WAIT;
            break;

        case NTFY_DONE_WAIT:
            if (iot_ntfy_got_send_ok || iot_ntfy_timer >= 200)
            {
                strcpy(iot_last_notified_ip, iot_ip_raw);
                iot_ntfy_pending = FALSE;
                iot_ntfy_state   = NTFY_IDLE;
                Serial_Puts(SERIAL_PORT_UCA0, "AT+CIPCLOSE=" IOT_NTFY_LINK_ID "\r\n");
            }
            else if (iot_ntfy_got_error)
            {
                Serial_Puts(SERIAL_PORT_UCA0, "AT+CIPCLOSE=" IOT_NTFY_LINK_ID "\r\n");
                iot_ntfy_state = NTFY_IDLE;
                if (++iot_ntfy_retries > IOT_NTFY_MAX_RETRIES)
                {
                    iot_ntfy_pending = FALSE;
                }
            }
            break;

        default:
            iot_ntfy_state = NTFY_IDLE;
            break;
    }
}

//------------------------------------------------------------------------------
// Helper: Non-Blocking TCP #TEL Response Stepper (Interlocked with ntfy.sh)
//------------------------------------------------------------------------------
static void Run_Tel_Tx_Step(unsigned int elapsed)
{
    if (iot_ntfy_state != NTFY_IDLE || iot_active_link_id > 3U || !(P3OUT & IOT_LINK_CPU))
    {
        if (iot_tel_state != TEL_TX_IDLE)
        {
            iot_tel_state = TEL_TX_IDLE;
        }
        return;
    }

    iot_tel_timer += elapsed;

    switch (iot_tel_state)
    {
        case TEL_TX_IDLE:
            if (iot_tel_pending && iot_fsm_state >= IOT_STATE_READY)
            {
                char len_buf[8];
                char link_ch[2];
                iot_tel_pending     = FALSE;
                iot_tel_got_prompt  = FALSE;
                iot_tel_got_error   = FALSE;
                iot_tel_got_send_ok = FALSE;
                iot_tel_timer       = 0;
                iot_tel_len = IoT_Format_Telemetry_Line(iot_tel_buf, sizeof(iot_tel_buf));
                if (iot_tel_len == 0)
                {
                    return;
                }
                if (iot_tel_retries == 0U)
                {
                    iot_tel_retries = 1U;
                }
                Format_Int_Dec(len_buf, (int)iot_tel_len);
                link_ch[0] = (char)('0' + iot_active_link_id);
                link_ch[1] = '\0';
                iot_tel_state = TEL_TX_PROMPT_WAIT;
                Serial_Puts(SERIAL_PORT_UCA0, "AT+CIPSEND=");
                Serial_Puts(SERIAL_PORT_UCA0, link_ch);
                Serial_Puts(SERIAL_PORT_UCA0, ",");
                Serial_Puts(SERIAL_PORT_UCA0, len_buf);
                Serial_Puts(SERIAL_PORT_UCA0, "\r\n");
            }
            break;

        case TEL_TX_PROMPT_WAIT:
            if (iot_tel_got_error || iot_tel_timer >= 40U)
            {
                if (iot_tel_retries > 0U)
                {
                    iot_tel_retries--;
                    iot_tel_pending = TRUE;
                }
                iot_tel_state = TEL_TX_IDLE;
            }
            else if (iot_tel_got_prompt)
            {
                iot_tel_timer = 0;
                iot_tel_state = TEL_TX_WAIT_OK;
                Serial_Puts(SERIAL_PORT_UCA0, iot_tel_buf);
            }
            break;

        case TEL_TX_WAIT_OK:
            if (iot_tel_got_send_ok || iot_tel_got_error || iot_tel_timer >= 60U)
            {
                iot_tel_retries = 0U;
                iot_tel_state = TEL_TX_IDLE;
            }
            break;

        default:
            iot_tel_state = TEL_TX_IDLE;
            break;
    }
}

//------------------------------------------------------------------------------
// Function: Run_Project_9
// Description: Non-blocking executive for ESP32 initialization, 100 Hz RC motion
//              control, 50 Hz Optical Flow odometry + stuck guard, and #TEL TX.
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

    // 0. Advance 1-Hz Project 10 course clock and keep demo backlight alive
    if (p10_timer_running)
    {
        p10_sec_tick_accum += elapsed;
        while (p10_sec_tick_accum >= TICKS_PER_SECOND)
        {
            p10_sec_tick_accum -= TICKS_PER_SECOND;
            if (p10_course_secs < P10_MAX_COURSE_SECS)
            {
                p10_course_secs++;
            }
            display_changed = TRUE;
        }
    }

    if ((p10_phase >= P10_PHASE_IOT_ACTIVE || p10_arrived_pad != RESET_STATE || P10_BL_Is_Active()) &&
        backlight_timer_ticks < P10_BACKLIGHT_LOW_TICKS)
    {
        Display_Trigger_Backlight();
    }

    // 0b. Project 10 autonomous black-line mode owns motors when active
    if (P10_BL_Is_Active())
    {
        if (iot_fsm_state == IOT_STATE_EXECUTING_CMD)
        {
            iot_active_dir = 'S';
            iot_imu_turn_active = FALSE;
            iot_imu_miss_count = 0;
            iot_turn_elapsed_ticks = 0;
            iot_cmd_ticks_left = 0;
            iot_fsm_state = IOT_STATE_READY;
        }
        P10_BL_Tick(elapsed);
        if (!P10_BL_Is_Active() && p10_phase == P10_PHASE_BL_ACTIVE)
        {
            p10_phase = P10_PHASE_IOT_ACTIVE;
        }
        iot_tel_stream_div += elapsed;
        if (iot_tel_stream_div >= P10_BL_TEL_PERIOD_TICKS)
        {
            iot_tel_stream_div = 0;
            if (iot_tel_state == TEL_TX_IDLE)
            {
                iot_tel_pending = TRUE;
            }
        }
        Run_Tel_Tx_Step(elapsed);
        return;
    }

    // 1. Check if we are currently executing a queued motion command
    if (iot_fsm_state == IOT_STATE_EXECUTING_CMD)
    {
        unsigned char cmd_done = FALSE;

        // If an autonomous mode took over motor ownership, pause Wi-Fi motion cleanly
        if (Is_Calibration_Active())
        {
            iot_active_dir = 'S';
            iot_imu_turn_active = FALSE;
            iot_imu_miss_count = 0;
            iot_turn_elapsed_ticks = 0;
            iot_cmd_ticks_left = 0;
            iot_fsm_state = IOT_STATE_READY;
        }
        else
        {
            unsigned char linear_move = (iot_active_dir == 'F' || iot_active_dir == 'B' ||
                                         iot_active_dir == 'D' ||
                                         (iot_active_dir == 'G' && iot_arcade_thr != 0 &&
                                          iot_arcade_steer >= -1 && iot_arcade_steer <= 1))
                                        ? TRUE : FALSE;
            unsigned char pure_spin = (iot_imu_turn_active ||
                                       iot_active_dir == 'R' || iot_active_dir == 'L' ||
                                       (iot_active_dir == 'G' && iot_arcade_thr == 0 &&
                                        iot_arcade_steer != 0))
                                      ? TRUE : FALSE;

            iot_imu_poll_div   += elapsed;
            iot_flow_poll_div  += elapsed;
            iot_tof_poll_div   += elapsed;
            iot_tel_stream_div += elapsed;
            if (linear_move) iot_linear_run_ticks += elapsed;

            // 100 Hz (10ms = 2 ticks) BNO055 pacing with transient-miss tolerance
            if (bno055_present && iot_imu_poll_div >= 2U)
            {
                int h = 0, yr = 0;
                iot_imu_poll_div = 0;
                if (BNO055_Read_Motion_Telemetry(&h, &yr))
                {
                    iot_cached_heading = h;
                    iot_cached_yaw = yr;
                    iot_imu_miss_count = 0;
                }
                else if (iot_imu_miss_count < 20U)
                {
                    iot_imu_miss_count++;
                }
            }

            // 50 Hz (20ms = 4 ticks) Optical Flow odometry + linear stuck guard
            if (flow_sensor_present && iot_flow_poll_div >= 4U)
            {
                iot_flow_poll_div = 0;
                if (IoT_Update_Flow_Odometry(iot_cached_heading, linear_move, !pure_spin))
                {
                    cmd_done = TRUE;
                    iot_cmd_ticks_left = 0;
                }
            }

            // ~33 Hz (30ms = 6 ticks) non-blocking ToF obstacle poll & calibrated collision guard
            if (vl53l0x_present && iot_tof_poll_div >= IOT_TOF_POLL_TICKS_ACT)
            {
                unsigned char fresh_tof = FALSE;
                unsigned char driving_fwd = (iot_active_dir == 'F' || iot_active_dir == 'D' ||
                                             (iot_active_dir == 'G' && iot_arcade_thr > 0))
                                            ? TRUE : FALSE;
                int cal_tof_mm;
                unsigned int stop_thresh_mm = P10_Get_Tof_Stop_Mm();
                iot_tof_poll_div = 0;
                VL53L0X_Poll_Distance_mm(&fresh_tof);
                cal_tof_mm = (int)vl53l0x_last_distance_mm + car_cal.tof_offset_mm;
                if (iot_tof_guard_enabled && !P10_BL_Is_Active() &&
                    driving_fwd && vl53l0x_present &&
                    vl53l0x_range_status == VL53L0X_RANGE_VALID &&
                    vl53l0x_last_distance_mm > 0U && cal_tof_mm <= (int)stop_thresh_mm)
                {
                    if (fresh_tof && ++iot_tof_close_hits >= 2U)
                    {
                        iot_tof_close_hits = 0;
                        IoT_Clear_Queue();
                        iot_active_dir = 'S';
                        iot_imu_turn_active = FALSE;
                        iot_cmd_ticks_left = 0;
                        All_Motors_Off();
                        Set_DAC_Target(DAC_BRAKE_VALUE);
                        iot_stuck_flag = TRUE;
                        strcpy(iot_active_cmd_str, " TOF STOP ");
                        iot_hold_ticks_left = IOT_CMD_DISPLAY_HOLD_TICKS;
                        iot_state_ticks = 0;
                        iot_fsm_state = IOT_STATE_READY;
                        iot_tel_pending = TRUE;
                        Display_Trigger_Backlight();
                        display_changed = TRUE;
                        Run_Tel_Tx_Step(elapsed);
                        return;
                    }
                }
                else if (fresh_tof || !driving_fwd)
                {
                    iot_tof_close_hits = 0;
                }
            }

            // Live TCP telemetry stream while moving (250ms in Arcade 'G' to avoid AT RX contention)
            if (iot_tel_stream_div >= ((iot_active_dir == 'G') ? IOT_TEL_ARCADE_TICKS : IOT_TEL_RC_TICKS))
            {
                iot_tel_stream_div = 0;
                if (iot_tel_state == TEL_TX_IDLE)
                {
                    iot_tel_pending = TRUE;
                }
            }

            if (!cmd_done && iot_imu_turn_active)
            {
                iot_turn_elapsed_ticks += elapsed;
                if (bno055_present && iot_imu_miss_count < 10U)
                {
                    cmd_done = Cal_Turn_Step(&iot_turn_sess, iot_cached_heading,
                                             iot_cached_yaw, elapsed);
                }
                else
                {
                    iot_imu_turn_active = FALSE;
                    if (iot_cmd_ticks_left > IOT_TURN_90_TICKS)
                    {
                        iot_cmd_ticks_left = IOT_TURN_90_TICKS;
                    }
                }
            }

            if (!cmd_done && iot_active_dir == 'D' && iot_dist_target_counts > 0L)
            {
                if (iot_dist_counts >= iot_dist_target_counts)
                {
                    cmd_done = TRUE;
                }
            }

            if (!cmd_done && iot_cmd_ticks_left > elapsed)
            {
                iot_cmd_ticks_left -= elapsed;
                if (!iot_imu_turn_active)
                {
                    Apply_IoT_Motion(iot_active_dir, iot_cached_heading, iot_cached_yaw, bno055_present);
                }
            }
            else
            {
                iot_cmd_ticks_left = 0;
                iot_imu_turn_active = FALSE;
                iot_turn_elapsed_ticks = 0;

                if (iot_cmd_queue_count > 0)
                {
                    Start_Next_Queued_Command();
                }
                else
                {
                    iot_active_dir = 'S';
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    iot_hold_ticks_left = IOT_CMD_DISPLAY_HOLD_TICKS;
                    iot_state_ticks = 0;
                    iot_fsm_state = IOT_STATE_READY;
                    iot_idle_tel_div = 50U;
                    iot_tel_pending = TRUE;
                    Display_Trigger_Backlight();
                    display_changed = TRUE;
                }
            }

            Run_Tel_Tx_Step(elapsed);
            return;
        }
    }

    // 2. Keep live TCP telemetry pump active even while stationary / READY
    Run_Tel_Tx_Step(elapsed);
    if (iot_fsm_state == IOT_STATE_READY &&
        iot_active_link_id != IOT_LINK_NONE &&
        iot_tel_state == TEL_TX_IDLE &&
        !iot_tel_pending &&
        iot_cmd_queue_count == 0 &&
        !Is_Calibration_Active())
    {
        iot_idle_tel_div += elapsed;
        if (iot_idle_tel_div >= 100U)
        {
            IoT_Request_Telemetry();
        }
    }
    else
    {
        iot_idle_tel_div = 0;
    }

    // 2. If a new motion command was queued and no autonomous mode owns motors, start it
    if (iot_cmd_queue_count > 0 && (!Is_Calibration_Active() || Is_Calibration_Finished_Hold()))
    {
        if (Is_Calibration_Finished_Hold())
        {
            Stop_Calibration();
        }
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
            iot_fsm_state = IOT_STATE_SET_CWMODE;
            break;

        case IOT_STATE_SET_CWMODE:
            if (iot_state_ticks >= IOT_AT_STEP_TICKS)
            {
                // Force Station-only mode (CWMODE=1) to disable SoftAP 192.168.4.1
                Serial_Puts(SERIAL_PORT_UCA0, "AT+CWMODE=1\r\n");
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_QUERY_WIFI;
            }
            break;

        case IOT_STATE_QUERY_WIFI:
            if (P3OUT & IOT_LINK_CPU)
            {
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_SEND_CIPMUX;
            }
            else if (iot_state_ticks >= IOT_AT_STEP_TICKS)
            {
                iot_home_ap_found = FALSE;
                iot_scan_complete = FALSE;
                strcpy(iot_ip_line1, "SCANNING  ");
                strcpy(iot_ip_line2, "  WIFI... ");
                display_changed = TRUE;
                Serial_Puts(SERIAL_PORT_UCA0, "AT+CWLAP=\"" IOT_HOME_SSID "\"\r\n");
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_WAIT_SCAN;
            }
            break;

        case IOT_STATE_WAIT_SCAN:
            if (P3OUT & IOT_LINK_CPU)
            {
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_SEND_CIPMUX;
            }
            else if (iot_scan_complete || iot_state_ticks >= IOT_SCAN_TIMEOUT_TICKS)
            {
                iot_state_ticks = 0;
                iot_fsm_state = iot_home_ap_found ? IOT_STATE_JOIN_HOME : IOT_STATE_JOIN_SCHOOL;
            }
            break;

        case IOT_STATE_JOIN_HOME:
            if (P3OUT & IOT_LINK_CPU)
            {
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_SEND_CIPMUX;
            }
            else if (iot_state_ticks >= 40) // 200ms inter-command gap
            {
                P3OUT &= ~IOT_LINK_CPU;
                iot_join_failed = FALSE;
                Center_String_10(iot_ssid, IOT_HOME_SSID, IOT_SSID_MAX_LEN);
                strcpy(iot_ip_line1, "JOIN HOME ");
                strcpy(iot_ip_line2, "  WIFI... ");
                display_changed = TRUE;
                Serial_Puts(SERIAL_PORT_UCA0, "AT+CWJAP=\"" IOT_HOME_SSID "\",\"" IOT_HOME_PASS "\"\r\n");
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_WAIT_HOME;
            }
            break;

        case IOT_STATE_WAIT_HOME:
            if (P3OUT & IOT_LINK_CPU)
            {
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_SEND_CIPMUX;
            }
            else if (iot_join_failed || iot_state_ticks >= IOT_WIFI_JOIN_TIMEOUT_TICKS)
            {
                // Failed or timed out: fallback to School (ncsu)
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_JOIN_SCHOOL;
            }
            break;

        case IOT_STATE_JOIN_SCHOOL:
            if (P3OUT & IOT_LINK_CPU)
            {
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_SEND_CIPMUX;
            }
            else if (iot_state_ticks >= 40) // 200ms inter-command gap
            {
                P3OUT &= ~IOT_LINK_CPU;
                iot_join_failed = FALSE;
                Center_String_10(iot_ssid, IOT_SCHOOL_SSID, IOT_SSID_MAX_LEN);
                strcpy(iot_ip_line1, "JOIN NCSU ");
                strcpy(iot_ip_line2, "  WIFI... ");
                display_changed = TRUE;
                Serial_Puts(SERIAL_PORT_UCA0, "AT+CWJAP=\"" IOT_SCHOOL_SSID "\",\"\"\r\n");
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_WAIT_SCHOOL;
            }
            break;

        case IOT_STATE_WAIT_SCHOOL:
            if (P3OUT & IOT_LINK_CPU)
            {
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_SEND_CIPMUX;
            }
            else if ((iot_join_failed && iot_state_ticks >= 200) ||
                     iot_state_ticks >= IOT_WIFI_JOIN_TIMEOUT_TICKS)
            {
                iot_state_ticks = 0;
                iot_fsm_state = IOT_STATE_SEND_CIPMUX;
            }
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
            if (P3OUT & IOT_LINK_CPU)
            {
                if (iot_ntfy_pending && iot_tel_state == TEL_TX_IDLE)
                {
                    Run_Ntfy_Push_Step(elapsed);
                }
                else if (iot_active_link_id == IOT_LINK_NONE &&
                         iot_state_ticks >= IOT_PING_KEEPALIVE_TICKS &&
                         iot_ntfy_state == NTFY_IDLE && iot_tel_state == TEL_TX_IDLE)
                {
                    // Connected with valid IP: periodic keep-alive ping every 10s
                    iot_state_ticks = 0;
                    Serial_Puts(SERIAL_PORT_UCA0, "AT+PING=\"152.1.1.1\"\r\n");
                }
            }
            else
            {
                // Associated but still waiting on DHCP (0.0.0.0): poll AT+CIFSR every 2.0s before re-joining
                if (iot_wifi_associated && iot_dhcp_polls < IOT_DHCP_MAX_POLLS)
                {
                    if (iot_state_ticks >= IOT_DHCP_POLL_INTERVAL)
                    {
                        iot_state_ticks = 0;
                        iot_dhcp_polls++;
                        Serial_Puts(SERIAL_PORT_UCA0, "AT+CIFSR\r\n");
                    }
                }
                else if (iot_state_ticks >= (1200U + iot_reconnect_jitter_ticks))
                {
                    // Offline / DHCP exhausted: retry Wi-Fi scan & join with jittered backoff
                    iot_state_ticks = 0;
                    iot_dhcp_polls = 0;
                    iot_reconnect_jitter_ticks = (time_ticks_5ms ^ ADC_Thumb) & 0xFFU;
                    iot_fsm_state = IOT_STATE_QUERY_WIFI;
                }
            }
            break;

        default:
            break;
    }
}

//------------------------------------------------------------------------------
// Function: Project_9_Handle_SW1
// Description: Pressing SW1 in Band 0 advances BOOT -> "Waiting for input"
//              once associated, or triggers IP refresh / Wi-Fi reconnect.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void Project_9_Handle_SW1(void)
{
    Ensure_LCD_4Line();
    iot_hold_ticks_left = 0;
    iot_state_ticks = 0;
    if (P3OUT & IOT_LINK_CPU)
    {
        if (p10_phase == P10_PHASE_WIFI_BOOT)
        {
            p10_phase = P10_PHASE_WAITING_INPUT;
            display_changed = TRUE;
            return;
        }
        strcpy(iot_ip_line1, "REFRESHING");
        strcpy(iot_ip_line2, "  IP...   ");
        iot_fsm_state = IOT_STATE_SEND_CIPMUX;
    }
    else
    {
        strcpy(iot_ip_line1, "RECONNECT ");
        strcpy(iot_ip_line2, " WIFI...  ");
        iot_fsm_state = IOT_STATE_QUERY_WIFI;
    }
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Project_9_Handle_SW2
// Description: Pressing SW2 in Band 0 stops motors/BL and resets ESP32 module.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void Project_9_Handle_SW2(void)
{
    All_Motors_Off();
    P10_BL_Abort();
    Ensure_LCD_4Line();
    Init_Project_9_State();
}

//------------------------------------------------------------------------------
// Function: P10_Notify_IR_Calibrated
// Description: Transitions Band 0 from Wi-Fi boot screen to "Waiting for input"
//              after IR calibration finishes on Band 2.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void P10_Notify_IR_Calibrated(void)
{
    if (p10_phase == P10_PHASE_WIFI_BOOT)
    {
        p10_phase = P10_PHASE_WAITING_INPUT;
    }
    Display_Trigger_Backlight();
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: P10_Notify_BL_Complete
// Description: Freezes course seconds counter and displays Project 10 finish
//              banner ("BL Stop" / "That was" / "easy!! ;-)" / "Time: xxxs").
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void P10_Notify_BL_Complete(void)
{
    p10_timer_running = FALSE;
    p10_phase         = P10_PHASE_BL_COMPLETE;
    IoT_Request_Telemetry();
    Display_Trigger_Backlight();
    display_changed   = TRUE;
}

//------------------------------------------------------------------------------
// Function: Format_P10_Cmd_Secs_Line
// Description: Formats 5-char last command + 3-digit seconds ("F0002 042s")
//              into a 10-character LCD buffer without division or passcode.
// Inputs: dst  - 11-byte destination buffer
//         cmd5 - 5-character summary string
//         secs - Course time in seconds (0..999)
// Outputs: None
//------------------------------------------------------------------------------
static void Format_P10_Cmd_Secs_Line(char *dst, const char *cmd5, unsigned int secs)
{
    unsigned char i;
    HEXtoBCD((int)secs);
    for (i = 0; i < P10_CMD_SUMMARY_LEN; i++)
    {
        dst[i] = cmd5[i];
    }
    dst[COL_5] = BLANK_SPACE;
    dst[COL_6] = hundreds;
    dst[COL_7] = tens;
    dst[COL_8] = ones;
    dst[COL_9] = 's';
    dst[LAST_CHAR_INDEX] = NULL_CHAR;
}

//------------------------------------------------------------------------------
// Function: Format_P10_Time_Final_Line
// Description: Formats final completion clock ("Time: 142s") into 10 chars.
// Inputs: dst - 11-byte destination buffer, secs - Course time in seconds
// Outputs: None
//------------------------------------------------------------------------------
static void Format_P10_Time_Final_Line(char *dst, unsigned int secs)
{
    HEXtoBCD((int)secs);
    strcpy(dst, "Time: ");
    dst[COL_6] = hundreds;
    dst[COL_7] = tens;
    dst[COL_8] = ones;
    dst[COL_9] = 's';
    dst[LAST_CHAR_INDEX] = NULL_CHAR;
}

//------------------------------------------------------------------------------
// Function: Project9_Process_Display
// Description: Renders the required 4-line DOGS104 Project 10 screens across
//              Wi-Fi boot, Waiting for input, Remote IoT, Autonomous BL, and
//              BL Stop completion without ever exposing the command PIN.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void Project9_Process_Display(void)
{
    Ensure_LCD_4Line();

    switch (p10_phase)
    {
        case P10_PHASE_WAITING_INPUT:
            strcpy(display_line[LINE_1], " Waiting  ");
            strcpy(display_line[LINE_2], "for input ");
            strcpy(display_line[LINE_3], iot_ip_line1);
            strcpy(display_line[LINE_4], iot_ip_line2);
            break;

        case P10_PHASE_IOT_ACTIVE:
            if (p10_arrived_pad >= 1U && p10_arrived_pad <= P10_MAX_PAD_NUM)
            {
                strcpy(display_line[LINE_1], P10_PAD_TEMPLATE);
                display_line[LINE_1][COL_9] = (char)('0' + p10_arrived_pad);
            }
            else
            {
                strcpy(display_line[LINE_1], "          ");
            }
            strcpy(display_line[LINE_2], iot_ip_line1);
            strcpy(display_line[LINE_3], iot_ip_line2);
            Format_P10_Cmd_Secs_Line(display_line[LINE_4], p10_last_cmd_5, p10_course_secs);
            break;

        case P10_PHASE_BL_ACTIVE:
            strcpy(display_line[LINE_1], P10_BL_Get_Stage_Label());
            strcpy(display_line[LINE_2], iot_ip_line1);
            strcpy(display_line[LINE_3], iot_ip_line2);
            Format_P10_Cmd_Secs_Line(display_line[LINE_4], p10_last_cmd_5, p10_course_secs);
            break;

        case P10_PHASE_BL_COMPLETE:
            strcpy(display_line[LINE_1], " BL Stop  ");
            strcpy(display_line[LINE_2], " That was ");
            strcpy(display_line[LINE_3], "easy!! ;-)");
            Format_P10_Time_Final_Line(display_line[LINE_4], p10_course_secs);
            break;

        case P10_PHASE_WIFI_BOOT:
        default:
            strcpy(display_line[LINE_1], iot_ssid);
            strcpy(display_line[LINE_2], "IP Address");
            strcpy(display_line[LINE_3], iot_ip_line1);
            strcpy(display_line[LINE_4], iot_ip_line2);
            break;
    }
}
