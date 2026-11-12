//==============================================================================
// File Name: serial.h
// Description: Header file for dual-UART serial communication peripheral
//              (eUSCI_A0 on J9 IoT header and eUSCI_A1 on J14 USB Backchannel)
//              supporting ECE 306 Project 09 ESP32-WROOM IoT Communication:
//              - P3.7 IOT_EN active-low hardware reset sequencing
//              - UCA1 PC receive gate (blocks FRAM->PC TX until first PC RX byte)
//              - Transparent UCA1 <-> UCA0 passthrough with '^' FRAM command
//                interception (^^, ^F 115,200, ^S 9,600)
//              - Automatic ESP32 TCP Server initialization (AT+SYSSTORE=0,
//                AT+CIPMUX=1, AT+CIPSERVER=1,8080, AT+CWJAP?, AT+CIFSR)
//              - SSID and split IPv4 address parsing & centered 4-line display
//              - +IPD PIN-authenticated motion command queue (^1234F/B/R/Lxxxx)
//                supporting single and multi-command packets with lcd_BIG_mid()
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+ / TI CGT MSP430 v21.6+
//==============================================================================

#ifndef SERIAL_H_
#define SERIAL_H_

#include "msp430.h"

//------------------------------------------------------------------------------
// Hardware Port Identifiers
//------------------------------------------------------------------------------
#define SERIAL_PORT_UCA0            (0) // J9 Header (ESP32-WROOM IoT Module)
#define SERIAL_PORT_UCA1            (1) // J14 Header (eZ-FET USB Backchannel to PC)

//------------------------------------------------------------------------------
// Ring Buffer Dimensions (Must be power of two for single-cycle mask arithmetic)
//------------------------------------------------------------------------------
#define SERIAL_RING_SIZE            (128)
#define SERIAL_RING_MASK            (SERIAL_RING_SIZE - 1)

//------------------------------------------------------------------------------
// Baud Rate Indices & Prescalers for 8.0 MHz SMCLK (TI SLAU445 Table 22-5)
//------------------------------------------------------------------------------
#define BAUD_INDEX_115200           (0)
#define BAUD_INDEX_460800           (1)
#define BAUD_INDEX_9600             (2)
#define BAUD_INDEX_COUNT            (3)

// 115,200 Baud: N = 69.4444 -> BRW = 4, MCTLW = 0x5551 (UCOS16=1, UCF=5, UCS=0x55)
#define BAUD_115200_BRW             (4)
#define BAUD_115200_MCTLW           (0x5551)

// 460,800 Baud: N = 17.3611 -> BRW = 1, MCTLW = 0x4A11 (UCOS16=1, UCF=1, UCS=0x4A)
#define BAUD_460800_BRW             (1)
#define BAUD_460800_MCTLW           (0x4A11)

// 9,600 Baud: N = 833.3333 -> BRW = 52, MCTLW = 0x4911 (UCOS16=1, UCF=1, UCS=0x49)
#define BAUD_9600_BRW               (52)
#define BAUD_9600_MCTLW             (0x4911)

//------------------------------------------------------------------------------
// Project 09 IoT Configuration Constants
//------------------------------------------------------------------------------
#define IOT_CMD_PREFIX              ('^')
#define IOT_CMD_PIN                 "1234"
#define IOT_CMD_PIN_LEN             (4)
#define IOT_SERVER_PORT             "8181"

// Timing Constants (in 5ms TB0CCR0 ticks)
#define IOT_RESET_LOW_TICKS         (25)    // 25 * 5ms = 125ms (> 100ms min reset)
#define IOT_BOOT_WAIT_TICKS         (300)   // 300 * 5ms = 1.5s wait after IOT_EN high
#define IOT_AT_STEP_TICKS           (120)   // 120 * 5ms = 600ms between startup AT cmds
#define IOT_PING_INTERVAL_TICKS     (200)   // 200 * 5ms = 1.0s optional PC heartbeat
#define IOT_CMD_DISPLAY_HOLD_TICKS  (400)   // 400 * 5ms = 2.0s hold after motion completes

// Calibrated Maneuver Timing Constants (in 5ms ticks)
// Demo Step 65 requires: Forward 2s, Backward 1s, Right 90 deg, Left 45 deg
#define IOT_SECONDS_MAX_THRESHOLD   (20)    // Values <= 20 treated as seconds (e.g. 0002 = 2s)
#define IOT_TICKS_PER_SEC           (200)   // 200 * 5ms = 1.00s
#define IOT_TURN_90_DEG_VAL         (90)
#define IOT_TURN_45_DEG_VAL         (45)
#define IOT_TURN_90_TICKS           (150)   // ~750ms calibrated 90-deg spin
#define IOT_TURN_45_TICKS           (75)    // ~375ms calibrated 45-deg spin

//------------------------------------------------------------------------------
// Project 09 IoT Startup & Runtime States
//------------------------------------------------------------------------------
#define IOT_STATE_RESET_LOW         (0) // Holding P3.7 IOT_EN low for >= 100ms
#define IOT_STATE_BOOT_WAIT         (1) // Waiting for ESP32 boot / WIFI GOT IP
#define IOT_STATE_SEND_SYSSTORE     (2) // Sending AT+SYSSTORE=0\r\n
#define IOT_STATE_SET_CWMODE        (3) // Sending AT+CWMODE=1\r\n
#define IOT_STATE_QUERY_WIFI        (4) // Scanning for Home AP via AT+CWLAP
#define IOT_STATE_WAIT_SCAN         (5) // Waiting for Home AP scan completion
#define IOT_STATE_JOIN_HOME         (6) // Joining Home AP (groovy wifi)
#define IOT_STATE_WAIT_HOME         (7) // Waiting for Home AP join
#define IOT_STATE_JOIN_SCHOOL       (8) // Joining School AP (ncsu)
#define IOT_STATE_WAIT_SCHOOL       (9) // Waiting for School AP join
#define IOT_STATE_SEND_CIPMUX       (10) // Sending AT+CIPMUX=1\r\n
#define IOT_STATE_SEND_CIPSERVER    (11) // Sending AT+CIPSERVER=1,8181\r\n
#define IOT_STATE_QUERY_SSID        (12) // Sending AT+CWJAP?\r\n
#define IOT_STATE_QUERY_IP          (13) // Sending AT+CIFSR\r\n
#define IOT_STATE_READY             (14) // Connected & listening for +IPD commands
#define IOT_STATE_EXECUTING_CMD     (15) // Executing queued motion command

#define IOT_HOME_SSID               "groovy wifi"
#define IOT_HOME_PASS               "e235485511"
#define IOT_SCHOOL_SSID             "ncsu"
#define IOT_SCAN_TIMEOUT_TICKS      (800)  // 4.0 seconds (800 * 5ms)
#define IOT_WIFI_JOIN_TIMEOUT_TICKS (3600) // 18.0 seconds (>15.1s ESP32 AP timeout)

//------------------------------------------------------------------------------
// Queued IoT Motion Command Structure (Supports Multi-Command Packets Step 65e)
//------------------------------------------------------------------------------
#define IOT_CMD_QUEUE_SIZE          (4)
#define IOT_LINE_BUF_SIZE           (64)
#define IOT_SSID_MAX_LEN            (10)
#define IOT_IP_MAX_LEN              (16)

typedef struct {
    char direction;             // 'F', 'B', 'R', 'L', or 'S' (Stop)
    unsigned int raw_value;     // Parsed 4-digit numeric parameter
    unsigned int duration_ticks;// Computed 5ms execution ticks
    char display_text[11];      // Formatted 10-char command string (e.g. "F 0200    ")
} IoT_Motion_Cmd_t;

// Circular Ring Buffer Structure
typedef struct {
    volatile unsigned char buffer[SERIAL_RING_SIZE];
    volatile unsigned int head;
    volatile unsigned int tail;
} Serial_Ring_t;

//------------------------------------------------------------------------------
// Public State Variables
//------------------------------------------------------------------------------
extern const char baud_disp_115k[];
extern const char baud_disp_460k[];
extern const char baud_disp_9600[];

extern volatile unsigned char current_baud_idx;
extern volatile unsigned char pc_tx_enabled;
extern volatile unsigned char iot_fsm_state;
extern char iot_ssid[11];
extern char iot_ip_line1[11];
extern char iot_ip_line2[11];
extern char iot_active_cmd_str[11];
extern unsigned char iot_cmd_queue_count;

//------------------------------------------------------------------------------
// Driver & Project 09 API Prototypes
//------------------------------------------------------------------------------
void Init_Serial(void);
void Init_Serial_UCA0(unsigned char baud_idx);
void Init_Serial_UCA1(unsigned char baud_idx);
void Set_Serial_Baud(unsigned char baud_idx);
void Set_UCA0_Baud(unsigned char baud_idx);
unsigned char Serial_Putc(unsigned char port, unsigned char c);
void Serial_Puts(unsigned char port, const char *str);
unsigned char Serial_Getc(unsigned char port, unsigned char *c);
void Serial_Broadcast(const char *str);
void Process_Serial_IO(void);

// Hardware Interrupt Handlers
__interrupt void eUSCI_A0_ISR(void);
__interrupt void eUSCI_A1_ISR(void);

// Project 09 State Machine & Command Handlers
void Init_Project_9_State(void);
void Run_Project_9(void);
void Project_9_Handle_SW1(void);
void Project_9_Handle_SW2(void);
void Project9_Process_Display(void);
void IoT_Parse_And_Enqueue_Commands(const char *payload);
void IoT_Stream_Map_Vector(unsigned int time_ds, int x_cm, int y_cm, int heading, unsigned char event);

#endif /* SERIAL_H_ */
