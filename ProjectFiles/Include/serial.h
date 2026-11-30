//==============================================================================
// File Name: serial.h
// Description: Dual-UART serial communication subsystem and ECE 306 Project 09
//              ESP32-WROOM IoT + Wi-Fi Telemetry & RC Control Executive.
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
#define IOT_RC_LEASE_TICKS          (160)   // 160 * 5ms = 0.80s continuous RC lease

// Calibrated Maneuver Timing Constants (in 5ms ticks)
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

// Demo-Day ncsu Congestion, DHCP & ntfy.sh IP Push Configuration
#define IOT_NTFY_ENABLED            (1)
#define IOT_NTFY_HOST               "ntfy.sh"
#define IOT_NTFY_PORT               "80"
#define IOT_NTFY_TOPIC              "ece306-car-8f3c91a4"
#define IOT_NTFY_LINK_ID            "4"
#define IOT_NTFY_MAX_RETRIES        (2)
#define IOT_DHCP_POLL_INTERVAL      (400)  // 2.0s (400 * 5ms)
#define IOT_DHCP_MAX_POLLS          (5)    // Poll AT+CIFSR up to 5x before re-joining
#define IOT_PING_KEEPALIVE_TICKS    (2000) // 10.0s keep-alive ping (2000 * 5ms)

// Telemetry Flag Bitmask (#TEL ... F=<flags>)
#define IOT_TEL_FLAG_MOVING         (0x01)
#define IOT_TEL_FLAG_STUCK          (0x02)
#define IOT_TEL_FLAG_TURNING        (0x04)
#define IOT_TEL_FLAG_IMU_VALID      (0x08)
#define IOT_TEL_FLAG_TOF_GUARD      (0x10)
#define IOT_TEL_FLAG_IR_CAL         (0x20)

//------------------------------------------------------------------------------
// Queued IoT Motion Command Structure (Supports Multi-Command & Arcade RC)
//------------------------------------------------------------------------------
#define IOT_CMD_QUEUE_SIZE          (4)
#define IOT_LINE_BUF_SIZE           (64)
#define IOT_SSID_MAX_LEN            (10)
#define IOT_IP_MAX_LEN              (16)
#define IOT_LINK_NONE               (0xFF)

typedef struct {
    char direction;             // 'F', 'B', 'R', 'L', 'G' (Arcade), 'D' (Exact cm), or 'S'
    unsigned int raw_value;     // Parsed 4-digit numeric parameter
    unsigned int duration_ticks;// Computed 5ms execution ticks
    signed char thr_step;       // Arcade throttle step [-4..+4]
    signed char steer_step;     // Arcade steering/spin step [-4..+4]
    unsigned char speed_tier;   // Cal_Speed_Tier_t value
    char display_text[11];      // Formatted 10-char command string (e.g. "  F 0002  ")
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
extern int iot_odom_x_cm;
extern int iot_odom_y_cm;
extern unsigned char iot_stuck_flag;
extern unsigned char iot_active_link_id;

// Project 10 Demo State Variables
extern unsigned char p10_phase;
extern unsigned char p10_arrived_pad;
extern unsigned int  p10_course_secs;
extern unsigned char p10_timer_running;
extern unsigned char iot_tof_guard_enabled;
extern char p10_last_cmd_5[6];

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
void Serial_Poll_UCA0_RX(void);
void Process_Serial_IO(void);

// Hardware Interrupt Handlers
__interrupt void eUSCI_A0_ISR(void);
__interrupt void eUSCI_A1_ISR(void);

// Project 09 State Machine, Command & Telemetry Handlers
void Init_Project_9_State(void);
void Run_Project_9(void);
void Project_9_Handle_SW1(void);
void Project_9_Handle_SW2(void);
void Project9_Process_Display(void);
void IoT_Parse_And_Enqueue_Commands(const char *payload);
unsigned char IoT_Format_Telemetry_Line(char *dst, unsigned char max_len);
void IoT_Request_Telemetry(void);
void IoT_Reset_Odometry(void);

#endif /* SERIAL_H_ */
