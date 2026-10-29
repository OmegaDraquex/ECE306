//==============================================================================
// File Name: serial.h
// Description: Header file for dual-UART serial communication peripheral
//              (eUSCI_A0 on J9 header and eUSCI_A1 on J14 header) supporting:
//              - ECE 306 Homework 8 (Loopback, 2s Timed Transmit, Cross-Relay)
//              - ECE 306 Project 8 (AD2 Bidirectional 10-Char Echo, Dynamic Baud)
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+ / TI CGT MSP430 v21.6+
//==============================================================================

#ifndef SERIAL_H_
#define SERIAL_H_

#include "msp430.h"

// Hardware Port Identifiers
#define SERIAL_PORT_UCA0            (0) // J9 Header (IoT Module / AD2 Interface)
#define SERIAL_PORT_UCA1            (1) // J14 Header (USB Backchannel PC Interface)

// Ring Buffer Dimensions (Must be power of two for single-cycle mask arithmetic)
#define SERIAL_RING_SIZE            (32)
#define SERIAL_RING_MASK            (SERIAL_RING_SIZE - 1)

// Project 8 Command String Length (Fixed 10 visible characters + null terminator)
#define P8_MAX_CMD_LEN              (10)
#define P8_BUF_SIZE                 (11)

// Baud Rate Indices
#define BAUD_INDEX_115200           (0)
#define BAUD_INDEX_460800           (1)
#define BAUD_INDEX_9600             (2)
#define BAUD_INDEX_COUNT            (3)

// Baud Rate Prescalers & Modulation for 8.0 MHz SMCLK (TI User's Guide SLAU445 Table 22-5)
// 115,200 Baud: N = 69.4444 -> BRW = 4, MCTLW = 0x5551 (UCOS16=1, UCF=5, UCS=0x55)
#define BAUD_115200_BRW             (4)
#define BAUD_115200_MCTLW           (0x5551)

// 460,800 Baud: N = 17.3611 -> BRW = 1, MCTLW = 0x4A11 (UCOS16=1, UCF=1, UCS=0x4A)
#define BAUD_460800_BRW             (17)
#define BAUD_460800_MCTLW           (0x4A00)

// 9,600 Baud: N = 833.3333 -> BRW = 52, MCTLW = 0x4911 (UCOS16=1, UCF=1, UCS=0x49)
#define BAUD_9600_BRW               (52)
#define BAUD_9600_MCTLW             (0x4911)

// Project 8 State Machine
#define P8_STATE_WAITING            (0)
#define P8_STATE_RECEIVED           (1)
#define P8_STATE_TRANSMIT           (2)

// Homework 8 State Machine
#define HW8_STATE_SPLASH            (0)
#define HW8_STATE_IDLE              (1)
#define HW8_STATE_WAIT_TX           (2)
#define HW8_STATE_RECEIVED          (3)

// Homework 8 Timing Constants (5ms system ticks)
#define HW8_SPLASH_TICKS            (1000) // 5.0 seconds (1000 * 5ms)
#define HW8_DELAY_2S_TICKS          (400)  // 2.0 seconds (400 * 5ms)

// Circular Ring Buffer Structure
typedef struct {
    volatile unsigned char buffer[SERIAL_RING_SIZE];
    volatile unsigned int head;
    volatile unsigned int tail;
} Serial_Ring_t;

// Standard HW8 Required Constant Character Arrays (HW8 Specification Section 5.1)
extern const char test_string[]; // "NCSU  #1" (exact two spaces between 'U' and '#')
extern const char baud_115k[];   // "115,200"
extern const char baud_460k[];   // "460,800"

// Standard 10-Character Centered/Padded Baud Strings for DOGS104 LCD
extern const char baud_disp_115k[];
extern const char baud_disp_460k[];
extern const char baud_disp_9600[];

// State variables
extern volatile unsigned char current_baud_idx;
extern volatile unsigned char serial_relay_mode;
extern volatile unsigned char p8_fsm_state;
extern volatile unsigned char hw8_fsm_state;
extern char p8_received_cmd[P8_BUF_SIZE];
extern char p8_transmit_cmd[P8_BUF_SIZE];
extern char hw8_received_str[P8_BUF_SIZE];

// Low-Level Driver API Functions
void Init_Serial(void);
void Init_Serial_UCA0(unsigned char baud_idx);
void Init_Serial_UCA1(unsigned char baud_idx);
void Set_Serial_Baud(unsigned char baud_idx);
unsigned char Serial_Putc(unsigned char port, unsigned char c);
void Serial_Puts(unsigned char port, const char *str);
unsigned char Serial_Getc(unsigned char port, unsigned char *c);
void Serial_Broadcast(const char *str);
void Serial_Set_Relay_Mode(unsigned char enable);
void Process_Serial_IO(void);

// Hardware Interrupt Handlers
__interrupt void eUSCI_A0_ISR(void);
__interrupt void eUSCI_A1_ISR(void);

// Project 8 State Machine Handlers
void Init_Project_8_State(void);
void Run_Project_8(void);
void Project_8_Handle_SW1(void);
void Project_8_Handle_SW2(void);
void Project8_Process_Display(void);

// Homework 8 State Machine Handlers
void Init_Homework_8_State(void);
void Run_Homework_8(void);
void Homework_8_Handle_SW1(void);
void Homework_8_Handle_SW2(void);
void Homework8_Process_Display(void);

#endif /* SERIAL_H_ */
