//==============================================================================
// File Name: functions.h
// Description: Central function prototype definitions and module interface
//              declarations for the ECE 306 robot car codebase (Project 09 &
//              Homework 09).
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#ifndef FUNCTIONS_H_
#define FUNCTIONS_H_

#include "msp430.h"
#include "Include/sensor.h"
#include "Include/bno055.h"
#include "Include/vl53l0x.h"
#include "Include/optical_flow.h"
#include "Include/test_modes.h"
#include "Include/serial.h"
#include "Include/menus.h"

//------------------------------------------------------------------------------
// Main Entry Point & System Initialization
//------------------------------------------------------------------------------
void main(void);
void Init_Conditions(void);

//------------------------------------------------------------------------------
// Interrupt Control & Hardware ISRs
//------------------------------------------------------------------------------
void enable_interrupts(void);
void disable_interrupts(void);
__interrupt void Timer0_B0_ISR(void);
__interrupt void Timer0_B1_ISR(void);
__interrupt void switchP4_interrupt(void);
__interrupt void switchP2_interrupt(void);
__interrupt void ADC_ISR(void);

//------------------------------------------------------------------------------
// Clock System Routines
//------------------------------------------------------------------------------
void Init_Clocks(void);
void Software_Trim(void);

//------------------------------------------------------------------------------
// DAC Power Supply Control (SAC3 Buffer Mode)
//------------------------------------------------------------------------------
void Init_DAC(void);
void Set_DAC_Target(unsigned int target_dac);

//------------------------------------------------------------------------------
// LED & Emitter Control
//------------------------------------------------------------------------------
void Init_LEDs(void);
void IR_LED_control(char selection);
void Backlite_control(char selection);

//------------------------------------------------------------------------------
// Display Management & LCD Routines
//------------------------------------------------------------------------------
void Init_Display(void);
void Display_Text(void);
void Display_Process(void);
void Display_Trigger_Backlight(void);
void Display_Tick_Backlight(unsigned int elapsed_ticks);
void Update_Sensor_Display(void);
void Format_4Digits_At(char *line_buf, unsigned char start_col, unsigned int value);
void Format_Timer_Line(char *line_buf, unsigned int tenths_sec);
void Display_Update(char p_L1, char p_L2, char p_L3, char p_L4);
void enable_display_update(void);
void update_string(char *string_data, int string);

// Low-Level LCD Driver Routines (Provided by LCD.obj)
void Init_LCD(void);
void lcd_clear(void);
void lcd_putc(char c);
void lcd_puts(char *s);
void lcd_power_on(void);
void lcd_write_line1(void);
void lcd_write_line2(void);
void lcd_write_line3(void);
void lcd_enter_sleep(void);
void lcd_exit_sleep(void);
void Write_LCD_Ins(char instruction);
void Write_LCD_Data(char data);
void ClrDisplay(void);
void ClrDisplay_Buffer_0(void);
void ClrDisplay_Buffer_1(void);
void ClrDisplay_Buffer_2(void);
void ClrDisplay_Buffer_3(void);
void SetPostion(char pos);
void DisplayOnOff(char data);
void lcd_BIG_mid(void);
void lcd_BIG_bot(void);
void lcd_120(void);
void lcd_4line(void);
void lcd_out(char *s, char line, char position);
void lcd_rotate(char view);
void lcd_write(unsigned char c);
void lcd_command(char data);
void LCD_test(void);
void LCD_iot_meassage_print(int nema_index);

//------------------------------------------------------------------------------
// Port Configuration
//------------------------------------------------------------------------------
void Init_Ports(void);
void Init_Port1(void);
void Init_Port2(void);
void Init_Port3(void);
void Init_Port4(void);
void Init_Port5(void);
void Init_Port6(void);

//------------------------------------------------------------------------------
// Serial Peripheral Interface (SPI)
//------------------------------------------------------------------------------
void Init_SPI_B1(void);
void SPI_B1_write(char byte);
void spi_rs_data(void);
void spi_rs_command(void);
void spi_LCD_idle(void);
void spi_LCD_active(void);
void SPI_test(void);
void WriteIns(char instruction);
void WriteData(char data);

//------------------------------------------------------------------------------
// Switch Processing & Interrupt Debouncing
//------------------------------------------------------------------------------
void Init_Switches(void);
void enable_switch_SW1(void);
void enable_switch_SW2(void);
void disable_switch_SW1(void);
void disable_switch_SW2(void);
void switch_control(void);
void Switches_Process(void);
void switch_state_machine(void);

//------------------------------------------------------------------------------
// Timers & Delays
//------------------------------------------------------------------------------
void Init_Timers(void);
void Init_Timer_B0(void);
void usleep(unsigned int usec);
void usleep10(unsigned int usec);
void five_msec_sleep(unsigned int msec);
void measure_delay(void);
void out_control_words(void);

//------------------------------------------------------------------------------
// Motors, H-Bridge Dead-Time Guard & Autonomous Motion Control
//------------------------------------------------------------------------------
void Init_Motors_PWM(void);
void All_Motors_Off(void);
void Check_Motor_Safety(void);
void Update_Project7_Time_Math(void);

void Set_Right_Motor_Forward(unsigned int speed);
void Set_Left_Motor_Forward(unsigned int speed);
void Set_Right_Motor_Reverse(unsigned int speed);
void Set_Left_Motor_Reverse(unsigned int speed);

void Move_Forward(unsigned int left_speed, unsigned int right_speed);
void Move_Reverse(unsigned int left_speed, unsigned int right_speed);
void Spin_Clockwise(unsigned int left_speed, unsigned int right_speed);
void Spin_Counterclockwise(unsigned int left_speed, unsigned int right_speed);
void Pivot_Right(unsigned int outside_speed);
void Pivot_Left(unsigned int outside_speed);

// Project 7 Autonomous Black Line Circle Navigation (2 Laps + Center Exit)
void Start_Project_7(void);
void Stop_Project_7(void);
void Run_Project_7(void);
void Format_Battery_Line(char *line_buf, unsigned int hundredths_val);

#endif /* FUNCTIONS_H_ */
