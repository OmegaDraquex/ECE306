//==============================================================================
// File Name:    functions.h
// Description:  Central function prototype definitions and system interface
//               declarations for all robot car modules.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#ifndef FUNCTIONS_H_
#define FUNCTIONS_H_

#include "msp430.h"
#include "Include/sensor.h"

//------------------------------------------------------------------------------
// Main Entry Point
//------------------------------------------------------------------------------
void main(void);

//------------------------------------------------------------------------------
// System Initialization
//------------------------------------------------------------------------------
void Init_Conditions(void);

//------------------------------------------------------------------------------
// Interrupt Control & Handlers
//------------------------------------------------------------------------------
void enable_interrupts(void);
void disable_interrupts(void);
__interrupt void Timer0_B0_ISR(void);
__interrupt void Timer0_B1_ISR(void);
__interrupt void switchP4_interrupt(void);
__interrupt void switchP2_interrupt(void);
__interrupt void switch_interrupt(void);
__interrupt void ADC_ISR(void);

//------------------------------------------------------------------------------
// Clock System Routines
//------------------------------------------------------------------------------
void Init_Clocks(void);
void Software_Trim(void);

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
void Update_Sensor_Display(void);
void Display_Update(char p_L1, char p_L2, char p_L3, char p_L4);
void enable_display_update(void);
void update_string(char *string_data, int string);

// Low-Level LCD Driver Routines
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
// Menu Routines
//------------------------------------------------------------------------------
void Menu_Process(void);
void menu_act(void);
void menu_select(void);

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
// Switch Processing & Debouncing
//------------------------------------------------------------------------------
void Init_Switches(void);
void Init_Switch(void);
void switch_control(void);
void enable_switch_SW1(void);
void enable_switch_SW2(void);
void disable_switch_SW1(void);
void disable_switch_SW2(void);
void Switches_Process(void);
void Switch_Process(void);
void Switch1_Process(void);
void Switch2_Process(void);
void switch_state_machine(void);

//------------------------------------------------------------------------------
// Timers & Delays
//------------------------------------------------------------------------------
void Init_Timers(void);
void Init_Timer_B0(void);
void Init_Timer_B1(void);
void Init_Timer_B2(void);
void Init_Timer_B3(void);
void usleep(unsigned int usec);
void usleep10(unsigned int usec);
void five_msec_sleep(unsigned int msec);
void measure_delay(void);
void out_control_words(void);
void pseudo_clock(void);

//------------------------------------------------------------------------------
// Motors & Motion Control
//------------------------------------------------------------------------------
void Init_Motors_PWM(void);
void All_Motors_Off(void);
void Check_Motor_Safety(void);

void Set_Right_Motor_Forward(unsigned int speed);
void Set_Left_Motor_Forward(unsigned int speed);
void Set_Right_Motor_Reverse(unsigned int speed);
void Set_Left_Motor_Reverse(unsigned int speed);

void Move_Forward(unsigned int left_speed, unsigned int right_speed);
void Move_Reverse(unsigned int left_speed, unsigned int right_speed);
void Spin_Clockwise(unsigned int left_speed, unsigned int right_speed);
void Spin_Counterclockwise(unsigned int left_speed, unsigned int right_speed);

// Project 4 Movement Routines
void Run_Straight(void);
void Run_Circle(void);
void Run_Figure8(void);
void Run_Triangle(void);
void Run_Straight_Accel(void);
void Run_Wheel_Test(void);
void wait_case(void);
void start_case(void);
void run_case(void);
void end_case(void);

// Project 5 Movement Routines
void Start_Project_5(void);
void Run_Project_5(void);

// Project 6 Autonomous Line Detection & Circle Navigation
void Start_Project_6(void);
void Run_Project_6(void);
void Pivot_Right(unsigned int outside_speed);
void Pivot_Left(unsigned int outside_speed);


#endif /* FUNCTIONS_H_ */
