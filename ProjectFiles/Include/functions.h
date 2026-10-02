//==============================================================================
// File Name:    functions.h
// Description:  Central header file containing function prototypes and system interfaces.
//
// Author:       Anthony Bianchi
// Date:         September 2026
// Built with:   Code Composer Studio v12+
// Globals:      None
//==============================================================================

#ifndef FUNCTIONS_H_
#define FUNCTIONS_H_

// Main
void main(void);

// Initialization
void Init_Conditions(void);

// Interrupts
void enable_interrupts(void);
__interrupt void Timer0_B0_ISR(void);
__interrupt void switch_interrupt(void);

// Clocks
void Init_Clocks(void);
void Software_Trim(void);

// LED Configurations
void Init_LEDs(void);
void IR_LED_control(char selection);
void Backlite_control(char selection);

// LCD
void Display_Process(void);
void Display_Update(char p_L1, char p_L2, char p_L3, char p_L4);
void enable_display_update(void);
void update_string(char *string_data, int string);
void Init_LCD(void);
void lcd_clear(void);
void lcd_putc(char c);
void lcd_puts(char *s);
void Init_Display(void);
void Display_Text(void);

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

// Menu
void Menu_Process(void);

// Ports
void Init_Ports(void);
void Init_Port1(void);
void Init_Port2(void);
void Init_Port3(void);
void Init_Port4(void);
void Init_Port5(void);
void Init_Port6(void);

// SPI
void Init_SPI_B1(void);
void SPI_B1_write(char byte);
void spi_rs_data(void);
void spi_rs_command(void);
void spi_LCD_idle(void);
void spi_LCD_active(void);
void SPI_test(void);
void WriteIns(char instruction);
void WriteData(char data);

// Switches
void Init_Switches(void);
void switch_control(void);
void enable_switch_SW1(void);
void enable_switch_SW2(void);
void disable_switch_SW1(void);
void disable_switch_SW2(void);
void Switches_Process(void);
void Init_Switch(void);
void Switch_Process(void);
void Switch1_Process(void);
void Switch2_Process(void);
void menu_act(void);
void menu_select(void);
void switch_state_machine(void);

// Timers & Timing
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

// Motors (Hardware PWM & Safe Direction Setters)
void Init_Motors_PWM(void);
void All_Motors_Off(void);
void Set_Right_Motor_Forward(unsigned int speed);
void Set_Left_Motor_Forward(unsigned int speed);
void Set_Right_Motor_Reverse(unsigned int speed);
void Set_Left_Motor_Reverse(unsigned int speed);

// Motor State Machine Functions
void Run_Straight(void);
void Run_Circle(void);
void Run_Figure8(void);
void Run_Triangle(void);

void wait_case(void);
void start_case(void);
void run_case(void);
void end_case(void);
void Run_Straight_Accel(void);
void Run_Wheel_Test(void);
// Add these declarations to Include/functions.h
void Init_Timers(void);
void Init_Timer_B0(void);
void Check_Motor_Safety(void);
void Run_Project_5(void);
void Move_Forward(unsigned int left_speed, unsigned int right_speed);
void Move_Reverse(unsigned int left_speed, unsigned int right_speed);
void Spin_Clockwise(unsigned int left_speed, unsigned int right_speed);
void Spin_Counterclockwise(unsigned int left_speed, unsigned int right_speed);
void All_Motors_Off(void);
void Init_Motors_PWM(void);
void Start_Project_5(void);

#endif /* FUNCTIONS_H_ */
