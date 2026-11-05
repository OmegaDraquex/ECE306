//==============================================================================
// File Name: test_fsm.c
// Description: Unit tests for Finite State Machines:
//              - 6-Mode Thumbwheel decoding (Project 9, HW 9, I2C Scan, IMU, ToF, Flow)
//              - Non-locking sensor mode transitions (verifies pressing SW1/SW2
//                never locks the screen and turning the thumbwheel switches
//                sensor tests immediately without a power cycle)
//              - Homework 09 (menus.c): Resistor Color Code Menu, Shapes Menu
//                with 3-line lcd_BIG_mid() sliding window, Red & White Song
//                counter-clockwise marquee scrolling, and SW1/SW2 navigation
//              - Switch Interrupt & Timer B0 Hardware Debounce FSM
//==============================================================================

#include "test/test_framework.h"
#include "test/mocks/mock_i2c.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/sensor.h"
#include "Include/bno055.h"
#include "Include/vl53l0x.h"
#include "Include/optical_flow.h"
#include "Include/test_modes.h"
#include "Include/menus.h"
#include "Include/functions.h"
#include <string.h>

extern volatile unsigned int time_ticks_5ms;
extern char display_line[4][11];
extern volatile unsigned char sw1_pressed_flag;
extern volatile unsigned char sw2_pressed_flag;
extern volatile unsigned char sw1_debounce_active;
extern volatile unsigned char sw2_debounce_active;
extern volatile unsigned int sw1_debounce_count;
extern volatile unsigned int sw2_debounce_count;
extern unsigned char mock_lcd_is_big_mid;

//------------------------------------------------------------------------------
// Test 1: 6-Mode Thumbwheel Potentiometer ADC Decoding
//------------------------------------------------------------------------------
void test_thumbwheel_mode_decoding(void)
{
    TEST_CASE("6-Mode Thumbwheel Potentiometer ADC Decoding");

    Init_Menus();
    ASSERT_FALSE(Menus_Is_Locked());

    // Mode 0: Project 9 IoT (0..170)
    ADC_Thumb = 0;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_PROJECT_9);
    ADC_Thumb = 170;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_PROJECT_9);

    // Mode 1: Homework 9 Menus (171..341)
    ADC_Thumb = 171;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_HW_9);
    ADC_Thumb = 341;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_HW_9);

    // Mode 2: I2C Bus Scanner (342..512)
    ADC_Thumb = 400;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_I2C_SCAN);

    // Mode 3: BNO055 IMU Diag (513..683)
    ADC_Thumb = 600;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_IMU_DIAG);

    // Mode 4: VL53L0X ToF Diag (684..854)
    ADC_Thumb = 750;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_TOF_DIAG);

    // Mode 5: Optical Flow Diag (855..1023)
    ADC_Thumb = 950;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_FLOW_DIAG);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 2: Non-Locking Sensor Mode Switching After Pressing SW1 / SW2
//------------------------------------------------------------------------------
void test_non_locking_sensor_mode_switching(void)
{
    TEST_CASE("Non-Locking Sensor Mode Switching (No Power Cycle Needed After SW1/SW2)");

    Mock_I2C_Reset();
    Init_Menus();
    Init_BNO055();
    Init_VL53L0X();
    Init_Flow_Sensor();

    // 1. Select IMU Diag (Mode 3) and press SW1
    ADC_Thumb = 600;
    sw1_pressed_flag = TRUE;
    switch_control();
    switch_state_machine();
    Test_Modes_Process_Display();

    ASSERT_FALSE(test_mode_running);
    ASSERT_TRUE(strstr(display_line[LINE_1], "IMU28") != NULL);

    // 2. Rotate thumbwheel to ToF Diag (Mode 4) WITHOUT power cycling!
    ADC_Thumb = 750;
    switch_state_machine();
    Test_Modes_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "TOF RANGE "), 0);

    // Press SW1 on ToF Diag, then rotate thumbwheel to Flow Diag (Mode 5)
    sw1_pressed_flag = TRUE;
    switch_control();
    ADC_Thumb = 950;
    switch_state_machine();
    Test_Modes_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "FLOW TRACK"), 0);

    // Press SW1 on Flow Diag (zeros origin), then rotate to I2C Scanner (Mode 2)
    sw1_pressed_flag = TRUE;
    switch_control();
    ADC_Thumb = 400;
    switch_state_machine();
    Test_Modes_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "I2C SCAN  "), 0);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 3: Homework 09 Scrolling Menus (Resistor, Shapes, Song & SW1/SW2 Nav)
//------------------------------------------------------------------------------
void test_homework9_menus_navigation_and_submenus(void)
{
    TEST_CASE("Homework 09 (menus.c): Splash, Resistor, Shapes, Song & SW1/SW2");

    Init_Menus();
    time_ticks_5ms = 0;

    // 1. Select HW9 on Thumbwheel -> starts on Splash Screen in lcd_BIG_mid()
    ADC_Thumb = 250;
    Menus_Process();
    ASSERT_EQ(hw9_menu_state, HW9_STATE_SPLASH);
    ASSERT_FALSE(Menus_Is_Locked());
    ASSERT_EQ(mock_lcd_is_big_mid, 1);
    ASSERT_EQ(strcmp(display_line[LINE_1], " Anthony  "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_2], "Homework 9"), 0);
    ASSERT_EQ(strcmp(display_line[LINE_3], " Bianchi  "), 0);

    // 2. Press SW1 -> enters Main Menu and locks thumbwheel to HW9 scrolling
    Menus_Handle_SW1();
    ASSERT_EQ(hw9_menu_state, HW9_STATE_MAIN_MENU);
    ASSERT_TRUE(Menus_Is_Locked());
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_HW_9);

    // 3. Select Resistor Menu (ADC_Thumb = 100 <= 340) and press SW1
    ADC_Thumb = 100;
    Menus_Process();
    ASSERT_EQ(strcmp(display_line[LINE_2], ">Resistors"), 0);
    Menus_Handle_SW1();
    ASSERT_EQ(hw9_menu_state, HW9_STATE_RESISTORS);
    ASSERT_EQ(mock_lcd_is_big_mid, 0); // 4-line mode

    // Verify Black (0) at ADC_Thumb = 0 and White (9) at ADC_Thumb = 1000
    ADC_Thumb = 0;
    Menus_Process();
    ASSERT_EQ(strcmp(display_line[LINE_1], "  Color   "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_2], "  Black   "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_3], "  Value   "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_4], "    0     "), 0);

    ADC_Thumb = 1000;
    Menus_Process();
    ASSERT_EQ(strcmp(display_line[LINE_2], "  White   "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_4], "    9     "), 0);

    // 4. Press SW2 -> returns to Main Menu
    Menus_Handle_SW2();
    ASSERT_EQ(hw9_menu_state, HW9_STATE_MAIN_MENU);

    // 5. Select Shapes Menu (ADC_Thumb = 500) and press SW1
    ADC_Thumb = 500;
    Menus_Process();
    ASSERT_EQ(strcmp(display_line[LINE_3], ">Shapes   "), 0);
    Menus_Handle_SW1();
    ASSERT_EQ(hw9_menu_state, HW9_STATE_SHAPES);

    // Shape index 0 (Circle, ADC_Thumb = 0): Blank on Line 1, Circle on Line 2 (big), Square on Line 3
    ADC_Thumb = 0;
    Menus_Process();
    ASSERT_EQ(mock_lcd_is_big_mid, 1);
    ASSERT_EQ(strcmp(display_line[LINE_1], "          "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_2], "  Circle  "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_3], "  Square  "), 0);

    // Shape index 1 (Square, ADC_Thumb = 150): Circle on Line 1, Square on Line 2, Triangle on Line 3
    ADC_Thumb = 150;
    Menus_Process();
    ASSERT_EQ(mock_lcd_is_big_mid, 1);
    ASSERT_EQ(strcmp(display_line[LINE_1], "  Circle  "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_2], "  Square  "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_3], " Triangle "), 0);

    // 6. Press SW2 -> returns to Main Menu, then select Song Menu (ADC_Thumb = 900)
    Menus_Handle_SW2();
    ADC_Thumb = 900;
    Menus_Process();
    ASSERT_EQ(strcmp(display_line[LINE_4], ">Song     "), 0);
    Menus_Handle_SW1();
    ASSERT_EQ(hw9_menu_state, HW9_STATE_SONG);
    ASSERT_EQ(mock_lcd_is_big_mid, 1);

    // Scroll thumbwheel -> advances lyrics & alternates Red&White / White&Red headers
    ADC_Thumb = 100;
    Menus_Process();
    ASSERT_EQ(strcmp(display_line[LINE_1], "Red&White "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_3], "White&Red "), 0);

    ADC_Thumb = 132; // +32 counts (1 step)
    Menus_Process();
    ASSERT_EQ(strcmp(display_line[LINE_1], "White&Red "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_3], "Red&White "), 0);

    // 7. Press SW2 from Song -> Main Menu; press SW2 again -> Splash (unlocks thumbwheel!)
    Menus_Handle_SW2();
    ASSERT_EQ(hw9_menu_state, HW9_STATE_MAIN_MENU);
    ASSERT_TRUE(Menus_Is_Locked());

    Menus_Handle_SW2();
    ASSERT_EQ(hw9_menu_state, HW9_STATE_SPLASH);
    ASSERT_FALSE(Menus_Is_Locked());

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 4: Switch Hardware Debounce FSM
//------------------------------------------------------------------------------
void test_switch_hardware_debounce_fsm(void)
{
    TEST_CASE("Switch Interrupt & Timer B0 Hardware Debounce FSM");

    Init_Conditions();
    Init_Menus();
    ADC_Thumb = 0;
    ASSERT_FALSE(sw1_debounce_active);
    ASSERT_FALSE(sw1_pressed_flag);

    // 1. Simulate Port 4 falling edge interrupt (SW1 press)
    P4IV = P4IV__P4IFG1;
    switchP4_interrupt();

    ASSERT_TRUE(sw1_debounce_active);
    ASSERT_TRUE(sw1_pressed_flag);
    ASSERT_EQ(sw1_debounce_count, 0);
    ASSERT_FALSE(P4IE & SW1);

    // 2. Consume flag in foreground
    switch_control();
    ASSERT_FALSE(sw1_pressed_flag);

    // 3. First 50ms tick of Timer0_B1 CCR1
    TB0IV = TB0IV_TBCCR1;
    Timer0_B1_ISR();
    ASSERT_TRUE(sw1_debounce_active);
    ASSERT_EQ(sw1_debounce_count, 1);
    ASSERT_FALSE(P4IE & SW1);

    // 4. Second 50ms tick of Timer0_B1 CCR1 -> re-arms P4IE
    TB0IV = TB0IV_TBCCR1;
    Timer0_B1_ISR();
    ASSERT_FALSE(sw1_debounce_active);
    ASSERT_TRUE(P4IE & SW1);

    TEST_PASS();
}

void run_fsm_tests(void)
{
    TEST_SUITE_START("6-Mode Dispatcher, Non-Locking Transitions & Homework 09 Menus");
    test_thumbwheel_mode_decoding();
    test_non_locking_sensor_mode_switching();
    test_homework9_menus_navigation_and_submenus();
    test_switch_hardware_debounce_fsm();
}
