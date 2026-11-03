//==============================================================================
// File Name: test_modes.c
// Description: Implementation of Thumbwheel-selectable test modes for Project 8:
//              Mode 0: Live IMU Telemetry Diagnostic (Heading, Yaw, Calib)
//              Mode 1: Robust Intercept -> Circle Lap 1 -> Inscribed Polygon
//              Mode 2: Straight-Line Drive Calibration at 3 Speeds with Closed-Loop PID
//              Mode 3: Safe Min/Max Motor Voltage Macro Calibrator (Jumper disconnect)
//              Mode 4: Precision Angle Turntable (90, 180, 360 deg PID pivot)
//              Mode 5: Autonomous Closed-Loop Figure-8 Routine
//              Mode 6: Original Project 7 IR Circle Run
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include <string.h>
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/sensor.h"
#include "Include/bno055.h"
#include "Include/vl53l0x.h"
#include "Include/optical_flow.h"
#include "Include/test_modes.h"
#include "Include/serial.h"

unsigned char current_test_mode = TEST_MODE_PROJECT_8;
unsigned char test_mode_running = FALSE;

unsigned int straight_calib_speed_idx = STRAIGHT_SPEED_LOW;
unsigned int trim_low_val = 39;
char trim_low_side = 'R';
unsigned int trim_med_val = 49;
char trim_med_side = 'R';
unsigned int trim_high_val = 53;
char trim_high_side = 'R';
unsigned int min_spd_cal_state = MIN_SPD_STATE_IDLE;
unsigned int min_motion_dac_count = 1800; // Both motors reliably turn at 1800
unsigned int min_dac_left = 1950;         // Left wheel begins moving at 1950
unsigned int min_dac_right = 1800;        // Right wheel begins moving at 1800
unsigned int min_cal_current_dac = MIN_SPD_START_DAC;
unsigned int min_cal_step_timer = 0;
static int min_cal_start_heading = 0;

// Universal 2.5s Start Delay variables
unsigned int mode_start_delay_timer = 0;
unsigned char mode_in_start_delay = FALSE;

// Turntable closed-loop variables
static int turntable_origin_heading = 0;
static int turntable_target_absolute = 0;
static unsigned int turntable_settle_timer = 0;

// Mode 1 Inscribed Polygon variables
unsigned int mode1_shape_idx = INSCRIBED_SHAPE_TRIANGLE;
unsigned int mode1_state = MODE1_STATE_WAIT_START;
unsigned int mode1_side_count = 0;
static int mode1_target_heading = 0;
static unsigned int mode1_sub_timer = 0;
static unsigned char mode1_circle_dir = DIR_CCW;
static unsigned char mode1_last_line_side = DETECTOR_LEFT;
static unsigned char mode1_was_offline = FALSE;
static unsigned char mode1_gentle_mod_toggle = 0;
static unsigned char mode1_line_first = DETECTOR_NONE;
static unsigned char mode1_walk_cycle = 0;
static unsigned int mode1_align_fwd = 0;
static int mode1_cw_heading_sign = 1;
static PID_Controller_t mode1_chord_pid;

// Mode 4 Turntable variables
unsigned int turntable_angle_idx = TURNTABLE_IDX_90;
unsigned int turntable_target_deg = TURNTABLE_90_DEG;
static long turntable_accum_deg = 0;
static int turntable_last_heading = 0;

// Mode 5 Figure-8 variables
unsigned int figure8_state = FIG8_CW_CIRCLE;
unsigned int showcase_stage = SHOWCASE_STAGE_DELAY;
static unsigned int showcase_sub_timer = 0;
static int showcase_target_heading = 0;
static long fig8_accum_deg = 0;
static int fig8_last_heading = 0;
static unsigned int fig8_phase_timer = 0;

// Shared test timing and IMU variables
static unsigned int mode_last_ticks = 0;
static unsigned int test_timer = 0;
static int initial_heading = 0;
static long accumulated_heading_delta = 0;
static int last_sampled_heading = 0;

// PID Controllers

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;
extern volatile unsigned int time_ticks_5ms;
extern volatile unsigned int DAC_data;

// External kinematics from motors.c
extern unsigned int dynamic_intercept_decel;
extern unsigned int dynamic_turn_init_max;
extern unsigned int dynamic_step_timeout;

//------------------------------------------------------------------------------
// Function: Get_Selected_Test_Mode
// Description: Decodes Thumbwheel potentiometer ADC value (0..1023) into 1 of 11 modes.
//------------------------------------------------------------------------------
unsigned char Get_Selected_Test_Mode(void)
{
    if (ADC_Thumb <= THUMB_MODE_0_MAX)
    {
        return TEST_MODE_PROJECT_8;
    }
    else if (ADC_Thumb <= THUMB_MODE_1_MAX)
    {
        return TEST_MODE_HW_8;
    }
    else if (ADC_Thumb <= THUMB_MODE_2_MAX)
    {
        return TEST_MODE_IMU_DIAG;
    }
    else if (ADC_Thumb <= THUMB_MODE_3_MAX)
    {
        return TEST_MODE_CIRCLE_IMU;
    }
    else if (ADC_Thumb <= THUMB_MODE_4_MAX)
    {
        return TEST_MODE_STRAIGHT_CALIB;
    }
    else if (ADC_Thumb <= THUMB_MODE_5_MAX)
    {
        return TEST_MODE_VOLTAGE_CALIB;
    }
    else if (ADC_Thumb <= THUMB_MODE_6_MAX)
    {
        return TEST_MODE_TURNTABLE;
    }
    else if (ADC_Thumb <= THUMB_MODE_7_MAX)
    {
        return TEST_MODE_FIGURE8;
    }
    else if (ADC_Thumb <= THUMB_MODE_8_MAX)
    {
        return TEST_MODE_AGILITY_SHOWCASE;
    }
    else if (ADC_Thumb <= THUMB_MODE_9_MAX)
    {
        return TEST_MODE_TOF_DIAG;
    }
    else
    {
        return TEST_MODE_FLOW_DIAG;
    }
}

//------------------------------------------------------------------------------
// Function: Start_Selected_Test_Mode
// Description: Dispatches start command to the active Thumbwheel mode.
//------------------------------------------------------------------------------
static void Dispatch_Active_Test_Mode_Start(void)
{
    switch (current_test_mode)
    {
        case TEST_MODE_PROJECT_8:
            Init_Project_8_State();
            break;

        case TEST_MODE_HW_8:
            Init_Homework_8_State();
            break;

        case TEST_MODE_IMU_DIAG:
            Start_Test_Mode_0_Diag();
            break;

        case TEST_MODE_CIRCLE_IMU:
            Start_Test_Mode_1_IMU_Circle();
            break;

        case TEST_MODE_STRAIGHT_CALIB:
            Start_Test_Mode_2_Straight();
            break;

        case TEST_MODE_VOLTAGE_CALIB:
            Start_Test_Mode_3_Voltage();
            break;

        case TEST_MODE_TURNTABLE:
            Start_Test_Mode_4_Turntable();
            break;

        case TEST_MODE_FIGURE8:
            Start_Test_Mode_5_Figure8();
            break;

        case TEST_MODE_AGILITY_SHOWCASE:
            Start_Test_Mode_6_Showcase();
            break;

        case TEST_MODE_TOF_DIAG:
            Start_Test_Mode_7_TOF();
            break;

        case TEST_MODE_FLOW_DIAG:
        default:
            Start_Test_Mode_8_Flow();
            break;
    }
}

void Start_Selected_Test_Mode(void)
{
    current_test_mode = Get_Selected_Test_Mode();
    test_mode_running = TRUE;

    // Reset common timing baseline so first SW1 press never sees stale elapsed ticks
    mode_last_ticks = time_ticks_5ms;
    test_timer = 0;

    // Modes Project 8, HW8, IMU Diag, ToF Diag, Flow Diag start instantly without motor delay
    if (current_test_mode == TEST_MODE_PROJECT_8 ||
        current_test_mode == TEST_MODE_HW_8 ||
        current_test_mode == TEST_MODE_IMU_DIAG ||
        current_test_mode == TEST_MODE_TOF_DIAG ||
        current_test_mode == TEST_MODE_FLOW_DIAG)
    {
        mode_in_start_delay = FALSE;
        Dispatch_Active_Test_Mode_Start();
    }
    else
    {
        All_Motors_Off();
        Emitter_Off();
        mode_in_start_delay = TRUE;
        mode_start_delay_timer = 0;
        display_changed = TRUE;
    }
}

//------------------------------------------------------------------------------
// Function: Run_Selected_Test_Mode
// Description: Periodically called in foreground loop when a test mode is active.
//------------------------------------------------------------------------------
void Run_Selected_Test_Mode(void)
{
    unsigned int current_ticks;
    unsigned int elapsed;

    if (!test_mode_running)
    {
        return;
    }

    // Universal 2.5s startup delay
    if (mode_in_start_delay)
    {
        current_ticks = time_ticks_5ms;
        elapsed = current_ticks - mode_last_ticks;
        if (elapsed > 0)
        {
            mode_last_ticks = current_ticks;
            mode_start_delay_timer += elapsed;
            display_changed = TRUE;
        }

        if (mode_start_delay_timer >= TIME_2_5_SEC)
        {
            mode_in_start_delay = FALSE;
            mode_last_ticks = time_ticks_5ms;
            test_timer = 0;
            Dispatch_Active_Test_Mode_Start();
        }
        return;
    }

    switch (current_test_mode)
    {
        case TEST_MODE_PROJECT_8:
            Run_Project_8();
            break;

        case TEST_MODE_HW_8:
            Run_Homework_8();
            break;

        case TEST_MODE_IMU_DIAG:
            Run_Test_Mode_0_Diag();
            break;

        case TEST_MODE_CIRCLE_IMU:
            Run_Test_Mode_1_IMU_Circle();
            break;

        case TEST_MODE_STRAIGHT_CALIB:
            Run_Test_Mode_2_Straight();
            break;

        case TEST_MODE_VOLTAGE_CALIB:
            Run_Test_Mode_3_Voltage();
            break;

        case TEST_MODE_TURNTABLE:
            Run_Test_Mode_4_Turntable();
            break;

        case TEST_MODE_FIGURE8:
            Run_Test_Mode_5_Figure8();
            break;

        case TEST_MODE_AGILITY_SHOWCASE:
            Run_Test_Mode_6_Showcase();
            break;

        case TEST_MODE_TOF_DIAG:
            Run_Test_Mode_7_TOF();
            break;

        case TEST_MODE_FLOW_DIAG:
        default:
            Run_Test_Mode_8_Flow();
            break;
    }
}

//------------------------------------------------------------------------------
// Function: Stop_Active_Test_Mode
// Description: Halts motors and resets test mode state.
//------------------------------------------------------------------------------
void Stop_Active_Test_Mode(void)
{
    All_Motors_Off();
    Set_DAC_Target(DAC_BRAKE_VALUE);
    Emitter_Off();
    test_mode_running = FALSE;
    mode_in_start_delay = FALSE;
    min_spd_cal_state = MIN_SPD_STATE_IDLE;
    mode2_cal_state = MODE2_STATE_IDLE;
    display_changed = TRUE;
}

//==============================================================================
// MODE 0: Live IMU Telemetry Diagnostic (Static Bench & Hand Rotation)
//==============================================================================
void Start_Test_Mode_0_Diag(void)
{
    All_Motors_Off();
    Emitter_Off();
    test_timer = 0;
    mode_last_ticks = time_ticks_5ms;
    display_changed = TRUE;
}

void Run_Test_Mode_0_Diag(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;

    if (elapsed == 0)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;

    // Poll BNO055 motion telemetry every 20ms (4 * 5ms = 50 Hz) instead of 200 Hz
    if (test_timer >= 4)
    {
        test_timer = 0;
        if (bno055_present)
        {
            BNO055_Read_Motion_Telemetry(0, 0);
        }
        else
        {
            unsigned char id = 0;
            if (BNO055_Read_Register(BNO055_CHIP_ID_ADDR, &id) && (id == BNO055_CHIP_ID_VAL))
            {
                Init_BNO055();
            }
        }
        display_changed = TRUE;
    }
}

//------------------------------------------------------------------------------
// Function: Execute_Damped_Pivot_Turn
// Description: Damped pulse pivot algorithm that progressively reduces the duty
//              burst duration and increases rest deadtime as error shrinks,
//              damping out overshoot swings like a damped pendulum.
//              Always maintains 100% PWM during on-pulses to overcome stiction.
// Inputs: heading_error (signed degrees), cw_sign (+1 or -1), sub_timer
// Returns: TRUE if within tolerance (+/- 2 deg)
//------------------------------------------------------------------------------
static unsigned char Execute_Damped_Pivot_Turn(int heading_error, int cw_sign, unsigned int *timer)
{
    int abs_err = (heading_error < 0) ? -heading_error : heading_error;
    unsigned int pulse_on_ticks;
    unsigned int pulse_period_ticks;
    unsigned int cycle_pos;

    if (abs_err <= (int)TURNTABLE_TOLERANCE_DEG)
    {
        All_Motors_Off();
        return TRUE;
    }

    if (abs_err > (int)TURNTABLE_DECEL_DEG)
    {
        // Far from target: continuous drive at cruise voltage
        Set_DAC_Target(DAC_CRUISE_VALUE);
        if ((heading_error * cw_sign) > 0)
        {
            Spin_Clockwise(PWM_FULL, PWM_FULL);
        }
        else
        {
            Spin_Counterclockwise(PWM_FULL, PWM_FULL);
        }
        return FALSE;
    }

    // Approaching target: select minimum motion DAC voltage rail
    Set_DAC_Target(min_motion_dac_count);

    // Calculate progressively decaying pulse duration based on remaining error
    // abs_err 15..25 deg: on for 50ms, period 75ms (smooth controlled spin)
    // abs_err 6..14 deg:  on for 35ms, period 80ms (smaller damped swing)
    // abs_err 3..5 deg:   on for 20ms, period 90ms (micro-pulse gently settling into window)
    if (abs_err >= 15)
    {
        pulse_on_ticks = 10;     // 50ms
        pulse_period_ticks = 15; // 75ms
    }
    else if (abs_err >= 6)
    {
        pulse_on_ticks = 7;      // 35ms
        pulse_period_ticks = 16; // 80ms
    }
    else
    {
        pulse_on_ticks = 4;      // 20ms
        pulse_period_ticks = 18; // 90ms
    }

    cycle_pos = (*timer) % pulse_period_ticks;

    if (cycle_pos < pulse_on_ticks)
    {
        if ((heading_error * cw_sign) > 0)
        {
            Spin_Clockwise(PWM_FULL, PWM_FULL);
        }
        else
        {
            Spin_Counterclockwise(PWM_FULL, PWM_FULL);
        }
    }
    else
    {
        All_Motors_Off();
    }

    return FALSE;
}

//==============================================================================
// MODE 1: IMU Smooth Circle & Inscribed Regular Polygon (Triangle, Square, Hex, Oct)
//==============================================================================
void Cycle_Mode1_Shape(void)
{
    if (++mode1_shape_idx > INSCRIBED_SHAPE_MAX_IDX)
    {
        mode1_shape_idx = INSCRIBED_SHAPE_TRIANGLE;
    }
}

static unsigned int Get_Mode1_Total_Sides(void)
{
    switch (mode1_shape_idx)
    {
        case INSCRIBED_SHAPE_TRIANGLE:
            return TRIANGLE_VERTICES;
        case INSCRIBED_SHAPE_SQUARE:
            return SQUARE_VERTICES;
        case INSCRIBED_SHAPE_HEXAGON:
            return HEXAGON_VERTICES;
        case INSCRIBED_SHAPE_OCTAGON:
        default:
            return OCTAGON_VERTICES;
    }
}

static int Get_Mode1_Entry_Angle(void)
{
    switch (mode1_shape_idx)
    {
        case INSCRIBED_SHAPE_TRIANGLE:
            return TRIANGLE_ENTRY_DEG;
        case INSCRIBED_SHAPE_SQUARE:
            return SQUARE_ENTRY_DEG;
        case INSCRIBED_SHAPE_HEXAGON:
            return HEXAGON_ENTRY_DEG;
        case INSCRIBED_SHAPE_OCTAGON:
        default:
            return OCTAGON_ENTRY_DEG;
    }
}

static int Get_Mode1_Vertex_Angle(void)
{
    switch (mode1_shape_idx)
    {
        case INSCRIBED_SHAPE_TRIANGLE:
            return TRIANGLE_VERTEX_DEG;
        case INSCRIBED_SHAPE_SQUARE:
            return SQUARE_VERTEX_DEG;
        case INSCRIBED_SHAPE_HEXAGON:
            return HEXAGON_VERTEX_DEG;
        case INSCRIBED_SHAPE_OCTAGON:
        default:
            return OCTAGON_VERTEX_DEG;
    }
}

void Start_Test_Mode_1_IMU_Circle(void)
{
    All_Motors_Off();
    Emitter_On();
    P2OUT |= DAC_ENB;
    Set_DAC_Target(DAC_CRUISE_VALUE);

    if (bno055_present)
    {
        initial_heading = BNO055_Get_Heading_Degrees();
        last_sampled_heading = initial_heading;
    }
    accumulated_heading_delta = 0;
    test_timer = 0;
    mode_last_ticks = time_ticks_5ms;

    // Begin with Project 7 Front-End sequence (Approach from start point)
    mode1_state = MODE1_STATE_WAIT_START;
    mode1_side_count = 0;
    mode1_sub_timer = 0;
    mode1_walk_cycle = 0;
    mode1_align_fwd = 0;
    mode1_line_first = DETECTOR_NONE;
    mode1_circle_dir = DIR_CCW;
    mode1_last_line_side = DETECTOR_LEFT;
    mode1_was_offline = FALSE;
    mode1_gentle_mod_toggle = 0;
    mode1_cw_heading_sign = 1;

    PID_Init(&mode1_chord_pid, 6, 1, 4, -250, 250);
    display_changed = TRUE;
}

void Run_Test_Mode_1_IMU_Circle(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;
    unsigned char line_pos;
    int current_heading;
    int delta;
    int error;
    unsigned int total_sides;
    unsigned char aligned_sensor_black;
    unsigned char outer_sees_white;
    unsigned char inner_sees_black;

    if (elapsed == 0)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;
    mode1_sub_timer += elapsed;

    unsigned int adc_l_det;
    unsigned int adc_r_det;

    Update_Project7_Time_Math();
    Get_Line_Sensors_Atomic(&adc_l_det, &adc_r_det);

    // Poll BNO055 IMU at 50 Hz (every 4 ticks = 20ms) during active IMU states.
    // The BNO055 internal fusion rate is 100 Hz, and keeping I2C reads to 50 Hz
    // frees 75% of bit-banged I2C bus time while maintaining 200 Hz line sensor polling!
    if (bno055_present && (mode1_state >= MODE1_STATE_CIRCLE_LAP1))
    {
        static unsigned int imu_poll_accum = 0;
        imu_poll_accum += elapsed;
        if (imu_poll_accum >= 4)
        {
            imu_poll_accum = 0;
            current_heading = BNO055_Get_Heading_Degrees();
            delta = current_heading - last_sampled_heading;
            if (delta > 180)
            {
                delta -= 360;
            }
            else if (delta < -180)
            {
                delta += 360;
            }
            accumulated_heading_delta += delta;
            last_sampled_heading = current_heading;
        }
        else
        {
            current_heading = bno055_current_heading;
        }
    }
    else
    {
        current_heading = bno055_current_heading;
    }

    switch (mode1_state)
    {
        case MODE1_STATE_WAIT_START:
            All_Motors_Off();
            mode1_sub_timer = 0;
            mode1_walk_cycle = 0;
            mode1_align_fwd = 0;
            mode1_line_first = DETECTOR_NONE;
            mode1_was_offline = FALSE;

            Set_DAC_Target(DAC_CRUISE_VALUE);
            Move_Forward(P7_INTERCEPT_SPEED_L, P7_INTERCEPT_SPEED_R);
            mode1_state = MODE1_STATE_INTERCEPT;
            display_changed = TRUE;
            break;

        case MODE1_STATE_INTERCEPT:
            Move_Forward(P7_INTERCEPT_SPEED_L, P7_INTERCEPT_SPEED_R);

            if (mode1_sub_timer >= P7_INTERCEPT_BLIND_TICKS)
            {
                if ((mode1_sub_timer >= dynamic_intercept_decel) ||
                    (adc_l_det >= thresh_gray_left) ||
                    (adc_r_det >= thresh_gray_right))
                {
                    Set_DAC_Target(DAC_CREEP_VALUE);
                }

                if ((adc_l_det >= thresh_black_left) &&
                    (mode1_line_first == DETECTOR_NONE))
                {
                    mode1_line_first = DETECTOR_LEFT;
                }
                else if ((adc_r_det >= thresh_black_right) &&
                         (mode1_line_first == DETECTOR_NONE))
                {
                    mode1_line_first = DETECTOR_RIGHT;
                }

                if ((adc_l_det >= thresh_black_left) ||
                    (adc_r_det >= thresh_black_right))
                {
                    if (mode1_line_first == DETECTOR_NONE)
                    {
                        mode1_line_first = (adc_l_det >= adc_r_det)
                                           ? DETECTOR_LEFT : DETECTOR_RIGHT;
                    }

                    if (mode1_line_first == DETECTOR_RIGHT)
                    {
                        mode1_circle_dir = DIR_CW;
                        mode1_last_line_side = DETECTOR_RIGHT;
                    }
                    else
                    {
                        mode1_circle_dir = DIR_CCW;
                        mode1_last_line_side = DETECTOR_LEFT;
                    }

                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    mode1_sub_timer = 0;
                    mode1_state = MODE1_STATE_BRAKE_PULSE;
                }
            }
            break;

        case MODE1_STATE_BRAKE_PULSE:
            if (mode1_sub_timer < P7_DEADTIME_TICKS)
            {
                All_Motors_Off();
            }
            else if ((adc_l_det >= thresh_black_left) ||
                     (adc_r_det >= thresh_black_right) ||
                     (mode1_sub_timer >= (P7_DEADTIME_TICKS + P7_SMART_BRAKE_TICKS)))
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_CRUISE_VALUE);
                mode1_sub_timer = 0;
                mode1_state = MODE1_STATE_WAIT_AT_LINE;
                display_changed = TRUE;
            }
            else
            {
                Move_Reverse(P7_BRAKE_SPEED_L, P7_BRAKE_SPEED_R);
            }
            break;

        case MODE1_STATE_WAIT_AT_LINE:
            All_Motors_Off();
            if (mode1_sub_timer >= P7_LINE_PAUSE_TICKS)
            {
                mode1_sub_timer = 0;
                mode1_walk_cycle = 0;

                if (mode1_circle_dir == DIR_CW)
                {
                    Spin_Clockwise(P7_TURN_SPIN_SPEED_L, P7_TURN_SPIN_SPEED_R);
                }
                else
                {
                    Spin_Counterclockwise(P7_TURN_SPIN_SPEED_L, P7_TURN_SPIN_SPEED_R);
                }
                mode1_state = MODE1_STATE_TURNING_INIT;
                display_changed = TRUE;
            }
            break;

        case MODE1_STATE_TURNING_INIT:
            if (mode1_sub_timer >= P7_TURN_INIT_MIN_TICKS)
            {
                aligned_sensor_black = (mode1_circle_dir == DIR_CW)
                    ? (adc_r_det >= thresh_black_right)
                    : (adc_l_det >= thresh_black_left);

                if (aligned_sensor_black || (mode1_sub_timer >= dynamic_turn_init_max))
                {
                    All_Motors_Off();
                    mode1_sub_timer = 0;
                    mode1_walk_cycle = 0;

                    if (mode1_circle_dir == DIR_CW)
                    {
                        Set_Left_Motor_Forward(P7_STEP_SPEED_L);
                        Set_Right_Motor_Forward(WHEEL_OFF);
                    }
                    else
                    {
                        Set_Right_Motor_Forward(P7_STEP_SPEED_R);
                        Set_Left_Motor_Forward(WHEEL_OFF);
                    }
                    mode1_state = MODE1_STATE_STEP_OUTER;
                }
            }
            break;

        case MODE1_STATE_STEP_OUTER:
            outer_sees_white = (mode1_circle_dir == DIR_CW)
                ? (adc_l_det < thresh_black_left)
                : (adc_r_det < thresh_black_right);

            mode1_align_fwd += elapsed;

            if ((outer_sees_white && (mode1_sub_timer >= P7_STEP_MIN_TICKS)) ||
                (mode1_sub_timer >= dynamic_step_timeout))
            {
                All_Motors_Off();
                mode1_sub_timer = 0;

                if (mode1_circle_dir == DIR_CW)
                {
                    Set_Right_Motor_Forward(P7_STEP_SPEED_R);
                    Set_Left_Motor_Forward(WHEEL_OFF);
                }
                else
                {
                    Set_Left_Motor_Forward(P7_STEP_SPEED_L);
                    Set_Right_Motor_Forward(WHEEL_OFF);
                }
                mode1_state = MODE1_STATE_STEP_INNER;
            }
            break;

        case MODE1_STATE_STEP_INNER:
            inner_sees_black = (mode1_circle_dir == DIR_CW)
                ? (adc_r_det >= thresh_black_right)
                : (adc_l_det >= thresh_black_left);

            mode1_align_fwd += elapsed;

            if ((inner_sees_black && (mode1_sub_timer >= P7_STEP_MIN_TICKS)) ||
                (mode1_sub_timer >= dynamic_step_timeout))
            {
                All_Motors_Off();
                mode1_sub_timer = 0;
                mode1_walk_cycle++;

                // Transition to dedicated Tangent Verification state
                mode1_state = MODE1_STATE_TANGENT_VERIFY;
                display_changed = TRUE;
            }
            break;

        case MODE1_STATE_TANGENT_VERIFY:
            // Ensure vehicle is 100% tangent: both detectors must see the black line
            // simultaneously for at least 150ms dead-halt. If not, continue alternating steps.
            All_Motors_Off();

            if ((adc_l_det >= thresh_black_left) && (adc_r_det >= thresh_black_right))
            {
                if (mode1_sub_timer >= (P7_DEADTIME_TICKS + 25))
                {
                    // 100% Tangent Locked! Sample clean baseline heading
                    accumulated_heading_delta = 0;
                    if (bno055_present)
                    {
                        last_sampled_heading = BNO055_Get_Heading_Degrees();
                    }
                    mode1_was_offline = FALSE;
                    mode1_gentle_mod_toggle = 0;
                    Set_DAC_Target(DAC_CRUISE_VALUE);
                    mode1_state = MODE1_STATE_CIRCLE_LAP1;
                    mode1_sub_timer = 0;
                    display_changed = TRUE;
                }
            }
            else
            {
                if (mode1_walk_cycle >= P7_MAX_WALK_CYCLES)
                {
                    // Maximum walk cycles reached; proceed to line following
                    accumulated_heading_delta = 0;
                    if (bno055_present)
                    {
                        last_sampled_heading = BNO055_Get_Heading_Degrees();
                    }
                    mode1_was_offline = FALSE;
                    mode1_gentle_mod_toggle = 0;
                    Set_DAC_Target(DAC_CRUISE_VALUE);
                    mode1_state = MODE1_STATE_CIRCLE_LAP1;
                    mode1_sub_timer = 0;
                    display_changed = TRUE;
                }
                else
                {
                    // Not fully aligned yet; execute next alternating step
                    mode1_sub_timer = 0;
                    if (mode1_circle_dir == DIR_CW)
                    {
                        Set_Left_Motor_Forward(P7_STEP_SPEED_L);
                        Set_Right_Motor_Forward(WHEEL_OFF);
                    }
                    else
                    {
                        Set_Right_Motor_Forward(P7_STEP_SPEED_R);
                        Set_Left_Motor_Forward(WHEEL_OFF);
                    }
                    mode1_state = MODE1_STATE_STEP_OUTER;
                }
            }
            break;

        case MODE1_STATE_CIRCLE_LAP1:
            // Follow circle for 1 full 360 degree lap
            if (bno055_present && (accumulated_heading_delta >= 360 || accumulated_heading_delta <= -360))
            {
                All_Motors_Off();
                mode1_state = MODE1_STATE_ENTRY_TURN;
                mode1_sub_timer = 0;

                // Auto-detect IMU mounting polarity from the completed circle lap!
                // If accumulated_heading_delta > 0 during Lap 1, then turning in mode1_circle_dir
                // increases heading. Inward turn into the circle is ALWAYS in the same rotational
                // sense as the circle itself!
                if (accumulated_heading_delta > 0)
                {
                    // Inward turn increases heading
                    mode1_target_heading = current_heading + Get_Mode1_Entry_Angle();
                    mode1_cw_heading_sign = (mode1_circle_dir == DIR_CW) ? 1 : -1;
                }
                else
                {
                    // Inward turn decreases heading
                    mode1_target_heading = current_heading - Get_Mode1_Entry_Angle();
                    mode1_cw_heading_sign = (mode1_circle_dir == DIR_CW) ? -1 : 1;
                }

                if (mode1_target_heading >= 360)
                {
                    mode1_target_heading -= 360;
                }
                else if (mode1_target_heading < 0)
                {
                    mode1_target_heading += 360;
                }
                PID_Reset(&mode1_chord_pid);
                display_changed = TRUE;
                break;
            }

            // Exact Project 7 smooth line following (with gentle gray modulation & pivot)
            line_pos = Evaluate_Line_Position();
            mode1_gentle_mod_toggle = (mode1_gentle_mod_toggle + ONE_TIME_VAL) & P7_GENTLE_MOD_MASK;

            switch (line_pos)
            {
                case LINE_CENTER:
                    mode1_was_offline = FALSE;
                    Move_Forward(P7_FOLLOW_BASE_L, P7_FOLLOW_BASE_R);
                    break;

                case LINE_LEFT:
                    mode1_was_offline = FALSE;
                    mode1_last_line_side = DETECTOR_LEFT;
                    Move_Forward(P7_FOLLOW_PIVOT_OFF, P7_FOLLOW_FAST_R);
                    break;

                case LINE_RIGHT:
                    mode1_was_offline = FALSE;
                    mode1_last_line_side = DETECTOR_RIGHT;
                    Move_Forward(P7_FOLLOW_FAST_L, P7_FOLLOW_PIVOT_OFF);
                    break;

                case LINE_GRAY_LEFT:
                    mode1_was_offline = FALSE;
                    mode1_last_line_side = DETECTOR_LEFT;
                    if (mode1_gentle_mod_toggle == RESET_STATE)
                    {
                        Move_Forward(P7_FOLLOW_BASE_L, P7_FOLLOW_BASE_R);
                    }
                    else
                    {
                        Move_Forward(P7_FOLLOW_PIVOT_OFF, P7_FOLLOW_FAST_R);
                    }
                    break;

                case LINE_GRAY_RIGHT:
                    mode1_was_offline = FALSE;
                    mode1_last_line_side = DETECTOR_RIGHT;
                    if (mode1_gentle_mod_toggle == RESET_STATE)
                    {
                        Move_Forward(P7_FOLLOW_BASE_L, P7_FOLLOW_BASE_R);
                    }
                    else
                    {
                        Move_Forward(P7_FOLLOW_FAST_L, P7_FOLLOW_PIVOT_OFF);
                    }
                    break;

                case LINE_NONE:
                default:
                    if (!mode1_was_offline)
                    {
                        mode1_was_offline = TRUE;
                        mode1_sub_timer = 0;
                        All_Motors_Off();
                    }
                    else if (mode1_sub_timer < P7_DEADTIME_TICKS)
                    {
                        All_Motors_Off();
                    }
                    else
                    {
                        if (mode1_last_line_side == DETECTOR_LEFT)
                        {
                            Set_Left_Motor_Reverse(P7_RECOVERY_REV_L);
                            Set_Right_Motor_Forward(P7_RECOVERY_FWD_R);
                        }
                        else
                        {
                            Set_Left_Motor_Forward(P7_RECOVERY_FWD_L);
                            Set_Right_Motor_Reverse(P7_RECOVERY_REV_R);
                        }
                    }
                    break;
            }
            break;

        case MODE1_STATE_ENTRY_TURN:
            if (mode1_sub_timer < P7_DEADTIME_TICKS)
            {
                All_Motors_Off();
                break;
            }

            if (!bno055_present)
            {
                mode1_state = MODE1_STATE_CHORD_DRIVE;
                mode1_sub_timer = 0;
                break;
            }

            error = PID_Compute_Heading_Error(mode1_target_heading, current_heading);
            if (Execute_Damped_Pivot_Turn(error, mode1_cw_heading_sign, &mode1_sub_timer) ||
                (mode1_sub_timer >= TIME_3_SEC))
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_CRUISE_VALUE);
                mode1_state = MODE1_STATE_CHORD_DRIVE;
                mode1_sub_timer = 0;
                PID_Reset(&mode1_chord_pid);
                display_changed = TRUE;
                break;
            }
            break;

        case MODE1_STATE_CHORD_DRIVE:
            // Wait 25ms deadtime after pivot turn before driving both wheels forward
            if (mode1_sub_timer < P7_DEADTIME_TICKS)
            {
                All_Motors_Off();
                break;
            }

            // Drive straight along chord: BOTH MOTORS AT FULL POWER WITH STEERING TRIM (PWM NEVER for steering!)
            // Speed is governed by the SAC3 DAC motor rail, PWM is 100% minus straight trim.
            Move_Forward(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);

            // Check for black line intercept at next vertex (after 800ms blanking period to clear departure line)
            if (mode1_sub_timer >= POLY_BLANKING_TICKS)
            {
                if ((adc_l_det >= thresh_black_left) ||
                    (adc_r_det >= thresh_black_right) ||
                    (mode1_sub_timer >= POLY_MAX_CHORD_TICKS))
                {
                    All_Motors_Off();
                    mode1_side_count++;
                    total_sides = Get_Mode1_Total_Sides();

                    if (mode1_side_count >= total_sides)
                    {
                        mode1_state = MODE1_STATE_COMPLETE;
                        Stop_Active_Test_Mode();
                    }
                    else
                    {
                        mode1_state = MODE1_STATE_VERTEX_TURN;
                        mode1_sub_timer = 0;
                        // Advance target heading from previous theoretical chord heading (prevents cumulative drift!)
                        if (accumulated_heading_delta > 0)
                        {
                            mode1_target_heading += Get_Mode1_Vertex_Angle();
                        }
                        else
                        {
                            mode1_target_heading -= Get_Mode1_Vertex_Angle();
                        }
                        if (mode1_target_heading >= 360)
                        {
                            mode1_target_heading -= 360;
                        }
                        else if (mode1_target_heading < 0)
                        {
                            mode1_target_heading += 360;
                        }
                        PID_Reset(&mode1_chord_pid);
                        display_changed = TRUE;
                    }
                }
            }
            break;

        case MODE1_STATE_VERTEX_TURN:
            if (mode1_sub_timer < P7_DEADTIME_TICKS)
            {
                All_Motors_Off();
                break;
            }

            if (!bno055_present)
            {
                mode1_state = MODE1_STATE_CHORD_DRIVE;
                mode1_sub_timer = 0;
                break;
            }

            error = PID_Compute_Heading_Error(mode1_target_heading, current_heading);
            if (Execute_Damped_Pivot_Turn(error, mode1_cw_heading_sign, &mode1_sub_timer) ||
                (mode1_sub_timer >= TIME_3_SEC))
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_CRUISE_VALUE);
                mode1_state = MODE1_STATE_CHORD_DRIVE;
                mode1_sub_timer = 0;
                PID_Reset(&mode1_chord_pid);
                display_changed = TRUE;
                break;
            }
            break;

        case MODE1_STATE_COMPLETE:
        default:
            Stop_Active_Test_Mode();
            break;
    }
}

//==============================================================================
// MODE 2: Discrete 3-Pass Straight-Line Trim Calibration (3.0s per Pass)
//   - Pass 1 (3.0s): Starts with ZERO trim (L=1000, R=1000), measures net drift
//   - Pause  (0.8s): Computes coarse L/R trim adjustment from Pass 1 heading drift
//   - Pass 2 (3.0s): Drives with adjusted trim, measures residual drift
//   - Pause  (0.8s): Refines L/R trim adjustment from Pass 2 residual drift
//   - Pass 3 (3.0s): Drives with refined trim for final verification & fine-tune
//   - Done:          Saves final trim and displays L and R trim values on LCD
//==============================================================================
static int mode2_baseline_heading = 0;
static unsigned int mode2_sub_timer = 0;
unsigned char mode2_cal_state = MODE2_STATE_IDLE;
unsigned char mode2_pass_num = 1; // 1, 2, or 3
int mode2_current_trim = 0;       // Negative = trim Left motor down, Positive = trim Right motor down
static unsigned int mode2_pwm_left = PWM_FULL;
static unsigned int mode2_pwm_right = PWM_FULL;

static void Apply_Mode2_Trim_PWM(int trim)
{
    // Enforce RULE: One motor is ALWAYS PWM_FULL (100%), the faster motor is trimmed down!
    if (trim >= 0)
    {
        mode2_pwm_left = PWM_FULL;
        mode2_pwm_right = (trim > 200) ? (PWM_FULL - 200) : (PWM_FULL - (unsigned int)trim);
    }
    else
    {
        int abs_trim = -trim;
        mode2_pwm_right = PWM_FULL;
        mode2_pwm_left = (abs_trim > 200) ? (PWM_FULL - 200) : (PWM_FULL - (unsigned int)abs_trim);
    }
}

static void Save_Mode2_Final_Trim(int trim)
{
    char side = (trim >= 0) ? 'R' : 'L';
    unsigned int val = (trim >= 0) ? (unsigned int)trim : (unsigned int)(-trim);

    if (straight_calib_speed_idx == STRAIGHT_SPEED_LOW)
    {
        trim_low_side = side;
        trim_low_val = val;
    }
    else if (straight_calib_speed_idx == STRAIGHT_SPEED_MED)
    {
        trim_med_side = side;
        trim_med_val = val;
    }
    else if (straight_calib_speed_idx == STRAIGHT_SPEED_HIGH)
    {
        trim_high_side = side;
        trim_high_val = val;
    }
}

void Start_Test_Mode_2_Straight(void)
{
    All_Motors_Off();
    Emitter_Off();
    test_timer = 0;
    mode_last_ticks = time_ticks_5ms;
    mode2_sub_timer = 0;

    P2OUT |= DAC_ENB; // Force motor rail enabled

    switch (straight_calib_speed_idx)
    {
        case STRAIGHT_SPEED_LOW:
            if (min_motion_dac_count >= (DAC_TARGET_6V + 35))
            {
                Set_DAC_Target(min_motion_dac_count - 35);
            }
            else
            {
                Set_DAC_Target(min_motion_dac_count);
            }
            break;

        case STRAIGHT_SPEED_MED:
            Set_DAC_Target(DAC_CRUISE_VALUE); // ~4.9V medium
            break;

        case STRAIGHT_SPEED_HIGH:
            Set_DAC_Target(DAC_TARGET_6V);    // ~6.0V fast
            break;

        case STRAIGHT_SPEED_REPORT:
        default:
            // Report summary state - do not run motors
            test_mode_running = FALSE;
            display_changed = TRUE;
            return;
    }

    // Always start Pass 1 with ZERO trim!
    mode2_pass_num = 1;
    mode2_current_trim = 0;
    mode2_cal_state = MODE2_STATE_RUN_PASS;
    Apply_Mode2_Trim_PWM(0);

    if (bno055_present)
    {
        mode2_baseline_heading = BNO055_Get_Heading_Degrees();
    }
    else
    {
        mode2_baseline_heading = 0;
    }

    Move_Forward(mode2_pwm_left, mode2_pwm_right);
    display_changed = TRUE;
}

void Run_Test_Mode_2_Straight(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;
    int current_heading;
    int net_err;
    int gain;

    if (elapsed == 0)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;
    mode2_sub_timer += elapsed;

    // Poll IMU at 50 Hz (every 20ms) to keep live heading updated on LCD
    if (bno055_present && ((test_timer & 0x03) == 0))
    {
        current_heading = BNO055_Get_Heading_Degrees();
    }
    else
    {
        current_heading = bno055_current_heading;
    }

    switch (mode2_cal_state)
    {
        case MODE2_STATE_RUN_PASS:
            Move_Forward(mode2_pwm_left, mode2_pwm_right);

            // Run discrete pass for 3.0 seconds (600 ticks)
            if (mode2_sub_timer >= STRAIGHT_PASS_RUN_TICKS)
            {
                All_Motors_Off();
                mode2_sub_timer = 0;

                if (bno055_present)
                {
                    current_heading = BNO055_Get_Heading_Degrees();
                    // Compute net heading error: target - current
                    // Positive net_err: vehicle drifted Left (Right wheel faster -> increase +trim)
                    // Negative net_err: vehicle drifted Right (Left wheel faster -> decrease -trim)
                    net_err = PID_Compute_Heading_Error(mode2_baseline_heading, current_heading);

                    // Proportional step gain per pass:
                    // Pass 1 (from 0 trim): 3 PWM counts per degree of drift
                    // Pass 2 (refinement):  2 PWM counts per degree of residual drift
                    // Pass 3 (fine polish): 1 PWM count per degree of residual drift
                    gain = (mode2_pass_num == 1) ? 3 : ((mode2_pass_num == 2) ? 2 : 1);
                    mode2_current_trim += (net_err * gain);

                    if (mode2_current_trim > 200) mode2_current_trim = 200;
                    if (mode2_current_trim < -200) mode2_current_trim = -200;
                }

                Apply_Mode2_Trim_PWM(mode2_current_trim);
                Save_Mode2_Final_Trim(mode2_current_trim);

                if (mode2_pass_num >= STRAIGHT_TOTAL_PASSES)
                {
                    // Completed all 3 passes! Halt and show L/R trim results
                    mode2_cal_state = MODE2_STATE_DONE;
                    test_mode_running = FALSE;
                }
                else
                {
                    // Pause briefly before starting next pass with adjusted trim
                    mode2_cal_state = MODE2_STATE_PAUSE_ADJUST;
                }
                display_changed = TRUE;
            }
            break;

        case MODE2_STATE_PAUSE_ADJUST:
            All_Motors_Off();

            // Pause 0.8 seconds between discrete passes so car settles and user sees new trim
            if (mode2_sub_timer >= STRAIGHT_PASS_PAUSE_TICKS)
            {
                mode2_sub_timer = 0;
                mode2_pass_num++;

                // Re-baseline heading at start of next pass so each 3s pass measures its own straightness!
                if (bno055_present)
                {
                    mode2_baseline_heading = BNO055_Get_Heading_Degrees();
                }

                mode2_cal_state = MODE2_STATE_RUN_PASS;
                Move_Forward(mode2_pwm_left, mode2_pwm_right);
                display_changed = TRUE;
            }
            break;

        case MODE2_STATE_DONE:
        case MODE2_STATE_IDLE:
        default:
            All_Motors_Off();
            test_mode_running = FALSE;
            break;
    }
}
//------------------------------------------------------------------------------
// Function: Format_DAC_Voltage
// Description: Computes approximate LT1935 SAC3 rail voltage from 12-bit DAC count
//              and formats as "VOLT:~x.xV" on 10 characters.
//              Formula: 2725 counts -> 2.0V, 1200 counts -> 6.2V
//              tenths = 20 + ((2725 - dac) * 42) / 1525;
//------------------------------------------------------------------------------
static void Format_DAC_Voltage(char *buffer, unsigned int dac)
{
    unsigned int tenths;
    if (dac >= 2725)
    {
        tenths = 20;
    }
    else if (dac <= 1200)
    {
        tenths = 62;
    }
    else
    {
        tenths = 20 + (unsigned int)(((unsigned long)(2725 - dac) * 42UL) / 1525UL);
    }

    buffer[0] = 'V';
    buffer[1] = 'O';
    buffer[2] = 'L';
    buffer[3] = 'T';
    buffer[4] = ':';
    buffer[5] = '~';
    {
        unsigned char tens_d = 0;
        unsigned int rem_t = tenths;
        while (rem_t >= 10)
        {
            rem_t -= 10;
            tens_d++;
        }
        buffer[6] = (char)('0' + tens_d);
        buffer[7] = '.';
        buffer[8] = (char)('0' + rem_t);
    }
    buffer[9] = 'V';
    buffer[10] = '\0';
}

//==============================================================================
// MODE 3: Live Minimum Motor Motion Speed & Stiction Calibrator
// Tests Left Wheel first, then Right Wheel, with settle delay before yaw sensing.
//==============================================================================
void Start_Test_Mode_3_Voltage(void)
{
    All_Motors_Off();
    Emitter_Off();
    min_spd_cal_state = MIN_SPD_STATE_DELAY_LEFT;
    min_cal_current_dac = MIN_SPD_START_DAC;
    min_cal_step_timer = 0;
    test_timer = 0;
    mode_last_ticks = time_ticks_5ms;

    P2OUT |= DAC_ENB;
    Set_DAC_Target(min_cal_current_dac);

    display_changed = TRUE;
}

void Run_Test_Mode_3_Voltage(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;
    int cur_h;
    int delta_h;
    int yaw;
    unsigned char motion_detected = FALSE;

    if (elapsed == 0)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;
    min_cal_step_timer += elapsed;

    P2OUT |= DAC_ENB;

    switch (min_spd_cal_state)
    {
        case MIN_SPD_STATE_DELAY_LEFT:
            All_Motors_Off();
            if (min_cal_step_timer >= MIN_SPD_SETTLE_TICKS)
            {
                min_cal_step_timer = 0;
                min_cal_current_dac = MIN_SPD_START_DAC;
                Set_DAC_Target(min_cal_current_dac);

                if (bno055_present)
                {
                    min_cal_start_heading = BNO055_Get_Heading_Degrees();
                }
                else
                {
                    min_cal_start_heading = 0;
                }

                // Engage Left wheel only forward at full PWM
                Set_Left_Motor_Forward(PWM_FULL);
                Set_Right_Motor_Forward(WHEEL_OFF);
                min_spd_cal_state = MIN_SPD_STATE_RAMP_LEFT;
                display_changed = TRUE;
            }
            break;

        case MIN_SPD_STATE_RAMP_LEFT:
            // Check IMU motion every 20ms (50 Hz) via single 4-byte burst read
            if (bno055_present && ((test_timer & 0x03) == 0))
            {
                BNO055_Read_Motion_Telemetry(&cur_h, &yaw);
                delta_h = cur_h - min_cal_start_heading;
                if (delta_h < -180) delta_h += 360;
                else if (delta_h > 180) delta_h -= 360;
                if (delta_h < 0) delta_h = -delta_h;

                if (yaw < 0) yaw = -yaw;

                if ((delta_h >= MIN_SPD_MOTION_DEG) || (yaw >= MIN_SPD_MOTION_DPS))
                {
                    motion_detected = TRUE;
                }
            }

            if (motion_detected)
            {
                All_Motors_Off();
                min_dac_left = min_cal_current_dac;
                min_spd_cal_state = MIN_SPD_STATE_PAUSE_RIGHT;
                min_cal_step_timer = 0;
                display_changed = TRUE;
                break;
            }

            // Step DAC count down (voltage up) every interval
            if (min_cal_step_timer >= MIN_SPD_SAMPLE_TICKS)
            {
                min_cal_step_timer = 0;
                if (min_cal_current_dac > (DAC_TARGET_6V + MIN_SPD_RAMP_STEP))
                {
                    min_cal_current_dac -= MIN_SPD_RAMP_STEP;
                    Set_DAC_Target(min_cal_current_dac);
                }
                else
                {
                    All_Motors_Off();
                    min_dac_left = min_cal_current_dac;
                    min_spd_cal_state = MIN_SPD_STATE_PAUSE_RIGHT;
                    min_cal_step_timer = 0;
                }
                display_changed = TRUE;
            }
            break;

        case MIN_SPD_STATE_PAUSE_RIGHT:
            All_Motors_Off();
            // Short 0.5s pause between testing Left and Right wheels
            if (min_cal_step_timer >= MIN_SPD_SETTLE_TICKS)
            {
                min_spd_cal_state = MIN_SPD_STATE_DELAY_RIGHT;
                min_cal_step_timer = 0;
                display_changed = TRUE;
            }
            break;

        case MIN_SPD_STATE_DELAY_RIGHT:
            All_Motors_Off();
            if (min_cal_step_timer >= MIN_SPD_SETTLE_TICKS)
            {
                min_cal_step_timer = 0;
                min_cal_current_dac = MIN_SPD_START_DAC;
                Set_DAC_Target(min_cal_current_dac);

                if (bno055_present)
                {
                    min_cal_start_heading = BNO055_Get_Heading_Degrees();
                }
                else
                {
                    min_cal_start_heading = 0;
                }

                // Engage Right wheel only forward at full PWM
                Set_Left_Motor_Forward(WHEEL_OFF);
                Set_Right_Motor_Forward(PWM_FULL);
                min_spd_cal_state = MIN_SPD_STATE_RAMP_RIGHT;
                display_changed = TRUE;
            }
            break;

        case MIN_SPD_STATE_RAMP_RIGHT:
            if (bno055_present && ((test_timer & 0x03) == 0))
            {
                BNO055_Read_Motion_Telemetry(&cur_h, &yaw);
                delta_h = cur_h - min_cal_start_heading;
                if (delta_h < -180) delta_h += 360;
                else if (delta_h > 180) delta_h -= 360;
                if (delta_h < 0) delta_h = -delta_h;

                if (yaw < 0) yaw = -yaw;

                if ((delta_h >= MIN_SPD_MOTION_DEG) || (yaw >= MIN_SPD_MOTION_DPS))
                {
                    motion_detected = TRUE;
                }
            }

            if (motion_detected)
            {
                All_Motors_Off();
                min_dac_right = min_cal_current_dac;
                // Minimum motion DAC is the lower DAC count (higher voltage) so BOTH wheels can spin
                min_motion_dac_count = (min_dac_left < min_dac_right) ? min_dac_left : min_dac_right;
                min_spd_cal_state = MIN_SPD_STATE_FOUND;
                display_changed = TRUE;
                break;
            }

            if (min_cal_step_timer >= MIN_SPD_SAMPLE_TICKS)
            {
                min_cal_step_timer = 0;
                if (min_cal_current_dac > (DAC_TARGET_6V + MIN_SPD_RAMP_STEP))
                {
                    min_cal_current_dac -= MIN_SPD_RAMP_STEP;
                    Set_DAC_Target(min_cal_current_dac);
                }
                else
                {
                    All_Motors_Off();
                    min_dac_right = min_cal_current_dac;
                    min_motion_dac_count = (min_dac_left < min_dac_right) ? min_dac_left : min_dac_right;
                    min_spd_cal_state = MIN_SPD_STATE_FOUND;
                }
                display_changed = TRUE;
            }
            break;

        case MIN_SPD_STATE_TESTING_PULSE:
            if (min_cal_step_timer >= MIN_SPD_PULSE_TICKS)
            {
                All_Motors_Off();
                min_spd_cal_state = MIN_SPD_STATE_FOUND;
                display_changed = TRUE;
            }
            break;

        case MIN_SPD_STATE_FOUND:
        case MIN_SPD_STATE_SAVED:
        case MIN_SPD_STATE_IDLE:
        default:
            All_Motors_Off();
            break;
    }
}

//==============================================================================
// MODE 4: Precision Angle Turntable (90, 180, 360 deg PID pivot)
// Bidirectional Course-Correcting Heading Lock (Back & Forth until Settled)
//==============================================================================
void Cycle_Turntable_Angle(void)
{
    if (++turntable_angle_idx > TURNTABLE_MAX_IDX)
    {
        turntable_angle_idx = TURNTABLE_IDX_90;
    }

    switch (turntable_angle_idx)
    {
        case TURNTABLE_IDX_90:
            turntable_target_deg = TURNTABLE_90_DEG;
            break;

        case TURNTABLE_IDX_180:
            turntable_target_deg = TURNTABLE_180_DEG;
            break;

        case TURNTABLE_IDX_360:
        default:
            turntable_target_deg = TURNTABLE_360_DEG;
            break;
    }
}

void Start_Test_Mode_4_Turntable(void)
{
    All_Motors_Off();
    Emitter_Off();
    P2OUT |= DAC_ENB;
    Set_DAC_Target(DAC_CRUISE_VALUE);

    if (bno055_present)
    {
        turntable_origin_heading = BNO055_Get_Heading_Degrees();
    }
    else
    {
        turntable_origin_heading = 0;
    }

    turntable_target_absolute = turntable_origin_heading + (int)turntable_target_deg;
    while (turntable_target_absolute >= 360)
    {
        turntable_target_absolute -= 360;
    }
    while (turntable_target_absolute < 0)
    {
        turntable_target_absolute += 360;
    }

    turntable_accum_deg = 0;
    turntable_last_heading = turntable_origin_heading;
    turntable_settle_timer = 0;
    test_timer = 0;
    mode_last_ticks = time_ticks_5ms;

    Spin_Clockwise(PWM_FULL, PWM_FULL);
    display_changed = TRUE;
}

void Run_Test_Mode_4_Turntable(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;
    int current_h;
    int delta;
    int heading_error;
    unsigned char in_window;

    if (elapsed == 0)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;

    if (!bno055_present)
    {
        if (test_timer >= TIME_2_SEC)
        {
            Stop_Active_Test_Mode();
        }
        return;
    }

    if ((test_timer & 0x03) == 0)
    {
        current_h = BNO055_Get_Heading_Degrees();
        delta = current_h - turntable_last_heading;
        if (delta < -180) delta += 360;
        else if (delta > 180) delta -= 360;
        if (delta < 0) turntable_accum_deg += (-delta);
        else turntable_accum_deg += delta;
        turntable_last_heading = current_h;
    }
    else
    {
        current_h = bno055_current_heading;
    }

    // Safety timeout: If no movement at all after 1.0 second
    if ((test_timer >= TIME_1_SEC) && (turntable_accum_deg < 5))
    {
        All_Motors_Off();
        Stop_Active_Test_Mode();
        return;
    }

    // Maximum safe timeout (allow 7s for full 360 degree revolution)
    if (test_timer >= (turntable_target_deg >= 360 ? (TIME_5_SEC + TIME_2_SEC) : TIME_5_SEC))
    {
        All_Motors_Off();
        Stop_Active_Test_Mode();
        return;
    }

    // For 360 turn: do not trigger terminal window until at least 340 deg have been accumulated!
    if ((turntable_target_deg >= 360) && (turntable_accum_deg < 340))
    {
        // Continuous full-PWM spin at cruise voltage
        Set_DAC_Target(DAC_CRUISE_VALUE);
        Spin_Clockwise(PWM_FULL, PWM_FULL);
        return;
    }

    // Compute error to exact absolute target angle
    heading_error = PID_Compute_Heading_Error(turntable_target_absolute, current_h);

    // Execute damped pendulum pivot turn
    in_window = Execute_Damped_Pivot_Turn(heading_error, 1, &test_timer);

    if (in_window)
    {
        turntable_settle_timer += elapsed;
        if (turntable_settle_timer >= TURNTABLE_SETTLE_TICKS)
        {
            Stop_Active_Test_Mode();
            return;
        }
    }
    else
    {
        turntable_settle_timer = 0;
    }
}

//==============================================================================
// MODE 5: Autonomous Closed-Loop Figure-8 Routine
// Drives true differential sweeping curves:
// - Outer wheel driven at 100% PWM
// - Inner wheel pulsed at 100% PWM (33% duty pacing) to create sweeping circle
// - Straight crossover chord connecting the two circles
//==============================================================================
void Start_Test_Mode_5_Figure8(void)
{
    All_Motors_Off();
    Emitter_Off();
    P2OUT |= DAC_ENB;
    Set_DAC_Target(DAC_CRUISE_VALUE);

    if (bno055_present)
    {
        fig8_last_heading = BNO055_Get_Heading_Degrees();
    }
    fig8_accum_deg = 0;
    fig8_phase_timer = 0;
    figure8_state = FIG8_CW_CIRCLE;
    test_timer = 0;
    mode_last_ticks = time_ticks_5ms;

    display_changed = TRUE;
}

void Run_Test_Mode_5_Figure8(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;
    int current_h;
    int delta;
    unsigned int cycle_pos;

    if (elapsed == 0)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;
    fig8_phase_timer += elapsed;

    if (!bno055_present)
    {
        if (test_timer >= (TIME_5_SEC + TIME_5_SEC))
        {
            Stop_Active_Test_Mode();
        }
        return;
    }

    if ((test_timer & 0x03) == 0)
    {
        current_h = BNO055_Get_Heading_Degrees();
        delta = current_h - fig8_last_heading;
        if (delta < -180)
        {
            delta += 360;
        }
        else if (delta > 180)
        {
            delta -= 360;
        }
        fig8_accum_deg += delta;
        fig8_last_heading = current_h;
    }
    else
    {
        current_h = bno055_current_heading;
    }

    switch (figure8_state)
    {
        case FIG8_CW_CIRCLE:
            // First loop: Clockwise sweeping circle (360 degrees)
            // Left (outer) wheel runs continuous; Right (inner) wheel pulses to trace sweeping arc
            cycle_pos = test_timer % FIG8_INNER_PULSE_PER;
            Set_Left_Motor_Forward(PWM_DRIVE_LEFT);
            if (cycle_pos < FIG8_INNER_PULSE_ON)
            {
                Set_Right_Motor_Forward(PWM_DRIVE_RIGHT);
            }
            else
            {
                Set_Right_Motor_Forward(WHEEL_OFF);
            }

            if (fig8_accum_deg >= 360 || fig8_accum_deg <= -360)
            {
                figure8_state = FIG8_CROSSOVER;
                fig8_phase_timer = 0;
                Move_Forward(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
                display_changed = TRUE;
            }
            break;

        case FIG8_CROSSOVER:
            // Straight crossover chord transition between circles
            Move_Forward(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
            if (fig8_phase_timer >= FIG8_CROSSOVER_TICKS)
            {
                figure8_state = FIG8_CCW_CIRCLE;
                fig8_phase_timer = 0;
                display_changed = TRUE;
            }
            break;

        case FIG8_CCW_CIRCLE:
            // Second loop: Counter-Clockwise sweeping circle (accumulated delta returns to 0)
            // Right (outer) wheel runs continuous; Left (inner) wheel pulses to trace sweeping arc
            cycle_pos = test_timer % FIG8_INNER_PULSE_PER;
            Set_Right_Motor_Forward(PWM_DRIVE_RIGHT);
            if (cycle_pos < FIG8_INNER_PULSE_ON)
            {
                Set_Left_Motor_Forward(PWM_DRIVE_LEFT);
            }
            else
            {
                Set_Left_Motor_Forward(WHEEL_OFF);
            }

            if (fig8_accum_deg <= 0)
            {
                All_Motors_Off();
                figure8_state = FIG8_COMPLETE;
                Stop_Active_Test_Mode();
                display_changed = TRUE;
            }
            break;

        case FIG8_COMPLETE:
        default:
            All_Motors_Off();
            Stop_Active_Test_Mode();
            break;
    }
}

//==============================================================================
// MODE 6: Precision Closed-Loop Agility & Stunt Showcase
// Showcases full multi-sensor, multi-voltage capabilities:
// 1. High-Speed Straight Sprint (using calibrated High Trim R53 at 6V)
// 2. High-Torque Damped 180 Snap Turnaround
// 3. Return Sprint
// 4. Closed-Loop Slalom S-Curve (+/-60 deg dynamic yaw heading sweep)
// 5. 360 Victory Pirouette with LED Celebration
//==============================================================================
void Start_Test_Mode_6_Showcase(void)
{
    All_Motors_Off();
    Emitter_Off();
    P2OUT |= DAC_ENB;
    Set_DAC_Target(DAC_TARGET_6V); // Fast sprint voltage

    if (bno055_present)
    {
        showcase_target_heading = BNO055_Get_Heading_Degrees();
    }
    else
    {
        showcase_target_heading = 0;
    }

    showcase_stage = SHOWCASE_STAGE_SPRINT;
    showcase_sub_timer = 0;
    test_timer = 0;
    mode_last_ticks = time_ticks_5ms;

    display_changed = TRUE;
}

void Run_Test_Mode_6_Showcase(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;
    int current_h;
    int error;

    if (elapsed == 0)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;
    showcase_sub_timer += elapsed;

    if (bno055_present && ((test_timer & 0x03) == 0))
    {
        current_h = BNO055_Get_Heading_Degrees();
    }
    else
    {
        current_h = bno055_current_heading;
    }

    switch (showcase_stage)
    {
        case SHOWCASE_STAGE_SPRINT:
            // Stage 1: Fast straight sprint for 1.2 seconds at 6.2V using calibrated High Trim (R53)
            Set_DAC_Target(DAC_TARGET_6V);
            Move_Forward(PWM_FULL, PWM_FULL - trim_high_val);

            if (showcase_sub_timer >= 240) // 1.2s
            {
                All_Motors_Off();
                showcase_stage = SHOWCASE_STAGE_SNAP180;
                showcase_sub_timer = 0;
                // Target: turn 180 degrees from origin
                showcase_target_heading = current_h + 180;
                if (showcase_target_heading >= 360)
                {
                    showcase_target_heading -= 360;
                }
                display_changed = TRUE;
            }
            break;

        case SHOWCASE_STAGE_SNAP180:
            // Stage 2: Precision closed-loop damped 180 turnaround
            error = PID_Compute_Heading_Error(showcase_target_heading, current_h);
            if (Execute_Damped_Pivot_Turn(error, 1, &showcase_sub_timer) || (showcase_sub_timer >= TIME_2_SEC))
            {
                All_Motors_Off();
                showcase_stage = SHOWCASE_STAGE_RETURN;
                showcase_sub_timer = 0;
                display_changed = TRUE;
            }
            break;

        case SHOWCASE_STAGE_RETURN:
            // Stage 3: Return sprint for 1.2 seconds
            Set_DAC_Target(DAC_TARGET_6V);
            Move_Forward(PWM_FULL, PWM_FULL - trim_high_val);

            if (showcase_sub_timer >= 240)
            {
                All_Motors_Off();
                showcase_stage = SHOWCASE_STAGE_SLALOM1;
                showcase_sub_timer = 0;
                showcase_target_heading = current_h + 60;
                if (showcase_target_heading >= 360)
                {
                    showcase_target_heading -= 360;
                }
                display_changed = TRUE;
            }
            break;

        case SHOWCASE_STAGE_SLALOM1:
            // Stage 4a: Dynamic +60 deg slalom turn
            error = PID_Compute_Heading_Error(showcase_target_heading, current_h);
            if (Execute_Damped_Pivot_Turn(error, 1, &showcase_sub_timer) || (showcase_sub_timer >= TIME_1_SEC))
            {
                All_Motors_Off();
                showcase_stage = SHOWCASE_STAGE_SLALOM2;
                showcase_sub_timer = 0;
                showcase_target_heading = (current_h - 120);
                if (showcase_target_heading < 0) showcase_target_heading += 360;
                display_changed = TRUE;
            }
            break;

        case SHOWCASE_STAGE_SLALOM2:
            // Stage 4b: Dynamic -120 deg counter-slalom turn
            error = PID_Compute_Heading_Error(showcase_target_heading, current_h);
            if (Execute_Damped_Pivot_Turn(error, 1, &showcase_sub_timer) || (showcase_sub_timer >= TIME_1_SEC))
            {
                All_Motors_Off();
                showcase_stage = SHOWCASE_STAGE_SPIN360;
                showcase_sub_timer = 0;
                display_changed = TRUE;
            }
            break;

        case SHOWCASE_STAGE_SPIN360:
            // Stage 5: 360 victory pirouette at cruise speed
            Set_DAC_Target(DAC_CRUISE_VALUE);
            Spin_Clockwise(PWM_FULL, PWM_FULL);
            P1OUT ^= RED_LED; // Strobe red LED

            if (showcase_sub_timer >= 180) // ~0.9s spin
            {
                All_Motors_Off();
                P1OUT &= ~RED_LED;
                showcase_stage = SHOWCASE_STAGE_DONE;
                Stop_Active_Test_Mode();
                display_changed = TRUE;
            }
            break;

        case SHOWCASE_STAGE_DONE:
        default:
            All_Motors_Off();
            Stop_Active_Test_Mode();
            break;
    }
}

//==============================================================================
// Test Mode 7: VL53L0X Time-of-Flight Live Distance & Diagnostics
//==============================================================================
void Start_Test_Mode_7_TOF(void)
{
    All_Motors_Off();
    Emitter_Off();
    test_timer = 0;
    mode_last_ticks = time_ticks_5ms;
    display_changed = TRUE;
}

void Run_Test_Mode_7_TOF(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;

    if (elapsed == 0)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;

    // Poll distance every ~100ms (20 ticks)
    if (test_timer >= 20)
    {
        test_timer = 0;
        if (vl53l0x_present)
        {
            VL53L0X_Read_Distance_mm();
        }
        else
        {
            Init_VL53L0X();
        }
        display_changed = TRUE;
    }
}

//==============================================================================
// Test Mode 8: PMW3901 Optical Flow (X,Y) Live Odometry
//==============================================================================
void Start_Test_Mode_8_Flow(void)
{
    All_Motors_Off();
    Emitter_Off();
    test_timer = 0;
    mode_last_ticks = time_ticks_5ms;
    display_changed = TRUE;
}

void Run_Test_Mode_8_Flow(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;

    if (elapsed == 0)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;

    // Poll optical flow displacement every ~25ms (5 ticks)
    if (test_timer >= 5)
    {
        test_timer = 0;
        if (flow_sensor_present)
        {
            Flow_Update_Odometry();
        }
        else
        {
            Init_Flow_Sensor();
        }
        display_changed = TRUE;
    }
}

//==============================================================================
// Test Mode Display Telemetry
//==============================================================================
static unsigned int Get_Start_Delay_Remaining_Tenths(void)
{
    unsigned int remaining;
    if (mode_start_delay_timer >= TIME_2_5_SEC)
    {
        remaining = 0;
    }
    else
    {
        remaining = TIME_2_5_SEC - mode_start_delay_timer;
    }
    return TICKS_5MS_TO_TENTHS(remaining);
}

void Test_Modes_Process_Display(void)
{
    unsigned char mode = test_mode_running ? current_test_mode : Get_Selected_Test_Mode();
    unsigned char sys_cal = 0;
    unsigned char gyr_cal = 0;
    unsigned char acc_cal = 0;
    unsigned char mag_cal = 0;
    int yaw_rate;

    switch (mode)
    {
        case TEST_MODE_PROJECT_8:
            Project8_Process_Display();
            return;

        case TEST_MODE_HW_8:
            Homework8_Process_Display();
            return;

        case TEST_MODE_IMU_DIAG:
            if (!bno055_present)
            {
                strcpy(display_line[LINE_1], "IMU: NOT-F");
                display_line[LINE_2][0] = 'I';
                display_line[LINE_2][1] = 'D';
                display_line[LINE_2][2] = ':';
                display_line[LINE_2][3] = '0';
                display_line[LINE_2][4] = 'x';
                Format_4Digits_At(display_line[LINE_2], 5, (unsigned int)bno055_chip_id);
                display_line[LINE_2][9] = ' ';
                display_line[LINE_2][10] = '\0';
                strcpy(display_line[LINE_3], "CHK P20/34");
                strcpy(display_line[LINE_4], "PULLUPS OK");
            }
            else
            {
                strcpy(display_line[LINE_1], "IMU: OK A0");

                // Line 2: Heading
                display_line[LINE_2][0] = 'H';
                display_line[LINE_2][1] = 'D';
                display_line[LINE_2][2] = 'G';
                display_line[LINE_2][3] = ':';
                display_line[LINE_2][4] = ' ';
                Format_4Digits_At(display_line[LINE_2], 5, (unsigned int)bno055_current_heading);
                display_line[LINE_2][9] = 'D';
                display_line[LINE_2][10] = '\0';

                // Line 3: Yaw rate
                yaw_rate = bno055_current_yaw_rate;
                display_line[LINE_3][0] = 'Y';
                display_line[LINE_3][1] = 'A';
                display_line[LINE_3][2] = 'W';
                display_line[LINE_3][3] = ':';
                if (yaw_rate < 0)
                {
                    display_line[LINE_3][4] = '-';
                    yaw_rate = -yaw_rate;
                }
                else
                {
                    display_line[LINE_3][4] = '+';
                }
                Format_4Digits_At(display_line[LINE_3], 5, (unsigned int)yaw_rate);
                display_line[LINE_3][9] = ' ';
                display_line[LINE_3][10] = '\0';

                // Line 4: Calibration status
                BNO055_Get_Calib_Status(&sys_cal, &gyr_cal, &acc_cal, &mag_cal);
                display_line[LINE_4][0] = 'S';
                display_line[LINE_4][1] = ':';
                display_line[LINE_4][2] = (char)('0' + sys_cal);
                display_line[LINE_4][3] = ' ';
                display_line[LINE_4][4] = 'G';
                display_line[LINE_4][5] = ':';
                display_line[LINE_4][6] = (char)('0' + gyr_cal);
                display_line[LINE_4][7] = ' ';
                display_line[LINE_4][8] = ' ';
                display_line[LINE_4][9] = ' ';
                display_line[LINE_4][10] = '\0';
            }
            break;

        case TEST_MODE_CIRCLE_IMU:
            if (mode_in_start_delay)
            {
                strcpy(display_line[LINE_1], "START DELAY");
                strcpy(display_line[LINE_2], "STAND CLEAR");
                strcpy(display_line[LINE_3], "COUNTDOWN: ");
                Format_Timer_Line(display_line[LINE_4], Get_Start_Delay_Remaining_Tenths());
            }
            else if (!test_mode_running)
            {
                strcpy(display_line[LINE_1], "MODE 1:CIR");
                switch (mode1_shape_idx)
                {
                    case INSCRIBED_SHAPE_TRIANGLE:
                        strcpy(display_line[LINE_2], "SHP: TRIAN");
                        break;
                    case INSCRIBED_SHAPE_SQUARE:
                        strcpy(display_line[LINE_2], "SHP: SQUAR");
                        break;
                    case INSCRIBED_SHAPE_HEXAGON:
                        strcpy(display_line[LINE_2], "SHP: HEXAG");
                        break;
                    case INSCRIBED_SHAPE_OCTAGON:
                    default:
                        strcpy(display_line[LINE_2], "SHP: OCTAG");
                        break;
                }
                strcpy(display_line[LINE_3], "SW2: CHG-S");
                strcpy(display_line[LINE_4], "SW1: START");
            }
            else
            {
                strcpy(display_line[LINE_1], "CIR->POLY ");
                switch (mode1_state)
                {
                    case MODE1_STATE_WAIT_START:
                        strcpy(display_line[LINE_2], "WAIT START");
                        break;
                    case MODE1_STATE_INTERCEPT:
                    case MODE1_STATE_BRAKE_PULSE:
                        strcpy(display_line[LINE_2], "INTERCEPT ");
                        break;
                    case MODE1_STATE_WAIT_AT_LINE:
                    case MODE1_STATE_TURNING_INIT:
                    case MODE1_STATE_STEP_OUTER:
                    case MODE1_STATE_STEP_INNER:
                        strcpy(display_line[LINE_2], "ALIGN LINE");
                        break;
                    case MODE1_STATE_TANGENT_VERIFY:
                        strcpy(display_line[LINE_2], "LOCK TANGN");
                        break;
                    case MODE1_STATE_CIRCLE_LAP1:
                        strcpy(display_line[LINE_2], "LAP 1:CIRC");
                        break;
                    case MODE1_STATE_ENTRY_TURN:
                        strcpy(display_line[LINE_2], "TURN INWARD");
                        break;
                    case MODE1_STATE_CHORD_DRIVE:
                        display_line[LINE_2][0] = 'C';
                        display_line[LINE_2][1] = 'H';
                        display_line[LINE_2][2] = 'O';
                        display_line[LINE_2][3] = 'R';
                        display_line[LINE_2][4] = 'D';
                        display_line[LINE_2][5] = ' ';
                        display_line[LINE_2][6] = (char)('1' + mode1_side_count);
                        display_line[LINE_2][7] = '/';
                        display_line[LINE_2][8] = (char)('0' + Get_Mode1_Total_Sides());
                        display_line[LINE_2][9] = ' ';
                        display_line[LINE_2][10] = '\0';
                        break;
                    case MODE1_STATE_VERTEX_TURN:
                        strcpy(display_line[LINE_2], "TURN VERTEX");
                        break;
                    case MODE1_STATE_COMPLETE:
                    default:
                        strcpy(display_line[LINE_2], "FINISHED  ");
                        break;
                }
                display_line[LINE_3][0] = 'H';
                display_line[LINE_3][1] = 'D';
                display_line[LINE_3][2] = 'G';
                display_line[LINE_3][3] = ':';
                Format_4Digits_At(display_line[LINE_3], 4, (unsigned int)bno055_current_heading);
                display_line[LINE_3][8] = ' ';
                display_line[LINE_3][9] = ' ';
                display_line[LINE_3][10] = '\0';
                Format_Timer_Line(display_line[LINE_4], TICKS_5MS_TO_TENTHS(test_timer));
            }
            break;

        case TEST_MODE_STRAIGHT_CALIB:
            if (mode_in_start_delay)
            {
                strcpy(display_line[LINE_1], "START DELAY");
                strcpy(display_line[LINE_2], "STAND CLEAR");
                strcpy(display_line[LINE_3], "COUNTDOWN: ");
                Format_Timer_Line(display_line[LINE_4], Get_Start_Delay_Remaining_Tenths());
            }
            else if (!test_mode_running)
            {
                if (straight_calib_speed_idx == STRAIGHT_SPEED_REPORT)
                {
                    strcpy(display_line[LINE_1], "TRIM REPT ");

                    // Line 2: Low Speed Trim
                    display_line[LINE_2][0] = 'L';
                    display_line[LINE_2][1] = 'O';
                    display_line[LINE_2][2] = ':';
                    display_line[LINE_2][3] = trim_low_side;
                    display_line[LINE_2][4] = '-';
                    Format_4Digits_At(display_line[LINE_2], 5, trim_low_val);
                    display_line[LINE_2][9] = ' ';
                    display_line[LINE_2][10] = '\0';

                    // Line 3: Med Speed Trim
                    display_line[LINE_3][0] = 'M';
                    display_line[LINE_3][1] = 'D';
                    display_line[LINE_3][2] = ':';
                    display_line[LINE_3][3] = trim_med_side;
                    display_line[LINE_3][4] = '-';
                    Format_4Digits_At(display_line[LINE_3], 5, trim_med_val);
                    display_line[LINE_3][9] = ' ';
                    display_line[LINE_3][10] = '\0';

                    // Line 4: High Speed Trim
                    display_line[LINE_4][0] = 'H';
                    display_line[LINE_4][1] = 'I';
                    display_line[LINE_4][2] = ':';
                    display_line[LINE_4][3] = trim_high_side;
                    display_line[LINE_4][4] = '-';
                    Format_4Digits_At(display_line[LINE_4], 5, trim_high_val);
                    display_line[LINE_4][9] = ' ';
                    display_line[LINE_4][10] = '\0';
                }
                else if (mode2_cal_state == MODE2_STATE_DONE)
                {
                    unsigned int l_trm = (mode2_current_trim < 0) ? (unsigned int)(-mode2_current_trim) : 0;
                    unsigned int r_trm = (mode2_current_trim >= 0) ? (unsigned int)mode2_current_trim : 0;

                    strcpy(display_line[LINE_1], "TRIM DONE ");
                    strcpy(display_line[LINE_2], "L-TRM:    ");
                    Format_4Digits_At(display_line[LINE_2], 6, l_trm);
                    display_line[LINE_2][10] = '\0';

                    strcpy(display_line[LINE_3], "R-TRM:    ");
                    Format_4Digits_At(display_line[LINE_3], 6, r_trm);
                    display_line[LINE_3][10] = '\0';

                    strcpy(display_line[LINE_4], "SW1:RERUN ");
                }
                else
                {
                    strcpy(display_line[LINE_1], "TRIM CALIB");
                    if (straight_calib_speed_idx == STRAIGHT_SPEED_LOW)
                    {
                        strcpy(display_line[LINE_2], "CALIB: LOW");
                        display_line[LINE_3][0] = 'T';
                        display_line[LINE_3][1] = 'R';
                        display_line[LINE_3][2] = 'M';
                        display_line[LINE_3][3] = ':';
                        display_line[LINE_3][4] = trim_low_side;
                        Format_4Digits_At(display_line[LINE_3], 5, trim_low_val);
                        display_line[LINE_3][9] = ' ';
                        display_line[LINE_3][10] = '\0';
                    }
                    else if (straight_calib_speed_idx == STRAIGHT_SPEED_MED)
                    {
                        strcpy(display_line[LINE_2], "CALIB: MED");
                        display_line[LINE_3][0] = 'T';
                        display_line[LINE_3][1] = 'R';
                        display_line[LINE_3][2] = 'M';
                        display_line[LINE_3][3] = ':';
                        display_line[LINE_3][4] = trim_med_side;
                        Format_4Digits_At(display_line[LINE_3], 5, trim_med_val);
                        display_line[LINE_3][9] = ' ';
                        display_line[LINE_3][10] = '\0';
                    }
                    else
                    {
                        strcpy(display_line[LINE_2], "CALIB: HIGH");
                        display_line[LINE_3][0] = 'T';
                        display_line[LINE_3][1] = 'R';
                        display_line[LINE_3][2] = 'M';
                        display_line[LINE_3][3] = ':';
                        display_line[LINE_3][4] = trim_high_side;
                        Format_4Digits_At(display_line[LINE_3], 5, trim_high_val);
                        display_line[LINE_3][9] = ' ';
                        display_line[LINE_3][10] = '\0';
                    }
                    strcpy(display_line[LINE_4], "SW1: RUN  ");
                }
            }
            else
            {
                if (mode2_cal_state == MODE2_STATE_PAUSE_ADJUST)
                {
                    strcpy(display_line[LINE_1], "ADJUSTING ");
                }
                else
                {
                    strcpy(display_line[LINE_1], "PASS  /3  ");
                    display_line[LINE_1][5] = (char)('0' + mode2_pass_num);
                }
                display_line[LINE_2][0] = 'H';
                display_line[LINE_2][1] = 'D';
                display_line[LINE_2][2] = 'G';
                display_line[LINE_2][3] = ':';
                Format_4Digits_At(display_line[LINE_2], 4, (unsigned int)bno055_current_heading);
                display_line[LINE_2][8] = ' ';
                display_line[LINE_2][9] = ' ';
                display_line[LINE_2][10] = '\0';

                display_line[LINE_3][0] = 'T';
                display_line[LINE_3][1] = 'R';
                display_line[LINE_3][2] = 'M';
                display_line[LINE_3][3] = ':';
                display_line[LINE_3][4] = (mode2_current_trim >= 0) ? 'R' : 'L';
                Format_4Digits_At(display_line[LINE_3], 5, (mode2_current_trim >= 0) ? (unsigned int)mode2_current_trim : (unsigned int)(-mode2_current_trim));
                display_line[LINE_3][9] = ' ';
                display_line[LINE_3][10] = '\0';
                Format_Timer_Line(display_line[LINE_4], TICKS_5MS_TO_TENTHS(mode2_sub_timer));
            }
            break;

        case TEST_MODE_VOLTAGE_CALIB:
            if (mode_in_start_delay)
            {
                strcpy(display_line[LINE_1], "START DELAY");
                strcpy(display_line[LINE_2], "STAND CLEAR");
                strcpy(display_line[LINE_3], "COUNTDOWN: ");
                Format_Timer_Line(display_line[LINE_4], Get_Start_Delay_Remaining_Tenths());
                break;
            }

            switch (min_spd_cal_state)
            {
                case MIN_SPD_STATE_IDLE:
                    strcpy(display_line[LINE_1], "MODE 3:MIN");
                    strcpy(display_line[LINE_2], "MIN SPD CAL");
                    strcpy(display_line[LINE_3], "SW2: TEST ");
                    strcpy(display_line[LINE_4], "SW1: START");
                    break;

                case MIN_SPD_STATE_DELAY_LEFT:
                    strcpy(display_line[LINE_1], "LEFT WHEEL");
                    strcpy(display_line[LINE_2], "SETTLING...");
                    strcpy(display_line[LINE_3], "YAW STABLE");
                    strcpy(display_line[LINE_4], "WAIT START");
                    break;

                case MIN_SPD_STATE_RAMP_LEFT:
                    strcpy(display_line[LINE_1], "TEST: LEFT");
                    display_line[LINE_2][0] = 'D';
                    display_line[LINE_2][1] = 'A';
                    display_line[LINE_2][2] = 'C';
                    display_line[LINE_2][3] = ':';
                    display_line[LINE_2][4] = ' ';
                    Format_4Digits_At(display_line[LINE_2], 5, min_cal_current_dac);
                    display_line[LINE_2][9] = ' ';
                    display_line[LINE_2][10] = '\0';

                    Format_DAC_Voltage(display_line[LINE_3], min_cal_current_dac);
                    strcpy(display_line[LINE_4], "SW1: LATCH");
                    break;

                case MIN_SPD_STATE_PAUSE_RIGHT:
                    strcpy(display_line[LINE_1], "L-OK! PAUSE");
                    display_line[LINE_2][0] = 'L';
                    display_line[LINE_2][1] = ':';
                    Format_4Digits_At(display_line[LINE_2], 2, min_dac_left);
                    display_line[LINE_2][6] = ' ';
                    display_line[LINE_2][7] = ' ';
                    display_line[LINE_2][8] = ' ';
                    display_line[LINE_2][9] = ' ';
                    display_line[LINE_2][10] = '\0';
                    strcpy(display_line[LINE_3], "NEXT:RIGHT");
                    strcpy(display_line[LINE_4], "PREPARING ");
                    break;

                case MIN_SPD_STATE_DELAY_RIGHT:
                    strcpy(display_line[LINE_1], "RIGHT WHEEL");
                    strcpy(display_line[LINE_2], "SETTLING...");
                    strcpy(display_line[LINE_3], "YAW STABLE");
                    strcpy(display_line[LINE_4], "WAIT START");
                    break;

                case MIN_SPD_STATE_RAMP_RIGHT:
                    strcpy(display_line[LINE_1], "TEST: RIGHT");
                    display_line[LINE_2][0] = 'D';
                    display_line[LINE_2][1] = 'A';
                    display_line[LINE_2][2] = 'C';
                    display_line[LINE_2][3] = ':';
                    display_line[LINE_2][4] = ' ';
                    Format_4Digits_At(display_line[LINE_2], 5, min_cal_current_dac);
                    display_line[LINE_2][9] = ' ';
                    display_line[LINE_2][10] = '\0';

                    Format_DAC_Voltage(display_line[LINE_3], min_cal_current_dac);
                    strcpy(display_line[LINE_4], "SW1: LATCH");
                    break;

                case MIN_SPD_STATE_TESTING_PULSE:
                    strcpy(display_line[LINE_1], "TEST PULSE");
                    display_line[LINE_2][0] = 'D';
                    display_line[LINE_2][1] = 'A';
                    display_line[LINE_2][2] = 'C';
                    display_line[LINE_2][3] = ':';
                    display_line[LINE_2][4] = ' ';
                    Format_4Digits_At(display_line[LINE_2], 5, min_motion_dac_count);
                    display_line[LINE_2][9] = ' ';
                    display_line[LINE_2][10] = '\0';

                    Format_DAC_Voltage(display_line[LINE_3], min_motion_dac_count);
                    strcpy(display_line[LINE_4], "RUNNING...");
                    break;

                case MIN_SPD_STATE_FOUND:
                    strcpy(display_line[LINE_1], "MIN SPD OK");

                    // Line 2: L-DAC:xxxx (exact 10 chars)
                    strcpy(display_line[LINE_2], "L-DAC:    ");
                    Format_4Digits_At(display_line[LINE_2], 6, min_dac_left);
                    display_line[LINE_2][10] = '\0';

                    // Line 3: R-DAC:xxxx (exact 10 chars)
                    strcpy(display_line[LINE_3], "R-DAC:    ");
                    Format_4Digits_At(display_line[LINE_3], 6, min_dac_right);
                    display_line[LINE_3][10] = '\0';

                    // Line 4: ~x.xV  SW1 (exact 10 chars)
                    Format_DAC_Voltage(display_line[LINE_4], min_motion_dac_count);
                    display_line[LINE_4][5] = ' ';
                    display_line[LINE_4][6] = ' ';
                    display_line[LINE_4][7] = 'S';
                    display_line[LINE_4][8] = 'W';
                    display_line[LINE_4][9] = '1';
                    display_line[LINE_4][10] = '\0';
                    break;

                case MIN_SPD_STATE_SAVED:
                default:
                    strcpy(display_line[LINE_1], "SAVED OK! ");
                    strcpy(display_line[LINE_2], "LOW SPEED ");
                    strcpy(display_line[LINE_3], "UPDATED   ");
                    strcpy(display_line[LINE_4], "SW1: DONE ");
                    break;
            }
            break;

        case TEST_MODE_TURNTABLE:
            if (mode_in_start_delay)
            {
                strcpy(display_line[LINE_1], "START DELAY");
                strcpy(display_line[LINE_2], "STAND CLEAR");
                strcpy(display_line[LINE_3], "COUNTDOWN: ");
                Format_Timer_Line(display_line[LINE_4], Get_Start_Delay_Remaining_Tenths());
            }
            else if (!test_mode_running)
            {
                strcpy(display_line[LINE_1], "MODE 4:SPN");
                display_line[LINE_2][0] = 'T';
                display_line[LINE_2][1] = 'G';
                display_line[LINE_2][2] = 'T';
                display_line[LINE_2][3] = ':';
                display_line[LINE_2][4] = ' ';
                Format_4Digits_At(display_line[LINE_2], 5, turntable_target_deg);
                display_line[LINE_2][9] = 'D';
                display_line[LINE_2][10] = '\0';

                strcpy(display_line[LINE_3], "SW2: CHG-A");
                strcpy(display_line[LINE_4], "SW1: START");
            }
            else
            {
                strcpy(display_line[LINE_1], "TURNTABLE ");
                display_line[LINE_2][0] = 'T';
                display_line[LINE_2][1] = 'G';
                display_line[LINE_2][2] = 'T';
                display_line[LINE_2][3] = ':';
                Format_4Digits_At(display_line[LINE_2], 4, turntable_target_deg);
                display_line[LINE_2][8] = ' ';
                display_line[LINE_2][9] = ' ';
                display_line[LINE_2][10] = '\0';

                display_line[LINE_3][0] = 'T';
                display_line[LINE_3][1] = 'U';
                display_line[LINE_3][2] = 'R';
                display_line[LINE_3][3] = 'N';
                display_line[LINE_3][4] = ':';
                Format_4Digits_At(display_line[LINE_3], 5, (unsigned int)turntable_accum_deg);
                display_line[LINE_3][9] = ' ';
                display_line[LINE_3][10] = '\0';
                Format_Timer_Line(display_line[LINE_4], TICKS_5MS_TO_TENTHS(test_timer));
            }
            break;

        case TEST_MODE_FIGURE8:
            if (!test_mode_running)
            {
                strcpy(display_line[LINE_1], "MODE 5:FIG");
                strcpy(display_line[LINE_2], "FIGURE 8  ");
                strcpy(display_line[LINE_3], "IMU CW/CCW");
                strcpy(display_line[LINE_4], "SW1: START");
            }
            else
            {
                strcpy(display_line[LINE_1], "FIGURE 8  ");
                switch (figure8_state)
                {
                    case FIG8_CW_CIRCLE:
                        strcpy(display_line[LINE_2], "PHASE 1:CW");
                        break;
                    case FIG8_CROSSOVER:
                        strcpy(display_line[LINE_2], "CROSSOVER ");
                        break;
                    case FIG8_CCW_CIRCLE:
                        strcpy(display_line[LINE_2], "PHAS 2:CCW");
                        break;
                    case FIG8_COMPLETE:
                    default:
                        strcpy(display_line[LINE_2], "COMPLETE  ");
                        break;
                }
                display_line[LINE_3][0] = 'H';
                display_line[LINE_3][1] = 'D';
                display_line[LINE_3][2] = 'G';
                display_line[LINE_3][3] = ':';
                Format_4Digits_At(display_line[LINE_3], 4, (unsigned int)bno055_current_heading);
                display_line[LINE_3][8] = ' ';
                display_line[LINE_3][9] = ' ';
                display_line[LINE_3][10] = '\0';
                Format_Timer_Line(display_line[LINE_4], TICKS_5MS_TO_TENTHS(test_timer));
            }
            break;

        case TEST_MODE_AGILITY_SHOWCASE:
            if (mode_in_start_delay)
            {
                strcpy(display_line[LINE_1], "START DELAY");
                strcpy(display_line[LINE_2], "STAND CLEAR");
                strcpy(display_line[LINE_3], "COUNTDOWN: ");
                Format_Timer_Line(display_line[LINE_4], Get_Start_Delay_Remaining_Tenths());
            }
            else if (!test_mode_running)
            {
                strcpy(display_line[LINE_1], "MODE 6:AGL");
                strcpy(display_line[LINE_2], "SHOWCASE  ");
                strcpy(display_line[LINE_3], "STUNT DEMO");
                strcpy(display_line[LINE_4], "SW1: START");
            }
            else
            {
                strcpy(display_line[LINE_1], "AGILITY DEM");
                switch (showcase_stage)
                {
                    case SHOWCASE_STAGE_SPRINT:
                        strcpy(display_line[LINE_2], "1. SPRINT ");
                        break;
                    case SHOWCASE_STAGE_SNAP180:
                        strcpy(display_line[LINE_2], "2. SNAP180");
                        break;
                    case SHOWCASE_STAGE_RETURN:
                        strcpy(display_line[LINE_2], "3. RETURN ");
                        break;
                    case SHOWCASE_STAGE_SLALOM1:
                        strcpy(display_line[LINE_2], "4. SLALOM+");
                        break;
                    case SHOWCASE_STAGE_SLALOM2:
                        strcpy(display_line[LINE_2], "5. SLALOM-");
                        break;
                    case SHOWCASE_STAGE_SPIN360:
                        strcpy(display_line[LINE_2], "6. PIROUET");
                        break;
                    case SHOWCASE_STAGE_DONE:
                    default:
                        strcpy(display_line[LINE_2], "FINISHED  ");
                        break;
                }
                display_line[LINE_3][0] = 'H';
                display_line[LINE_3][1] = 'D';
                display_line[LINE_3][2] = 'G';
                display_line[LINE_3][3] = ':';
                Format_4Digits_At(display_line[LINE_3], 4, (unsigned int)bno055_current_heading);
                display_line[LINE_3][8] = ' ';
                display_line[LINE_3][9] = ' ';
                display_line[LINE_3][10] = '\0';
                Format_Timer_Line(display_line[LINE_4], TICKS_5MS_TO_TENTHS(test_timer));
            }
            break;

        case TEST_MODE_TOF_DIAG:
            strcpy(display_line[LINE_1], "TOF RANGE ");
            if (!vl53l0x_present)
            {
                strcpy(display_line[LINE_2], "NO SENSOR ");
                strcpy(display_line[LINE_3], "ADDR: 0x29");
                strcpy(display_line[LINE_4], "CHECK WIRE");
            }
            else
            {
                display_line[LINE_2][0] = 'D';
                display_line[LINE_2][1] = 'I';
                display_line[LINE_2][2] = 'S';
                display_line[LINE_2][3] = 'T';
                display_line[LINE_2][4] = ':';
                Format_4Digits_At(display_line[LINE_2], 5, vl53l0x_last_distance_mm);
                display_line[LINE_2][9] = 'm';
                display_line[LINE_2][10] = '\0';

                if (vl53l0x_range_status == VL53L0X_RANGE_VALID)
                {
                    strcpy(display_line[LINE_3], "STAT: OK  ");
                }
                else
                {
                    strcpy(display_line[LINE_3], "OUT RANGE ");
                }
                strcpy(display_line[LINE_4], "SW2: STOP ");
            }
            break;

        case TEST_MODE_FLOW_DIAG:
        default:
            strcpy(display_line[LINE_1], "FLOW TRACK");
            if (!flow_sensor_present)
            {
                strcpy(display_line[LINE_2], "NO SENSOR ");
                strcpy(display_line[LINE_3], "ADDR: 0x30");
                strcpy(display_line[LINE_4], "CHECK WIRE");
            }
            else
            {
                // Format X displacement
                display_line[LINE_2][0] = 'X';
                display_line[LINE_2][1] = ':';
                display_line[LINE_2][2] = (flow_accum_x >= 0) ? '+' : '-';
                Format_4Digits_At(display_line[LINE_2], 3, (unsigned int)(flow_accum_x >= 0 ? flow_accum_x : -flow_accum_x));
                display_line[LINE_2][7] = ' ';
                display_line[LINE_2][8] = 'd';
                {
                    unsigned int abs_dx = (unsigned int)(flow_delta_x >= 0 ? flow_delta_x : -flow_delta_x);
                    while (abs_dx >= 10) { abs_dx -= 10; }
                    display_line[LINE_2][9] = (char)('0' + abs_dx);
                }
                display_line[LINE_2][10] = '\0';

                // Format Y displacement
                display_line[LINE_3][0] = 'Y';
                display_line[LINE_3][1] = ':';
                display_line[LINE_3][2] = (flow_accum_y >= 0) ? '+' : '-';
                Format_4Digits_At(display_line[LINE_3], 3, (unsigned int)(flow_accum_y >= 0 ? flow_accum_y : -flow_accum_y));
                display_line[LINE_3][7] = ' ';
                display_line[LINE_3][8] = 'd';
                {
                    unsigned int abs_dy = (unsigned int)(flow_delta_y >= 0 ? flow_delta_y : -flow_delta_y);
                    while (abs_dy >= 10) { abs_dy -= 10; }
                    display_line[LINE_3][9] = (char)('0' + abs_dy);
                }
                display_line[LINE_3][10] = '\0';

                strcpy(display_line[LINE_4], "SW1: ZERO ");
            }
            break;
    }
    display_changed = TRUE;
}
