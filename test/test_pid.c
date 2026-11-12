//==============================================================================
// File Name: test_pid.c
// Description: Unit tests for BNO055 closed-loop PID heading controller.
//==============================================================================

#include "test/test_framework.h"
#include "Include/macros.h"
#include "Include/bno055.h"

void test_pid_heading_error_normalization(void)
{
    TEST_CASE("PID Heading Error Normalization");

    // Standard cases within +/- 180
    ASSERT_EQ(PID_Compute_Heading_Error(100, 90), 10);
    ASSERT_EQ(PID_Compute_Heading_Error(90, 100), -10);
    ASSERT_EQ(PID_Compute_Heading_Error(180, 180), 0);

    // Boundary wrap-around across 0 / 360 degree mark
    // Target 10 deg, Current 350 deg -> Error is +20 deg (turn right)
    ASSERT_EQ(PID_Compute_Heading_Error(10, 350), 20);
    // Target 350 deg, Current 10 deg -> Error is -20 deg (turn left)
    ASSERT_EQ(PID_Compute_Heading_Error(350, 10), -20);

    // Exact 180 degree boundary
    ASSERT_EQ(PID_Compute_Heading_Error(180, 0), 180);
    ASSERT_EQ(PID_Compute_Heading_Error(0, 180), -180);

    // Wrap-around with multiple turns (e.g. 720 deg overshoot)
    ASSERT_EQ(PID_Compute_Heading_Error(730, 0), 10);
    ASSERT_EQ(PID_Compute_Heading_Error(0, 730), -10);

    TEST_PASS();
}

void test_pid_proportional_response(void)
{
    TEST_CASE("PID Proportional Component");

    PID_Controller_t pid;
    // Kp = 4, Ki = 0, Kd = 0, Limits = +/- 400
    // Formula: output = p_term + i_term + d_term
    // With error = 10, p_term = 4 * 10 = 40. Output = 40.
    PID_Init(&pid, 4, 0, 0, -400, 400);

    int out = PID_Compute(&pid, 10);
    ASSERT_EQ(out, 40);

    // Error = -20, p_term = -80. Output = -80.
    out = PID_Compute(&pid, -20);
    ASSERT_EQ(out, -80);

    // Zero error -> Zero output
    out = PID_Compute(&pid, 0);
    ASSERT_EQ(out, 0);

    TEST_PASS();
}

void test_pid_integral_windup_clamping(void)
{
    TEST_CASE("PID Integral Windup Clamping");

    PID_Controller_t pid;
    // Kp = 0, Ki = 16, Kd = 0, Limits = +/- 600
    // Integral should accumulate error, but clamp at PID_INTEGRAL_MAX (500)
    PID_Init(&pid, 0, 16, 0, -600, 600);

    // Inject 10 consecutive errors of +100
    for (int i = 0; i < 10; i++)
    {
        PID_Compute(&pid, 100);
    }

    // Integral must be clamped to exactly PID_INTEGRAL_MAX (500)
    ASSERT_EQ(pid.integral, PID_INTEGRAL_MAX);

    // With Ki = 16: i_term = ((long)16 * 500) >> 4 = 500. Output = 500.
    int out = PID_Compute(&pid, 0);
    ASSERT_EQ(out, 500);

    // Test negative windup clamp at -500
    for (int i = 0; i < 20; i++)
    {
        PID_Compute(&pid, -100);
    }
    ASSERT_EQ(pid.integral, -PID_INTEGRAL_MAX);

    TEST_PASS();
}

void test_pid_derivative_damping(void)
{
    TEST_CASE("PID Derivative Damping");

    PID_Controller_t pid;
    // Kp = 0, Ki = 0, Kd = 4, Limits = +/- 400
    PID_Init(&pid, 0, 0, 4, -400, 400);

    // First call: error = 10. Derivative = 10 - 0 = 10. d_term = 4 * 10 = 40. Output = 40.
    int out = PID_Compute(&pid, 10);
    ASSERT_EQ(out, 40);

    // Second call: error still 10. Derivative = 10 - 10 = 0. Output = 0.
    out = PID_Compute(&pid, 10);
    ASSERT_EQ(out, 0);

    // Third call: error drops from 10 to 5. Derivative = 5 - 10 = -5. d_term = 4 * -5 = -20. Output = -20.
    out = PID_Compute(&pid, 5);
    ASSERT_EQ(out, -20);

    TEST_PASS();
}

void test_pid_output_saturation(void)
{
    TEST_CASE("PID Output Boundary Saturation");

    PID_Controller_t pid;
    // Tight limits: +/- 50
    PID_Init(&pid, 40, 0, 0, -50, 50);

    // Huge positive error: 40 * 10 = 400 -> clamped to 50
    int out = PID_Compute(&pid, 10);
    ASSERT_EQ(out, 50);

    // Huge negative error: clamped to -50
    out = PID_Compute(&pid, -10);
    ASSERT_EQ(out, -50);

    TEST_PASS();
}

void test_pid_reset(void)
{
    TEST_CASE("PID State Reset");

    PID_Controller_t pid;
    PID_Init(&pid, 4, 16, 4, -400, 400);

    PID_Compute(&pid, 50);
    ASSERT_TRUE(pid.integral > 0);
    ASSERT_TRUE(pid.last_error > 0);

    PID_Reset(&pid);
    ASSERT_EQ(pid.integral, 0);
    ASSERT_EQ(pid.last_error, 0);

    TEST_PASS();
}

void test_pid_exact_180_and_wrap_symmetry(void)
{
    TEST_CASE("PID 180-Deg Singularity & Multi-Wrap Normalization");

    // 359 -> 0 is +1 CW, 0 -> 359 is -1 CCW
    ASSERT_EQ(PID_Compute_Heading_Error(0, 359), 1);
    ASSERT_EQ(PID_Compute_Heading_Error(359, 0), -1);
    // Exact opposite heading normalized inside [-180, +180]
    int e180 = PID_Compute_Heading_Error(180, 0);
    ASSERT_TRUE(e180 == 180 || e180 == -180);
    // Multi-revolution normalization (+725 vs 0 => +5)
    ASSERT_EQ(PID_Compute_Heading_Error(725, 0), 5);
    ASSERT_EQ(PID_Compute_Heading_Error(-355, 0), 5);

    TEST_PASS();
}

void test_pid_equilibrium_zero_error(void)
{
    TEST_CASE("PID Zero-Error & Zero-Yaw Steady Equilibrium");

    PID_Controller_t pid;
    PID_Init(&pid, 10, 2, 5, -350, 350);

    for (int i = 0; i < 20; i++)
    {
        ASSERT_EQ(PID_Compute(&pid, 0), 0);
    }
    ASSERT_EQ(pid.integral, 0);

    TEST_PASS();
}

void test_pid_zero_cross_step_reversal(void)
{
    TEST_CASE("PID Step Reversal Derivative Kick & Sign Flip");

    PID_Controller_t pid;
    PID_Init(&pid, 10, 0, 8, -350, 350);

    int first = PID_Compute(&pid, 10);   // 10*10 + 8*10 = 180
    int second = PID_Compute(&pid, -10); // -10*10 + 8*(-20) = -260
    ASSERT_EQ(first, 180);
    ASSERT_EQ(second, -260);
    // Settled at -10 -> delta=0 -> -100
    ASSERT_EQ(PID_Compute(&pid, -10), -100);

    TEST_PASS();
}

void test_pid_negative_integral_windup_clamp(void)
{
    TEST_CASE("PID Negative Integral Windup Clamping");

    PID_Controller_t pid;
    PID_Init(&pid, 0, 2, 0, -50, 50); // out_max = 50 -> max_i = 25 (since ki*max_i=50) or integral bounded

    for (int i = 0; i < 200; i++)
    {
        int out = PID_Compute(&pid, -500);
        ASSERT_TRUE(out >= -50);
    }
    int out = PID_Compute(&pid, -500);
    ASSERT_EQ(out, -50);

    TEST_PASS();
}

void test_pid_zero_gains_safe(void)
{
    TEST_CASE("PID Zero Gains Divide-By-Zero Guard");

    PID_Controller_t pid;
    PID_Init(&pid, 0, 0, 0, -200, 200);
    ASSERT_EQ(PID_Compute(&pid, 45), 0);
    ASSERT_EQ(PID_Compute(&pid, -45), 0);

    TEST_PASS();
}

void test_pid_asymmetric_limits(void)
{
    TEST_CASE("PID Asymmetric Output Clamping Bounds");

    PID_Controller_t pid;
    PID_Init(&pid, 20, 0, 0, -40, 120);
    ASSERT_EQ(PID_Compute(&pid, 10), 120);  // 200 clamped to +120
    PID_Reset(&pid);
    ASSERT_EQ(PID_Compute(&pid, -10), -40); // -200 clamped to -40

    TEST_PASS();
}

void run_pid_tests(void)
{
    TEST_SUITE_START("Closed-Loop Heading PID Controller");
    test_pid_heading_error_normalization();
    test_pid_proportional_response();
    test_pid_integral_windup_clamping();
    test_pid_derivative_damping();
    test_pid_output_saturation();
    test_pid_reset();
    test_pid_exact_180_and_wrap_symmetry();
    test_pid_equilibrium_zero_error();
    test_pid_zero_cross_step_reversal();
    test_pid_negative_integral_windup_clamp();
    test_pid_zero_gains_safe();
    test_pid_asymmetric_limits();
}
