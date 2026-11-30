//==============================================================================
// File Name: main_test.c
// Description: Master entry point for desktop host unit test execution.
//==============================================================================

#include <stdio.h>
#include "test/test_framework.h"

int tests_run = 0;
int tests_passed = 0;
int tests_failed = 0;

void run_pid_tests(void);
void run_sensor_tests(void);
void run_motors_tests(void);
void run_sensors_i2c_tests(void);
void run_fsm_tests(void);
void Run_Serial_Tests(void);
void run_calibration_tests(void);
void run_integration_unified_tests(void);
void run_project10_audit_tests(void);

int main(void)
{
    printf("====================================================================\n");
    printf("  ECE 306 Autonomous Vehicle Firmware Verification & Mock Suite     \n");
    printf("  Target Architecture: MSP430FR2355 (Host-Side Emulation)           \n");
    printf("====================================================================\n");

    run_pid_tests();
    run_sensor_tests();
    run_motors_tests();
    run_sensors_i2c_tests();
    run_fsm_tests();
    Run_Serial_Tests();
    run_calibration_tests();
    run_integration_unified_tests();
    run_project10_audit_tests();

    printf("\n====================================================================\n");
    printf("  TEST EXECUTION SUMMARY\n");
    printf("  Total Test Cases Run : %d\n", tests_run);
    printf("  Passed               : \033[32m%d\033[0m\n", tests_passed);
    printf("  Failed               : %s%d\033[0m\n", tests_failed == 0 ? "\033[32m" : "\033[31m", tests_failed);
    printf("====================================================================\n");

    return (tests_failed == 0) ? 0 : 1;
}
