<#
.SYNOPSIS
    Builds and executes the desktop firmware verification test suite.
#>
param(
    [string]$Compiler = "gcc"
)

$ErrorActionPreference = "Stop"

Write-Host "Building host verification test suite with $Compiler..." -ForegroundColor Cyan

$srcs = @(
    "test/mocks/mock_hardware.c",
    "test/mocks/mock_lcd.c",
    "test/mocks/mock_i2c.c",
    "ProjectFiles/Code/bno055.c",
    "ProjectFiles/Code/sensor.c",
    "ProjectFiles/Code/motors.c",
    "ProjectFiles/Code/menus.c",
    "ProjectFiles/Code/ports.c",
    "ProjectFiles/Code/test_modes.c",
    "ProjectFiles/Code/switch.c",
    "ProjectFiles/Code/Display.c",
    "ProjectFiles/Code/init.c",
    "ProjectFiles/Code/dac.c",
    "ProjectFiles/Code/led.c",
    "ProjectFiles/Code/interrupts_timers.c",
    "ProjectFiles/Code/interupt_ports.c",
    "ProjectFiles/Code/vl53l0x.c",
    "ProjectFiles/Code/optical_flow.c",
    "ProjectFiles/Code/serial.c",
    "ProjectFiles/Code/calibration.c",
    "test/test_pid.c",
    "test/test_sensor.c",
    "test/test_motors.c",
    "test/test_sensors_i2c.c",
    "test/test_fsm.c",
    "test/test_serial.c",
    "test/test_calibration.c",
    "test/test_integration_unified.c",
    "test/test_project10_audit.c",
    "test/main_test.c"
)

$flags = @(
    "-Wall",
    "-Wextra",
    "-O2",
    "-I.",
    "-IProjectFiles",
    "-Itest/mocks",
    "-DHOST_MOCK_I2C",
    "-DHOST_TEST",
    "-o", "test_runner.exe"
)

& $Compiler @flags @srcs
if ($LASTEXITCODE -ne 0) {
    Write-Error "Build failed!"
    exit 1
}

Write-Host "Build succeeded! Running tests..." -ForegroundColor Green
& ".\test_runner.exe"
exit $LASTEXITCODE
