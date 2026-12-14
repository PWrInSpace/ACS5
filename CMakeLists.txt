cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


option(ACS5_HOST_TESTS "Configure the host-side unit tests instead of the firmware" OFF)
if(ACS5_HOST_TESTS)
    project(ACS5_host_tests C)
    enable_testing()
    add_subdirectory(test/host)
    return()
endif()

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME ACS5)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# LTO for flight builds only; Debug stays -O0/-g3 debuggable.
set(CMAKE_INTERPROCEDURAL_OPTIMIZATION_RELEASE ON)

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Project-owned sources; CubeMX-generated files come in via cmake/stm32cubemx.
set(ACS5_SOURCES
    Core/Src/flight/arming.c
    Core/Src/flight/flight_sm.c
    Core/Src/flight/baro_datum.c
    Core/Src/flight/estimator_policy.c
    Core/Src/flight/flight_core.c
    Core/Src/control/att_ctrl.c
    Core/Src/control/mixer_x.c
    Core/Src/control/qbar.c
    Core/Src/utils/quat.c
    Core/Src/control/tilt_setpoint.c
    Core/Src/control/trapezoid.c
    Core/Src/filter/attitude.c
    Core/Src/tasks/flight_task.c
    Core/Src/sensor_drivers/spi_dev.c
    Core/Src/sensor_drivers/imu/iim42653.c
    Core/Src/sensor_drivers/baro/ms5611.c
    Core/Src/sensor_drivers/baro/ms5611_math.c
    Core/Src/sensor_drivers/mag/mmc5983ma.c
    Core/Src/sensor_drivers/mag/mmc5983ma_math.c
    Core/Src/sensor_drivers/servos/servo_t75.c
    Core/Src/sensor_drivers/servos/servo_t75_math.c
    Core/Src/sensor_drivers/servos/servo_bench.c
    Core/Src/sensor_drivers/servos/canard_lock.c
    Core/Src/sensor_drivers/gnss/max_m10s.c
    Core/Src/sensor_drivers/gnss/ubx_parse.c
    Core/Src/tasks/gnss_task.c
    Core/Src/tasks/sd_log_task.c
    Core/Src/log/log_record.c
    Core/Src/usb_print.c
    Core/Src/utils/axes_remap.c
    Core/Src/utils/geo_ned.c
    Core/Src/utils/timestamp.c
    Core/Src/utils/fault_record.c
    Core/Src/utils/watchdog.c
    Core/Src/utils/boot_id.c
    Core/Src/buzzer/buzzer.c
    Core/Src/buzzer/buzzer_code.c
)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${ACS5_SOURCES})
set_source_files_properties(${ACS5_SOURCES} PROPERTIES COMPILE_OPTIONS
    "-Wextra;-Wdouble-promotion;-Wshadow;-Wstrict-prototypes;-Wundef;-Wformat=2;-Wvla;-Wcast-qual;-Wconversion;-Wsign-conversion;-Wmissing-prototypes;-Wnull-dereference;-Werror;$<$<NOT:$<CONFIG:Release>>:-Wstack-usage=2048>")

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Inc
)
# Vendor headers as system headers: the warnings above apply to project code only.
target_include_directories(${CMAKE_PROJECT_NAME} SYSTEM PRIVATE
    Drivers/STM32H7xx_HAL_Driver/Inc
    Drivers/STM32H7xx_HAL_Driver/Inc/Legacy
    Drivers/CMSIS/Device/ST/STM32H7xx/Include
    Drivers/CMSIS/Include
    Drivers/CMSIS/RTOS2/Include
    Middlewares/Third_Party/FreeRTOS/Source/include
    Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2
    Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
    Middlewares/Third_Party/FatFs/src
    Middlewares/ST/STM32_USB_Device_Library/Core/Inc
    Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
    FATFS/Target
    FATFS/App
    USB_DEVICE/App
    USB_DEVICE/Target
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

option(ACS5_SERVO_BENCH "Bench build: cycles fins and lock, never runs the flight loop" OFF)
if(ACS5_SERVO_BENCH)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ACS5_SERVO_BENCH=1)
    set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME ACS5_bench)
endif()

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# Add linker options
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -u _printf_float
    # With LTO, newlib's stdio pulls these from syscalls.c only after LTO has dropped them as unused.
    "LINKER:-u,_isatty" "LINKER:-u,_fstat"
)
