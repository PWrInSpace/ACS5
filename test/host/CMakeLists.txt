# Host-side tests for the platform-independent modules; configured via the "host" preset.
set(CMAKE_C_EXTENSIONS OFF)

option(ACS5_SANITIZE "Build host tests with ASan + UBSan" ON)
option(ACS5_COVERAGE "Build host tests with gcov instrumentation" OFF)

set(SRC ${PROJECT_SOURCE_DIR}/Core/Src)

# host_build_flags: warnings and includes; host_test_flags adds the sanitizers (ACS5_SANITIZE).
add_library(host_build_flags INTERFACE)
target_include_directories(host_build_flags INTERFACE
    ${PROJECT_SOURCE_DIR}/Core/Inc
)
target_compile_options(host_build_flags INTERFACE -O2 -Wall -Wextra -Wshadow -Wstrict-prototypes -Wformat=2 -Wvla -Werror -UNDEBUG)
target_link_libraries(host_build_flags INTERFACE m)
if(ACS5_COVERAGE)
    target_compile_options(host_build_flags INTERFACE --coverage -O0)
    target_link_options(host_build_flags INTERFACE --coverage)
endif()

add_library(host_test_flags INTERFACE)
target_link_libraries(host_test_flags INTERFACE host_build_flags)
if(ACS5_SANITIZE)
    target_compile_options(host_test_flags INTERFACE
        -fsanitize=address,undefined,float-divide-by-zero,float-cast-overflow
        -fno-sanitize-recover=all -fno-omit-frame-pointer)
    target_link_options(host_test_flags INTERFACE
        -fsanitize=address,undefined,float-divide-by-zero,float-cast-overflow)
endif()

# acs5_host_test(<test source without .c> [<module sources relative to Core/Src>...] [LIBS <libraries>...])
function(acs5_host_test path)
    cmake_parse_arguments(PARSE_ARGV 1 ARG "" "" "LIBS")
    get_filename_component(name ${path} NAME)
    list(TRANSFORM ARG_UNPARSED_ARGUMENTS PREPEND ${SRC}/)
    add_executable(${name} ${path}.c ${ARG_UNPARSED_ARGUMENTS})
    target_link_libraries(${name} PRIVATE host_test_flags ${ARG_LIBS})
    add_test(NAME ${name} COMMAND ${name})
    set_tests_properties(${name} PROPERTIES TIMEOUT 60)
endfunction()

# The HAL-free firmware modules behind flight_tick, shared by the pipeline test and the simulator.
set(FLIGHT_CORE_SRC
    flight/flight_core.c flight/flight_sm.c flight/estimator_policy.c flight/arming.c flight/baro_datum.c
    filter/attitude.c utils/quat.c sensor_drivers/baro/ms5611_math.c sensor_drivers/mag/mmc5983ma_math.c
    control/qbar.c control/att_ctrl.c control/mixer_x.c control/tilt_setpoint.c control/trapezoid.c)
list(TRANSFORM FLIGHT_CORE_SRC PREPEND ${SRC}/)
set(SIM_SRC sim/kv_text.c sim/aero_file.c sim/dispersion.c sim/atmos.c sim/gust.c sim/plant.c sim/sensors.c
    sim/servo_model.c ${SRC}/sensor_drivers/servos/servo_t75_math.c)

# acs5_sim_libs(<suffix> <flags>): flight_core_lib, sim_lib and sim_run<suffix> built with <flags>.
function(acs5_sim_libs suffix flags)
    add_library(flight_core_lib${suffix} STATIC ${FLIGHT_CORE_SRC})
    target_link_libraries(flight_core_lib${suffix} PUBLIC ${flags})
    add_library(sim_lib${suffix} STATIC ${SIM_SRC})
    target_include_directories(sim_lib${suffix} PUBLIC sim)
    target_link_libraries(sim_lib${suffix} PUBLIC ${flags})
    add_library(sim_run${suffix} STATIC sim/metrics.c sim/criteria.c)
    target_link_libraries(sim_run${suffix} PUBLIC sim_lib${suffix} flight_core_lib${suffix})
endfunction()

acs5_sim_libs("" host_test_flags)
# The Monte Carlo flies 500 runs; unsanitized it takes a third of the time, the single runs keep the sanitizers.
acs5_sim_libs(_fast host_build_flags)

acs5_host_test(test_arming          flight/arming.c flight/flight_sm.c)
acs5_host_test(test_att_ctrl        control/att_ctrl.c control/mixer_x.c control/tilt_setpoint.c
               control/trapezoid.c utils/quat.c)
acs5_host_test(test_attitude_est    filter/attitude.c utils/quat.c)
acs5_host_test(test_axes_remap      utils/axes_remap.c)
acs5_host_test(test_buzzer_code     buzzer/buzzer_code.c)
acs5_host_test(test_baro_datum      flight/baro_datum.c sensor_drivers/baro/ms5611_math.c)
acs5_host_test(test_control_rate)
acs5_host_test(test_estimator_policy flight/estimator_policy.c)
acs5_host_test(test_flight_sm       flight/flight_sm.c)
acs5_host_test(test_flight_pipeline LIBS flight_core_lib sim_lib)
acs5_host_test(test_geo_ned         utils/geo_ned.c)
acs5_host_test(test_log_record      log/log_record.c LIBS flight_core_lib)
acs5_host_test(test_mixer_x         control/mixer_x.c)
acs5_host_test(test_ms5611_math     sensor_drivers/baro/ms5611_math.c)
acs5_host_test(test_mmc5983ma_math  sensor_drivers/mag/mmc5983ma_math.c)
acs5_host_test(test_qbar            control/qbar.c)
acs5_host_test(test_quat            utils/quat.c)
acs5_host_test(test_servo_bench     sensor_drivers/servos/servo_bench.c)
acs5_host_test(test_servo_t75_math  sensor_drivers/servos/servo_t75_math.c)
acs5_host_test(test_tilt_setpoint   control/tilt_setpoint.c control/trapezoid.c utils/quat.c)
acs5_host_test(test_timestamp_math)
acs5_host_test(test_trapezoid       control/trapezoid.c)
acs5_host_test(test_ubx_parse       sensor_drivers/gnss/ubx_parse.c)

acs5_host_test(sim/test_aero_file   LIBS sim_lib)
acs5_host_test(sim/test_kv_text     LIBS sim_lib)
acs5_host_test(sim/test_plant       LIBS sim_lib)
acs5_host_test(sim/test_mixer_plant control/mixer_x.c LIBS sim_lib)
acs5_host_test(sim/test_dispersion  LIBS sim_lib)
acs5_host_test(sim/test_sensors     LIBS sim_lib)

acs5_host_test(sim/test_metrics     LIBS sim_run)

add_executable(sim6dof sim/sim6dof.c)
target_link_libraries(sim6dof PRIVATE sim_run)
add_executable(sim6dof_fast sim/sim6dof.c)
target_link_libraries(sim6dof_fast PRIVATE sim_run_fast)

if(CMAKE_C_COMPILER_ID STREQUAL "Clang")
    add_executable(fuzz_ubx_parse fuzz/fuzz_ubx_parse.c ${SRC}/sensor_drivers/gnss/ubx_parse.c)
    target_include_directories(fuzz_ubx_parse PRIVATE ${PROJECT_SOURCE_DIR}/Core/Inc)
    target_compile_options(fuzz_ubx_parse PRIVATE -g -O1 -fsanitize=fuzzer,address,undefined
                           -fno-sanitize-recover=all)
    target_link_options(fuzz_ubx_parse PRIVATE -fsanitize=fuzzer,address,undefined)
endif()

find_package(Python3 3.10 REQUIRED COMPONENTS Interpreter)
add_test(NAME log_sample_write
         COMMAND test_log_record write ${CMAKE_CURRENT_BINARY_DIR}/sample_log.bin)
set_tests_properties(log_sample_write PROPERTIES FIXTURES_SETUP log_sample TIMEOUT 60)
add_test(NAME log_enum_names_write
         COMMAND test_log_record names ${CMAKE_CURRENT_BINARY_DIR}/log_enum_names.txt)
set_tests_properties(log_enum_names_write PROPERTIES FIXTURES_SETUP log_sample TIMEOUT 60)
add_test(NAME decode_log
         COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/check_decode_log.py
                 ${CMAKE_CURRENT_BINARY_DIR}/sample_log.bin ${CMAKE_CURRENT_BINARY_DIR}/log_enum_names.txt)
set_tests_properties(decode_log PROPERTIES FIXTURES_REQUIRED log_sample TIMEOUT 60)

# The aero model build, its tests and the simulator runs on its output need uv (tools/aero).
find_program(UV uv)
if(NOT UV)
    message(WARNING "uv not found: aero and simulator integration tests are not registered")
    return()
endif()
set(AERO_RUN ${UV} run --locked --project ${PROJECT_SOURCE_DIR}/tools/aero)
set(NOMINAL_AERO ${CMAKE_CURRENT_BINARY_DIR}/nominal.aero)

# acs5_aero_test(<name> <command>...): a test on the nominal .aero model built by aero_nominal_build.
function(acs5_aero_test name)
    add_test(NAME ${name} COMMAND ${ARGN})
    set_tests_properties(${name} PROPERTIES FIXTURES_REQUIRED aero_nominal TIMEOUT 120)
endfunction()

add_test(NAME aero_pytest COMMAND ${AERO_RUN} pytest ${PROJECT_SOURCE_DIR}/tools/aero/tests)
set_tests_properties(aero_pytest PROPERTIES TIMEOUT 120)

add_test(NAME aero_nominal_build
         COMMAND ${AERO_RUN} acs5-aero build ${PROJECT_SOURCE_DIR}/tools/aero/rockets/nominal.toml -o ${NOMINAL_AERO})
set_tests_properties(aero_nominal_build PROPERTIES FIXTURES_SETUP aero_nominal TIMEOUT 120)
acs5_aero_test(aero_file_nominal test_aero_file load ${NOMINAL_AERO})
set_tests_properties(aero_file_nominal PROPERTIES TIMEOUT 60)
acs5_aero_test(sim_open_loop_vs_3dof
    ${AERO_RUN} python ${CMAKE_CURRENT_SOURCE_DIR}/check_sim_open_loop.py $<TARGET_FILE:sim6dof>
    ${NOMINAL_AERO} ${PROJECT_SOURCE_DIR}/tools/aero/rockets/nominal.toml)
acs5_aero_test(sim_closed_loop_nominal sim6dof --aero ${NOMINAL_AERO} --closed-loop --seed 1 --check-nominal)
foreach(scenario slow fast windy baro_fail_tilt)
    acs5_aero_test(sim_closed_loop_${scenario}
        sim6dof --aero ${NOMINAL_AERO} --closed-loop --seed 2
        --check-dispersed --dispersion ${CMAKE_CURRENT_SOURCE_DIR}/sim/scenarios/${scenario}.disp)
endforeach()
acs5_aero_test(sim_monte_carlo
    ${AERO_RUN} acs5-aero mc --sim $<TARGET_FILE:sim6dof_fast> --aero ${NOMINAL_AERO}
    --runs 500 --seed 1 -o ${CMAKE_CURRENT_BINARY_DIR}/monte_carlo)
set_tests_properties(sim_monte_carlo PROPERTIES TIMEOUT 900 LABELS slow)
