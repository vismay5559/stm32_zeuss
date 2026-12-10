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

# Define the build type
#
# RelWithDebInfo, not Debug: this firmware has a hard 1 ms budget and the
# estimator's predict step alone is two 21x21 matrix products. An unoptimised
# build is not a slower version of the robot, it is a different one. -O2 with
# full debug symbols keeps the debugger usable without giving that up.
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "RelWithDebInfo")
endif()

# What this firmware does, and what it insists on being healthy.
# See Appli/App/nexus_mode.h and Appli/App/health.h.
#
# Both are also read from the ENVIRONMENT, and that is not redundancy.
# The top-level project builds this one through ExternalProject_Add, whose
# CMAKE_ARGS are fixed in the CubeMX-generated mx-generated.cmake - so a
# -D on `cmake --preset ...` never reaches this file, while an environment
# variable passes straight through. Editing the generated file instead would
# work until the next CubeMX run silently reverted it.
#
#     NEXUS_MODE=NEXUS_MODE_LEG_CAN cmake --preset Debug     # whole project
#     cmake -S Appli -B Appli/build -DNEXUS_MODE=...         # this one alone
if(NOT NEXUS_MODE AND DEFINED ENV{NEXUS_MODE})
    set(NEXUS_MODE "$ENV{NEXUS_MODE}")
endif()

set(NEXUS_MODE "${NEXUS_MODE}" CACHE STRING
    "Firmware mode. Empty = whatever Appli/App/nexus_mode.h says.")
# Deliberately NOT defaulted here. An empty value means no -DNEXUS_MODE reaches
# the compiler, so the #ifndef in nexus_mode.h takes effect and editing that
# header does what it looks like it does. Forcing a default here made the
# header dead code: the command-line definition always won, so the file could
# be edited to any value with no effect on the binary.
set_property(CACHE NEXUS_MODE PROPERTY STRINGS
    "" NEXUS_MODE_ROBOT NEXUS_MODE_LEG_CAN NEXUS_MODE_IMU NEXUS_MODE_LEG_TORQUE NEXUS_MODE_CAN_SCAN NEXUS_MODE_ENC_SCAN NEXUS_MODE_CAN_CFG NEXUS_MODE_SENSORS NEXUS_MODE_IMU_LOG)

if(NOT HEALTH_EXPECTED_MASK AND DEFINED ENV{HEALTH_EXPECTED_MASK})
    set(HEALTH_EXPECTED_MASK "$ENV{HEALTH_EXPECTED_MASK}")
endif()
set(HEALTH_EXPECTED_MASK "${HEALTH_EXPECTED_MASK}" CACHE STRING
    "Subsystems that must be healthy before the robot may arm. Empty = all.")

# Tunables worth trying a value of without editing a header and reflashing.
# Same environment-or-cache handling as above, same reason.
foreach(opt CONTACT_MAKE_TICKS CONTACT_BREAK_TICKS NEXUS_TRACE_PERIPHERAL_INIT
            NEXUS_LOOP_STATS)
    if(NOT ${opt} AND DEFINED ENV{${opt}})
        set(${opt} "$ENV{${opt}}")
    endif()
    set(${opt} "${${opt}}" CACHE STRING "See the header that defines it.")
    if(${opt} STREQUAL "")
    else()
        message("${opt}: ${${opt}}")
    endif()
endforeach()

message("Build type: " ${CMAKE_BUILD_TYPE})

if(NEXUS_MODE)
    message("Nexus mode: ${NEXUS_MODE}  (overrides nexus_mode.h)")
    if(NOT NEXUS_MODE STREQUAL "NEXUS_MODE_ROBOT")
        message(WARNING
            "Building a BRING-UP TEST binary (${NEXUS_MODE}), not the robot "
            "loop. It will not answer the Pi. Unset NEXUS_MODE for flight "
            "firmware.")
    endif()
else()
    message("Nexus mode: from Appli/App/nexus_mode.h")
endif()

if(HEALTH_EXPECTED_MASK)
    message(WARNING
        "HEALTH_EXPECTED_MASK is narrowed to ${HEALTH_EXPECTED_MASK}. "
        "Subsystems outside it cannot fault, so the failsafe will not act on "
        "them. Bring-up only - unset it before anything walks.")
endif()

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Compiler options
set(STM32_MCU_FLAGS  "-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard " )

#Linker options
set(STM32_LINKER_SCRIPT stm32h7rsxx_ROMxspi2.ld)
# Which stored gait the board plays: one folder under App/gait/, each holding a
# generated gait_ref.c/.h with the same API.
#
#   hardcoded  the mechanical lead's designed gait (tools/gen_gait_hardcoded.py),
#              walked with GAIT HOLD / GAIT WALK. The only one since 2026-12-10.
#
# The RL policy no longer needs a stored gait of its own: it arms into POLICY
# MODE (NEXUS_CMD_POLICY, protocol v13), whose reference is its standing pose,
# so one firmware carries both. `rl`, the old policy's stride, went with that
# policy.
#
# Unlike NEXUS_MODE this has a default, and the environment wins over the cache
# WHEN CMAKE CONFIGURES. Switch with a configure step, then build:
#
#     cmake -DNEXUS_GAIT=<name> build-robot && cmake --build build-robot
#
# NOT `NEXUS_GAIT=<name> cmake --build build-robot`: a build of a tree that is
# already configured does not re-run this file, so the variable is never read
# and the binary keeps the old gait with nothing said (tried 2026-12-04). The
# boot banner names the table ("APPLI: stored gait ...") so a flashed board can
# always be asked.
if(DEFINED ENV{NEXUS_GAIT})
    set(NEXUS_GAIT "$ENV{NEXUS_GAIT}" CACHE STRING "Stored gait: hardcoded." FORCE)
endif()
set(NEXUS_GAIT "hardcoded" CACHE STRING "Stored gait: hardcoded.")
set_property(CACHE NEXUS_GAIT PROPERTY STRINGS hardcoded)
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/App/gait/${NEXUS_GAIT}/gait_ref.c")
    message(FATAL_ERROR "NEXUS_GAIT=${NEXUS_GAIT}: no App/gait/${NEXUS_GAIT}/gait_ref.c "
                        "- use hardcoded")
endif()
message("NEXUS_GAIT: ${NEXUS_GAIT}")

set(STM32_LINKER_OPTION  )

# Set the project name
set(CMAKE_PROJECT_NAME nexus_first_Appli)
project(${CMAKE_PROJECT_NAME})

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Include mx-generated
include("mx-generated.cmake")


# In order to use CMake for cross-compiling
set(CMAKE_CXX_COMPILER_FORCED "true")

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    $<$<BOOL:${NEXUS_MODE}>:NEXUS_MODE=${NEXUS_MODE}>
    $<$<BOOL:${HEALTH_EXPECTED_MASK}>:HEALTH_EXPECTED_MASK=${HEALTH_EXPECTED_MASK}>
    $<$<BOOL:${CONTACT_MAKE_TICKS}>:CONTACT_MAKE_TICKS=${CONTACT_MAKE_TICKS}>
    $<$<BOOL:${CONTACT_BREAK_TICKS}>:CONTACT_BREAK_TICKS=${CONTACT_BREAK_TICKS}>
    $<$<BOOL:${NEXUS_TRACE_PERIPHERAL_INIT}>:NEXUS_TRACE_PERIPHERAL_INIT=${NEXUS_TRACE_PERIPHERAL_INIT}>
    $<$<BOOL:${NEXUS_LOOP_STATS}>:NEXUS_LOOP_STATS=${NEXUS_LOOP_STATS}>
)

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    App
    App/gait/${NEXUS_GAIT}
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    App/app.c
    App/console.c
    App/contact.c
    App/health.c
    App/safety.c
    App/soft_start.c
    App/watchdog.c
    App/robot_config.c
    App/lie_group.c
    App/zeus_kinematics.c
    App/inekf.c
    App/fusion.c
    App/gait/${NEXUS_GAIT}/gait_ref.c
    App/test_leg_can.c
    App/test_leg_torque.c
    App/test_imu.c
    App/test_can_scan.c
    App/test_can_cfg.c
    App/test_enc_scan.c
    App/test_sensors.c
    App/test_imu_log.c
    App/enc_as5047p.c
    App/imu_bno085.c
    App/act_odrive.c
    App/link_usb.c
    App/leg_stream.c
)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined libraries
)

# Pull in newlib-nano's floating-point printf support.
#
# nano.specs links a cut-down printf that silently prints NOTHING for %f - so
# "pos=%.4f" comes out as "pos=" with no warning at compile or run time. Any
# diagnostic that reports a float (encoder position, velocity, torque, IMU
# quaternions) needs this or it quietly reports blanks.
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Validate that STM32CubeMX code is compatible with C standard
if((CMAKE_C_STANDARD EQUAL 90) OR (CMAKE_C_STANDARD EQUAL 99))
    message(ERROR "Generated code requires C11 or higher")
endif()

# Produce a .hex next to the .elf - FLASH THE .hex, NOT THE .elf.
#
# STM32CubeProgrammer walks every LOAD segment in an ELF and tries to erase at
# each segment address. This ELF has two segments that hold no data at all:
#   0x20000000  heap + stack in DTCM   (FileSiz 0)
#   0x24070000  non-cacheable buffers  (FileSiz 0)
# With the external loader attached - which only knows how to drive flash at
# 0x70000000 - erasing 0x20000000 fails and the whole download aborts with
# "Error: failed to download Sector[0]".
#
# A .hex only records sections that actually contain data, at their load
# addresses, so it programs cleanly (0x70000000-0x70011600 and nothing else).
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex
            $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/${CMAKE_PROJECT_NAME}.hex
    COMMENT "Generating ${CMAKE_PROJECT_NAME}.hex (flash this, not the .elf)"
)









