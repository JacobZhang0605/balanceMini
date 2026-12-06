set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_VERSION 1)
cmake_minimum_required(VERSION 3.16)

# specify cross-compilers and tools
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_CXX_COMPILER arm-none-eabi-g++)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
set(CMAKE_AR arm-none-eabi-ar)
set(CMAKE_OBJCOPY arm-none-eabi-objcopy)
set(CMAKE_OBJDUMP arm-none-eabi-objdump)
set(SIZE arm-none-eabi-size)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# export compile commands
set(CMAKE_EXPORT_COMPILE_COMMANDS 1)
set(CMAKE_BUILD_TYPE CLion)

# c/c++ standard
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_C_FLAGS "-std=c99")

# optimize level
if("${CMAKE_BUILD_TYPE}" STREQUAL "Release")
  message(STATUS "Maximum optimization for speed")
  add_compile_options(-Ofast)
elseif("${CMAKE_BUILD_TYPE}" STREQUAL "RelWithDebInfo")
  message(STATUS "Maximum optimization for speed, debug info included")
  add_compile_options(-Ofast -g)
elseif("${CMAKE_BUILD_TYPE}" STREQUAL "MinSizeRel")
  message(STATUS "Maximum optimization for size")
  add_compile_options(-Os)
elseif("${CMAKE_BUILD_TYPE}" STREQUAL "CLion")
  message(STATUS "CLion adapted optimization, uarts available")
  add_compile_options(-O1 -g)
else()
  message(STATUS "Minimal optimization, debug info included")
  add_compile_options(-Og -g)
endif()

project(WBR_MINI C CXX ASM)

# select board type
set(mcu "stm32f407")
message(STATUS "MCU: ${mcu}")

# mcu subdirectory
add_subdirectory(mcu/${mcu})

if("${CMAKE_PRINT_COMPILE_OPTION}" STREQUAL "true")
  message(STATUS "defintions:\n   ${mcu_def}")
  message(STATUS "include_directories:\n   mcu/${mcu};")

  foreach(directory ${mcu_include})
    message("   mcu/${mcu}/${directory};")
  endforeach(directory)
endif()

add_definitions(${mcu_def})
include_directories(${CMAKE_SOURCE_DIR} mcu/${mcu})

foreach(directory ${mcu_include})
  include_directories(mcu/${mcu}/${directory})
endforeach(directory)

add_compile_options(${mcu_compile_options})
add_link_options(${mcu_link_options})

# library
file(GLOB_RECURSE libs "lib/*.a")

# submodules
add_subdirectory(base)
target_link_libraries(base ${libs} ${mcu}_driver)
add_subdirectory(app)
target_link_libraries(app ${libs} ${mcu}_driver base)
aux_source_directory(interface interface_src)
add_library(interface STATIC ${interface_src})
target_link_libraries(interface ${libs} ${mcu}_driver base app)

# executable file(.elf .hex .bin)
add_executable(${PROJECT_NAME}.elf ${mcu_src} ${interface_src} ${linker_scrpit}
        err/error_monitor.cpp
        err/error_monitor.h
        err/error_monitor.h)
target_link_libraries(${PROJECT_NAME}.elf ${libs} ${mcu}_driver interface)

set(HEX_FILE ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.hex)
set(BIN_FILE ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.bin)

add_custom_command(TARGET ${PROJECT_NAME}.elf POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -Oihex $<TARGET_FILE:${PROJECT_NAME}.elf> ${HEX_FILE}
  COMMAND ${CMAKE_OBJCOPY} -Obinary $<TARGET_FILE:${PROJECT_NAME}.elf> ${BIN_FILE}
  COMMENT "Building ${HEX_FILE}\nBuilding ${BIN_FILE}"
)

# -----------------------------------------------------------------------------
# Flash targets
#
#   cmake --build <build-dir> --target flash          # STM32CubeProgrammer CLI (ST-Link only)
#   cmake --build <build-dir> --target flash-openocd  # OpenOCD, probe from OPENOCD_INTERFACE
#   cmake --build <build-dir> --target flash-daplink  # OpenOCD + DAPLink (CMSIS-DAP)
#
# In CLion the targets show up in the CMake tool window; double-click "flash-daplink".
# NOTE: STM32CubeProgrammer CLI only drives ST-LINK probes, never DAPLink.
# -----------------------------------------------------------------------------
set(FLASH_SWD_MODE "UR" CACHE STRING "ST-Link SWD connect mode (UR, normal, hotplug)")

if(NOT STM32_PROGRAMMER_CLI)
  file(GLOB _clt_programmer_candidates
    "/opt/st/stm32cubeclt_*/STM32CubeProgrammer/bin/STM32_Programmer_CLI")
  list(SORT _clt_programmer_candidates)
  list(REVERSE _clt_programmer_candidates)  # highest CLT version first
  if(_clt_programmer_candidates)
    list(GET _clt_programmer_candidates 0 STM32_PROGRAMMER_CLI)
  else()
    find_program(STM32_PROGRAMMER_CLI NAMES STM32_Programmer_CLI)
  endif()
endif()

if(STM32_PROGRAMMER_CLI)
  add_custom_target(flash
    COMMAND "${STM32_PROGRAMMER_CLI}"
            -c port=SWD mode=${FLASH_SWD_MODE}
            -w "${PROJECT_BINARY_DIR}/${PROJECT_NAME}.elf"
            -v -rst
    DEPENDS ${PROJECT_NAME}.elf
    COMMENT "Flashing ${PROJECT_NAME}.elf via ST-Link (${STM32_PROGRAMMER_CLI}, mode=${FLASH_SWD_MODE})"
    VERBATIM
    USES_TERMINAL
  )
else()
  message(WARNING "STM32_Programmer_CLI not found - 'flash' target disabled")
endif()

# Locate OpenOCD. Prefer a locally installed xPack OpenOCD over the distro one:
# Ubuntu's openocd 0.12.0 predates upstream commit 0a20e78b7 ("cmsis_dap: run
# queue on reaching transaction limit"), so CMSIS-DAP v2 DAPLink clones fail with
# "CMSIS-DAP transfer count mismatch" on large transfers. The xPack build tracks
# upstream master and contains the fix. Override with -DOPENOCD_EXECUTABLE=...
set(OPENOCD_EXECUTABLE "" CACHE FILEPATH "OpenOCD binary (empty = auto-detect)")
if(NOT OPENOCD_EXECUTABLE)
  file(GLOB _xpack_openocd_candidates "$ENV{HOME}/.local/opt/xpack-openocd-*/bin/openocd")
  find_program(_openocd_in_path NAMES openocd)
  if(_xpack_openocd_candidates)
    list(SORT _xpack_openocd_candidates)
    list(REVERSE _xpack_openocd_candidates)  # highest xPack version first
    list(GET _xpack_openocd_candidates 0 OPENOCD_EXECUTABLE)
  else()
    set(OPENOCD_EXECUTABLE "${_openocd_in_path}")
  endif()
endif()

if(OPENOCD_EXECUTABLE)
  # openocd prints its banner on stderr, not stdout.
  execute_process(COMMAND "${OPENOCD_EXECUTABLE}" --version
                  OUTPUT_QUIET
                  ERROR_VARIABLE _openocd_version_line
                  ERROR_STRIP_TRAILING_WHITESPACE)
  string(REGEX REPLACE "\n.*$" "" _openocd_version_line "${_openocd_version_line}")
  message(STATUS "OpenOCD: ${OPENOCD_EXECUTABLE} (${_openocd_version_line})")
  # A plain "0.12.0" (no +dev / -N suffix) is the broken distro build.
  if(_openocd_version_line MATCHES "Open On-Chip Debugger 0\\.12\\.0$")
    message(WARNING
      "This OpenOCD (0.12.0 release) lacks the CMSIS-DAP v2 queue fix - "
      "'flash-daplink' may fail with 'CMSIS-DAP transfer count mismatch'. "
      "Install xPack OpenOCD to ~/.local/opt/ or set -DOPENOCD_EXECUTABLE=<newer openocd>.")
  endif()

  set(OPENOCD_INTERFACE "stlink" CACHE STRING
      "OpenOCD interface config: stlink | cmsis-dap (DAPLink) | ...")

  add_custom_target(flash-openocd
    COMMAND "${OPENOCD_EXECUTABLE}"
            -f interface/${OPENOCD_INTERFACE}.cfg
            -f target/stm32f4x.cfg
            -c "program ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.elf verify reset exit"
    DEPENDS ${PROJECT_NAME}.elf
    COMMENT "Flashing ${PROJECT_NAME}.elf via OpenOCD + ${OPENOCD_INTERFACE}"
    VERBATIM
    USES_TERMINAL
  )

  # DAPLink / CMSIS-DAP probe. STM32CubeProgrammer CLI does NOT support
  # CMSIS-DAP probes, so DAPLink must go through OpenOCD.
  set(FLASH_DAPLINK_SPEED "1000" CACHE STRING "DAPLink SWD clock in kHz")
  set(FLASH_DAPLINK_VID_PID "0x04d8 0x00df" CACHE STRING
      "DAPLink VID/PID filter (empty = auto-detect)")
  set(FLASH_DAPLINK_CONNECT_UNDER_RESET "OFF" CACHE BOOL
      "Assert nRESET while connecting (needs DAPLink nRESET wired to board)")

  set(_daplink_extra "")
  if(FLASH_DAPLINK_VID_PID)
    list(APPEND _daplink_extra -c "cmsis-dap vid_pid ${FLASH_DAPLINK_VID_PID}")
  endif()
  if(FLASH_DAPLINK_CONNECT_UNDER_RESET)
    list(APPEND _daplink_extra
      -c "reset_config srst_only srst_nogate connect_assert_srst")
  endif()

  add_custom_target(flash-daplink
    COMMAND "${OPENOCD_EXECUTABLE}"
            -f interface/cmsis-dap.cfg
            -c "cmsis-dap backend hid"
            -c "transport select swd"
            -f target/stm32f4x.cfg
            -c "adapter speed ${FLASH_DAPLINK_SPEED}"
            ${_daplink_extra}
            -c "program ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.elf verify reset exit"
    DEPENDS ${PROJECT_NAME}.elf
    COMMENT "Flashing ${PROJECT_NAME}.elf via OpenOCD + DAPLink (CMSIS-DAP, ${FLASH_DAPLINK_SPEED} kHz)"
    VERBATIM
    USES_TERMINAL
  )
else()
  message(WARNING "openocd not found - 'flash-openocd'/'flash-daplink' targets disabled")
endif()
