# CMake toolchain file for DotBot v3 sandbox images: GCC for bare-metal ARM.
#
# Uses the Zephyr SDK's arm-zephyr-eabi GCC (already installed for the
# Zephyr targets), or any arm-none-eabi GCC on PATH. Override with
#   -DTAPESTRY_ARM_GCC_PREFIX=/path/to/bin/arm-none-eabi-
set(CMAKE_SYSTEM_NAME      Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

if(NOT TAPESTRY_ARM_GCC_PREFIX)
    set(_sdk_dirs $ENV{ZEPHYR_SDK_INSTALL_DIR})
    file(GLOB _home_sdks "$ENV{HOME}/zephyr-sdk-*")
    list(APPEND _sdk_dirs ${_home_sdks} /opt/zephyr-sdk)
    foreach(_d ${_sdk_dirs})
        foreach(_sub arm-zephyr-eabi/bin gnu/arm-zephyr-eabi/bin)
            if(EXISTS "${_d}/${_sub}/arm-zephyr-eabi-gcc")
                set(TAPESTRY_ARM_GCC_PREFIX "${_d}/${_sub}/arm-zephyr-eabi-")
                break()
            endif()
        endforeach()
        if(TAPESTRY_ARM_GCC_PREFIX)
            break()
        endif()
    endforeach()
endif()
if(NOT TAPESTRY_ARM_GCC_PREFIX)
    find_program(_gcc arm-none-eabi-gcc)
    if(_gcc)
        string(REGEX REPLACE "gcc$" "" TAPESTRY_ARM_GCC_PREFIX "${_gcc}")
    endif()
endif()
if(NOT TAPESTRY_ARM_GCC_PREFIX)
    message(FATAL_ERROR "No ARM GCC found: install the Zephyr SDK or arm-none-eabi-gcc, "
                        "or pass -DTAPESTRY_ARM_GCC_PREFIX=<path>/arm-none-eabi-")
endif()
set(TAPESTRY_ARM_GCC_PREFIX "${TAPESTRY_ARM_GCC_PREFIX}" CACHE STRING "ARM GCC prefix")
# Compiler checks re-run this file in a try_compile project, which does not
# see -D cache values unless they are forwarded.
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES TAPESTRY_ARM_GCC_PREFIX)

set(CMAKE_C_COMPILER   "${TAPESTRY_ARM_GCC_PREFIX}gcc")
set(CMAKE_ASM_COMPILER "${TAPESTRY_ARM_GCC_PREFIX}gcc")
set(CMAKE_OBJCOPY      "${TAPESTRY_ARM_GCC_PREFIX}objcopy" CACHE FILEPATH "")
set(CMAKE_SIZE         "${TAPESTRY_ARM_GCC_PREFIX}size"    CACHE FILEPATH "")

# No host executables: compiler checks link a static library instead.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
