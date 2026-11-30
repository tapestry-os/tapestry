# dotbot_v3.cmake — build SwarmIT sandbox images for DotBot v3 with GCC.
#
# include() this after project() in an app's CMakeLists.txt (configured with
# toolchain-gcc-arm.cmake), then:
#
#   dotbot_v3_add_image(<target> <app sources...>)
#
# which builds <target>.elf and the over-the-air image <target>.bin, linked
# for the sandbox (sandbox_nrf5340_app.ld) against the SwarmIT 0.12.0 entry
# points (swarmit_nsc_0.12.0.ld), with DotBot-libs' startup code. Add more
# DotBot-libs sources with target_sources(<target> PRIVATE ${DOTBOT_LIBS_DIR}/...).
#
# Mirrors DotBot-firmware's sandbox-dotbot-v3.emProject (SES): Cortex-M33,
# hard-float FPv5-SP-D16, its preprocessor defines and include paths.

set(DOTBOT_V3_DIR ${CMAKE_CURRENT_LIST_DIR})
get_filename_component(TAPESTRY_REPO_ROOT ${DOTBOT_V3_DIR}/../../.. ABSOLUTE)

# The west workspace this tapestry checkout lives in (<topdir>/tapestry).
if(NOT TAPESTRY_WEST_TOPDIR)
    get_filename_component(TAPESTRY_WEST_TOPDIR ${TAPESTRY_REPO_ROOT}/.. ABSOLUTE)
endif()
set(DOTBOT_LIBS_DIR ${TAPESTRY_WEST_TOPDIR}/modules/lib/dotbot-libs
    CACHE PATH "DotBot-libs checkout (west project dotbot-libs)")
set(DOTBOT_NRFX_MDK ${TAPESTRY_WEST_TOPDIR}/modules/hal/nordic/nrfx/bsp/stable/mdk
    CACHE PATH "Nordic MDK (nrf.h, nrf5340_application.h)")
set(DOTBOT_CMSIS    ${TAPESTRY_WEST_TOPDIR}/modules/hal/cmsis/CMSIS/Core/Include
    CACHE PATH "CMSIS-Core headers")
foreach(_dir DOTBOT_LIBS_DIR DOTBOT_NRFX_MDK DOTBOT_CMSIS)
    if(NOT EXISTS ${${_dir}})
        message(FATAL_ERROR "${_dir} not found at ${${_dir}} — run `west update` in "
                            "${TAPESTRY_WEST_TOPDIR}, or set ${_dir} / TAPESTRY_WEST_TOPDIR")
    endif()
endforeach()

# CPU, defines and include paths every translation unit of the image gets.
add_library(dotbot_v3_cpu INTERFACE)
target_compile_options(dotbot_v3_cpu INTERFACE
    -mcpu=cortex-m33 -mthumb -mfloat-abi=hard -mfpu=fpv5-sp-d16
    -std=gnu17 -Os -g -ffunction-sections -fdata-sections -fno-common)
target_compile_definitions(dotbot_v3_cpu INTERFACE
    ARM_MATH_ARMV8MML NRF5340_XXAA NRF_APPLICATION __NRF_FAMILY
    CONFIG_NFCT_PINS_AS_GPIOS FLASH_PLACEMENT=1 BOARD_DOTBOT_V3
    NRF_TRUSTZONE_NONSECURE USE_SWARMIT NDEBUG)
target_include_directories(dotbot_v3_cpu INTERFACE ${DOTBOT_V3_DIR})
# Third-party headers as SYSTEM: their warnings (e.g. gpio.h's static
# nrf_port table) are not ours to fix.
target_include_directories(dotbot_v3_cpu SYSTEM INTERFACE
    ${DOTBOT_LIBS_DIR}/bsp ${DOTBOT_LIBS_DIR}/drv ${DOTBOT_LIBS_DIR}/crypto
    ${DOTBOT_NRFX_MDK} ${DOTBOT_CMSIS})
# C library: newlib-nano where the toolchain has it, else picolibc (newer
# Zephyr SDKs ship only picolibc).
execute_process(
    COMMAND ${CMAKE_C_COMPILER} -mcpu=cortex-m33 -mthumb -mfloat-abi=hard
            -mfpu=fpv5-sp-d16 -print-file-name=nano.specs
    OUTPUT_VARIABLE _dotbot_nano_specs OUTPUT_STRIP_TRAILING_WHITESPACE)
if(IS_ABSOLUTE "${_dotbot_nano_specs}" AND EXISTS "${_dotbot_nano_specs}")
    set(DOTBOT_V3_LIBC_SPECS --specs=nano.specs --specs=nosys.specs)
else()
    set(DOTBOT_V3_LIBC_SPECS --specs=picolibc.specs)
endif()
message(STATUS "DotBot v3 C library: ${DOTBOT_V3_LIBC_SPECS}")

target_link_options(dotbot_v3_cpu INTERFACE
    -mcpu=cortex-m33 -mthumb -mfloat-abi=hard -mfpu=fpv5-sp-d16
    -nostartfiles ${DOTBOT_V3_LIBC_SPECS} -Wl,--gc-sections
    -T ${DOTBOT_V3_DIR}/sandbox_nrf5340_app.ld
    ${DOTBOT_V3_DIR}/swarmit_nsc_0.12.0.ld)   # implicit linker script: symbols only

# Upstream DotBot-libs is built with its own warning set; keep its noise
# (e.g. weak-alias attribute mismatches in the vector table) out of ours.
set(DOTBOT_LIBS_COMPILE_OPTIONS -Wno-missing-attributes -Wno-unused-variable)

# DotBot-libs' vector table and reset handler (nRF/System/cpu.c). Its
# .tdata copy loop must never see data: the linker script asserts that.
set(DOTBOT_V3_STARTUP ${DOTBOT_LIBS_DIR}/nRF/System/cpu.c)

function(dotbot_v3_add_image target)
    add_executable(${target} ${ARGN} ${DOTBOT_V3_STARTUP})
    set_target_properties(${target} PROPERTIES SUFFIX ".elf")
    target_link_libraries(${target} PRIVATE dotbot_v3_cpu m)
    target_compile_options(${target} PRIVATE
        $<$<COMPILE_LANGUAGE:C>:-Wall -Wno-strict-prototypes>)
    target_link_options(${target} PRIVATE
        -Wl,-Map=$<TARGET_FILE_DIR:${target}>/${target}.map)
    set_source_files_properties(${DOTBOT_V3_STARTUP} TARGET_DIRECTORY ${target}
        PROPERTIES COMPILE_OPTIONS "${DOTBOT_LIBS_COMPILE_OPTIONS}")
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${target}>
                $<TARGET_FILE_DIR:${target}>/${target}.bin
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${target}>
        COMMENT "${target}.bin (over-the-air sandbox image)")
endfunction()

# DotBot-libs sources, marked to build with its own warning set.
function(dotbot_v3_add_libs target)
    foreach(_src ${ARGN})
        target_sources(${target} PRIVATE ${DOTBOT_LIBS_DIR}/${_src})
        set_source_files_properties(${DOTBOT_LIBS_DIR}/${_src} TARGET_DIRECTORY ${target}
            PROPERTIES COMPILE_OPTIONS "${DOTBOT_LIBS_COMPILE_OPTIONS}")
    endforeach()
endfunction()
