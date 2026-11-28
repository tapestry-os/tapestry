# DotBot v3 element: SwarmIT sandbox images, built with plain CMake + GCC
# (there is no Zephyr on a sandboxed DotBot; see tapestry-os/boards/dotbot_v3).
#
#   cmake -S tapestry/examples/element/dotbot -B build-dotbot -G Ninja \
#         [-DCHOREO=leak/leak] [-DDOTBOT_SOLO=ON]
#   cmake --build build-dotbot
#   dotbot swarm flash build-dotbot/dotbot.bin -y      # over the air
#
# Targets:
#   dotbot  the Tapestry element (Choreo runtime, Mari gossip, LH2 pose)
#   hello   bring-up: LED + watchdog, no Tapestry
#
# Options:
#   CHOREO       the script, as examples/<CHOREO>.choreo.toml (default leak/leak);
#                compiled into choreo_script.h at build time by choreoc
#   DOTBOT_SOLO  run alone when no peer answers auto-ID (one-robot bring-up)
#   DOTBOT_DEAD_RECKONING  no LH2: place by hand, wheel encoders only
#   DOTBOT_FIELD_MM        field side in mm (2000; 1266.25 with dead reckoning)
#   DOTBOT_FIELD_X_MM / DOTBOT_FIELD_Y_MM
#                          the field's top-left corner in the LH2 site frame
#                          (1500, 1500: where `dotbot config init` puts it)
#   DOTBOT_ARENA_W_MM / DOTBOT_ARENA_H_MM
#                          a rectangular arena from that corner, mm (default:
#                          the square field). DOTBOT_FIELD_MM still sets the
#                          scale; make it the longer side. The robots stay
#                          inside, and y = 0 is the arena's bottom edge.
#   DOTBOT_CRUISE_MM_S     cruise speed, mm/s (240, the Cutebots' pace)
#   DOTBOT_ODOM_SCALE      wheel-count scale for this robot (1.0; calibrate with
#                          examples/element/dotbot/bench.choreo.toml)
#   DOTBOT_LED_OFF         keep the status LED dark (a robot whose LH2 fails when it lights)
#   DOTBOT_VIRTUAL_LEAK    pretend leak sensor (a disc in the field); otherwise
#                          the robot learns the leak only from a peer's fact
cmake_minimum_required(VERSION 3.20.0)

set(CMAKE_TOOLCHAIN_FILE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../tapestry-os/boards/dotbot_v3/toolchain-gcc-arm.cmake
    CACHE FILEPATH "ARM GCC toolchain")
project(tapestry_dotbot_element C ASM)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../../tapestry-os/boards/dotbot_v3/dotbot_v3.cmake)

set(CHOREO "leak/leak" CACHE STRING "Choreo script: examples/<CHOREO>.choreo.toml")
option(DOTBOT_SOLO "Run alone when auto-ID hears no peer" OFF)
option(DOTBOT_DEAD_RECKONING "No LH2: place by hand, wheel encoders only" OFF)
option(DOTBOT_VIRTUAL_LEAK "Pretend leak sensor: a disc in the field (lone-robot tests)" OFF)
option(DOTBOT_LED_OFF "Keep the status LED dark (a robot whose LH2 fails when it lights)" OFF)
# The field WORLD_SIZE (100 units) spans. Dead reckoning defaults to the
# Cutebot board (1266.25 mm), whose script geometry is tuned on hardware.
if(DOTBOT_DEAD_RECKONING)
    set(_field_default 1266.25)
else()
    set(_field_default 2000)
endif()
set(DOTBOT_FIELD_MM ${_field_default} CACHE STRING "Field side, mm (= 100 logical units)")
set(DOTBOT_FIELD_X_MM 1500 CACHE STRING "Field's top-left corner x in the LH2 site frame, mm (site.toml areas.field)")
set(DOTBOT_FIELD_Y_MM 1500 CACHE STRING "Field's top-left corner y in the LH2 site frame, mm (site.toml areas.field)")
set(DOTBOT_ARENA_W_MM "" CACHE STRING "Arena width (site x), mm; empty = DOTBOT_FIELD_MM")
set(DOTBOT_ARENA_H_MM "" CACHE STRING "Arena height (site y), mm; empty = DOTBOT_FIELD_MM")
if(DOTBOT_ARENA_W_MM STREQUAL "")
    set(_arena_w ${DOTBOT_FIELD_MM})
else()
    set(_arena_w ${DOTBOT_ARENA_W_MM})
endif()
if(DOTBOT_ARENA_H_MM STREQUAL "")
    set(_arena_h ${DOTBOT_FIELD_MM})
else()
    set(_arena_h ${DOTBOT_ARENA_H_MM})
endif()
set(DOTBOT_CRUISE_MM_S 240 CACHE STRING "Cruise speed at full tracking force, mm/s")
set(DOTBOT_ODOM_SCALE 1.0 CACHE STRING "Wheel-count scale for this robot (bench.choreo.toml: real / estimated travel)")

# ── hello: bring-up image ────────────────────────────────────────────────────
dotbot_v3_add_image(hello src/hello.c)
dotbot_v3_add_libs(hello bsp/nrf/timer.c bsp/nrf/gpio.c)

# ── dotbot: the Tapestry element ─────────────────────────────────────────────
set(OS     ${TAPESTRY_REPO_ROOT}/tapestry-os)
set(GROUND ${TAPESTRY_REPO_ROOT}/examples/element/ground)

# The Choreo script, compiled at build time.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(CHOREO_TOML ${TAPESTRY_REPO_ROOT}/examples/${CHOREO}.choreo.toml)
if(NOT EXISTS ${CHOREO_TOML})
    message(FATAL_ERROR "CHOREO=${CHOREO}: ${CHOREO_TOML} not found")
endif()
set(GEN_DIR ${CMAKE_CURRENT_BINARY_DIR}/gen)
add_custom_command(
    OUTPUT  ${GEN_DIR}/choreo_script.h
    COMMAND ${CMAKE_COMMAND} -E make_directory ${GEN_DIR}
    COMMAND ${Python3_EXECUTABLE} ${TAPESTRY_REPO_ROOT}/sdk/tools/choreoc.py
            ${CHOREO_TOML} -o ${GEN_DIR}/choreo_script.h
    DEPENDS ${CHOREO_TOML} ${TAPESTRY_REPO_ROOT}/sdk/tools/choreoc.py
    COMMENT "choreoc: ${CHOREO}.choreo.toml -> choreo_script.h")
add_custom_target(dotbot_choreo_script DEPENDS ${GEN_DIR}/choreo_script.h)

dotbot_v3_add_image(dotbot
    src/main.c
    # L4 world model + facts, L5 SCR, L6 BSE, L7 Choreo
    ${OS}/subsys/csm/world_model.c
    ${OS}/subsys/csm/facts.c
    ${OS}/subsys/scr/scr.c
    ${OS}/subsys/bse/bse.c
    ${OS}/subsys/choreo/choreo.c
    # L3: auto-ID, gossip, shared-fact duties, over Mari
    ${OS}/subsys/transport/transport.c
    ${OS}/subsys/transport/gossip.c
    ${OS}/subsys/transport/transceiver_mari.c
    # the shared ground-element core
    ${GROUND}/ground.c
    ${GROUND}/ground_element.c
    # DotBot v3: platform (time, sleep, logs) and substrate
    ${OS}/boards/dotbot_v3/dotbot_platform.c
    ${OS}/boards/dotbot_v3/dotbot_compat.c
    ${OS}/boards/dotbot_v3/substrate_dotbot.c)
add_dependencies(dotbot dotbot_choreo_script)

# Inria's control core and the drivers it needs (DotBot-firmware 1.26.0's
# sandbox dotbot app links the same set).
dotbot_v3_add_libs(dotbot
    bsp/nrf/board.c bsp/nrf/gpio.c bsp/nrf/timer.c bsp/nrf/qdec.c bsp/nrf/pwm.c
    drv/protocol/protocol.c drv/rgbled_pwm/rgbled_pwm.c drv/motors/motors.c
    drv/wheel_control/wheel_control.c drv/pose_estimator/pose_estimator.c
    drv/steering/steering.c drv/lh2_fusion/lh2_fusion.c
    drv/lh2_geometry/lh2_geometry.c drv/dotbot_control/dotbot_control.c)

target_include_directories(dotbot PRIVATE
    src                                        # ground_config.h
    ${GEN_DIR}                                 # choreo_script.h
    ${GROUND}                                  # ground.h, ground_element.h
    ${OS}/include                              # <tapestry/*.h>
    ${TAPESTRY_REPO_ROOT}/sdk/include          # <tapestry/choreo.h>
    ${OS}/subsys/transport                     # gossip.h, transceiver_mari.h
    ${OS}/subsys/csm)
# Zephyr stand-ins for transport.c/gossip.c, and the Kconfig values.
target_include_directories(dotbot BEFORE PRIVATE ${OS}/boards/dotbot_v3/zephyr_compat)
# zephyr_stdint.h, as every Zephyr build applies it: uint32_t is unsigned int
# (same 32-bit ABI), so the Tapestry sources' printf formats match.
target_compile_options(dotbot PRIVATE
    -imacros ${TAPESTRY_WEST_TOPDIR}/zephyr/include/zephyr/toolchain/zephyr_stdint.h
    -include ${OS}/boards/dotbot_v3/tapestry_dotbot_config.h)
target_compile_definitions(dotbot PRIVATE
    # Same membership hold as the Cutebot (element/cutebot/CMakeLists.txt).
    CHOREO_MEMBERSHIP_HOLD_MS=3000u
    CHOREO_REMOTE_ADOPT_HOLD_MS=3000u
    DOTBOT_MM_PER_UNIT=\(\(float\)${DOTBOT_FIELD_MM}/100.0f\)
    # Site y grows down, Tapestry's up: y = 0 is the arena's bottom edge.
    DOTBOT_FIELD_X0_MM=\(\(float\)${DOTBOT_FIELD_X_MM}\)
    DOTBOT_FIELD_Y0_MM=\(\(float\)${DOTBOT_FIELD_Y_MM}+\(float\)${_arena_h}\)
    DOTBOT_ARENA_W_MM=\(\(float\)${_arena_w}\)
    DOTBOT_ARENA_H_MM=\(\(float\)${_arena_h}\)
    DOTBOT_ODOM_SCALE=\(\(float\)${DOTBOT_ODOM_SCALE}\)
    DOTBOT_CRUISE_MM_S=\(\(float\)${DOTBOT_CRUISE_MM_S}\)
    $<$<BOOL:${DOTBOT_DEAD_RECKONING}>:DOTBOT_DEAD_RECKONING>
    $<$<BOOL:${DOTBOT_VIRTUAL_LEAK}>:DOTBOT_VIRTUAL_LEAK>
    $<$<BOOL:${DOTBOT_LED_OFF}>:DOTBOT_LED_OFF>
    $<$<BOOL:${DOTBOT_SOLO}>:GROUND_ALLOW_SOLO GROUND_QUORUM_MIN=0 GROUND_QUORUM_TARGET=0>)
# Float formatting in the event log lines; room for it (and Tapestry's call
# depth) on the stack, and for newlib's dtoa on the bounded heap.
target_link_options(dotbot PRIVATE -u _printf_float
    -Wl,--defsym=__STACKSIZE__=8192 -Wl,--defsym=__HEAPSIZE__=4096)
