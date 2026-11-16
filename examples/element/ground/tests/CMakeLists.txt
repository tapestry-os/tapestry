# Unit tests for the shared ground-element runtime (ground_element.c):
# start barrier, discovery -> TARGET fact, stop-on-discovery, quorum
# gating and gossip cadence, run on native_sim against the real L4-L7 code
# with a stub transport.
#
#   west build -p always -b native_sim/native/64 tapestry/examples/element/ground/tests
#   ./build/zephyr/zephyr.exe
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(test_ground_element)

set(REPO_ROOT        ${CMAKE_CURRENT_SOURCE_DIR}/../../../..)
set(TAPESTRY_OS_ROOT ${REPO_ROOT}/tapestry-os)

# The script under test is the leak demo (discovery + shared fact), compiled
# from its .choreo.toml at build time rather than checked in.
set(CHOREO_TOML ${REPO_ROOT}/examples/leak/leak.choreo.toml)
set(GEN_DIR     ${CMAKE_CURRENT_BINARY_DIR}/gen)
add_custom_command(
    OUTPUT  ${GEN_DIR}/choreo_script.h
    COMMAND ${CMAKE_COMMAND} -E make_directory ${GEN_DIR}
    COMMAND ${Python3_EXECUTABLE} ${REPO_ROOT}/sdk/tools/choreoc.py
            ${CHOREO_TOML} -o ${GEN_DIR}/choreo_script.h
    DEPENDS ${CHOREO_TOML} ${REPO_ROOT}/sdk/tools/choreoc.py
    COMMENT "choreoc: leak.choreo.toml -> choreo_script.h"
)
add_custom_target(choreo_script_h DEPENDS ${GEN_DIR}/choreo_script.h)
add_dependencies(app choreo_script_h)

target_sources(app PRIVATE
    src/main.c
    src/transport_stub.c
    ../ground.c
    ../ground_element.c
    ${TAPESTRY_OS_ROOT}/subsys/scr/scr.c
    ${TAPESTRY_OS_ROOT}/subsys/bse/bse.c
    ${TAPESTRY_OS_ROOT}/subsys/choreo/choreo.c
    ${TAPESTRY_OS_ROOT}/subsys/csm/world_model.c
    ${TAPESTRY_OS_ROOT}/subsys/csm/facts.c
    ${TAPESTRY_OS_ROOT}/boards/substrate_null.c)

target_include_directories(app PRIVATE
    ${TAPESTRY_OS_ROOT}/include          # <tapestry/csm.h>, transport.h, substrate.h
    ${REPO_ROOT}/sdk/include             # <tapestry/choreo.h>
    ${CMAKE_CURRENT_SOURCE_DIR}/..       # ground.h, ground_element.h
    src                                  # ground_config.h (test tuning)
    ${GEN_DIR})                          # choreo_script.h

# Same membership hold as the Cutebot app (its CMakeLists.txt explains why).
target_compile_definitions(app PRIVATE
    CHOREO_MEMBERSHIP_HOLD_MS=3000u
    CHOREO_REMOTE_ADOPT_HOLD_MS=3000u)
