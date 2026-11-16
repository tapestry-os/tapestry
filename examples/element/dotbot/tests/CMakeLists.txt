# Host tests for the DotBot's Mari transceiver (tapestry-os/subsys/transport/
# transceiver_mari.c): the relay's bundle format, own-echo filtering, queue
# overflow, malformed input, and uplink framing. The SwarmIT calls are
# stubbed (stubs/), so the real source runs on native_sim.
#
#   west build -p always -b native_sim/native/64 tapestry/examples/element/dotbot/tests
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(test_transceiver_mari)

set(OS ${CMAKE_CURRENT_SOURCE_DIR}/../../../../tapestry-os)

target_sources(app PRIVATE
    src/main.c
    ${OS}/subsys/transport/transceiver_mari.c)

target_include_directories(app BEFORE PRIVATE stubs)   # swarmit.h, nrf.h
target_include_directories(app PRIVATE
    ${OS}/include
    ${OS}/subsys/transport)
