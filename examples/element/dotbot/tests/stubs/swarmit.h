/* Host stand-in for tapestry-os/boards/dotbot_v3/swarmit.h: the two SwarmIT
 * calls transceiver_mari.c makes, implemented by the test (src/main.c). */
#ifndef TEST_STUB_SWARMIT_H
#define TEST_STUB_SWARMIT_H

#include <stdint.h>

void     swarmit_send_raw_data(const uint8_t *packet, uint8_t length);
uint64_t swarmit_read_device_id(void);

#endif
