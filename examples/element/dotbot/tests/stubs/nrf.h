/* Host stand-in for the Nordic MDK, for transceiver_mari.c's barriers. */
#ifndef TEST_STUB_NRF_H
#define TEST_STUB_NRF_H
#define __DMB() __sync_synchronize()
#endif
