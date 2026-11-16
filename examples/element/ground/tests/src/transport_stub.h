/* transport_stub.h — see transport_stub.c */

#ifndef TEST_TRANSPORT_STUB_H
#define TEST_TRANSPORT_STUB_H

#include <stdint.h>
#include <tapestry/csm.h>

#define STUB_MAX_QUEUE 16
#define STUB_QOS_TIERS 3   /* BEST_EFFORT, SOFT_RT, HARD_RT (wire.h) */

typedef struct {
    element_id_t    id;                    /* auto-ID result */
    int             n_total;
    int             n_total_after_retry;   /* 0: same as n_total */
    unsigned        negotiate_calls;
    unsigned        retry_calls;
    unsigned        sends[STUB_QOS_TIERS];
    element_state_t last_sent;
    element_state_t queue[STUB_MAX_QUEUE]; /* delivered by the next drain */
    int             n_queued;
    uint32_t        peer_clock[MAX_ELEMENTS];
} stub_transport_t;

extern stub_transport_t stub;

void stub_reset(element_id_t id, int n_total);

/* Queue one gossip frame from peer `id` for the next transport_drain(). */
void stub_queue_peer(element_id_t id, float x, float y, uint16_t health_flags);

#endif /* TEST_TRANSPORT_STUB_H */
