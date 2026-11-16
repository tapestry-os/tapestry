/*
 * transport_stub.c — the L3 calls ground_element.c makes, for host tests.
 *
 * Auto-ID returns a configured id/n_total; sends are counted per QoS and the
 * last frame kept; drain delivers whatever peer frames the test queued, the
 * same way the real gossip drain does (wm_receive_gossip per frame).
 */

#include <string.h>
#include <tapestry/csm.h>
#include <tapestry/transport.h>

#include "transport_stub.h"

stub_transport_t stub;

void stub_reset(element_id_t id, int n_total)
{
    memset(&stub, 0, sizeof(stub));
    stub.id      = id;
    stub.n_total = n_total;
}

void stub_queue_peer(element_id_t id, float x, float y, uint16_t health_flags)
{
    if (stub.n_queued >= STUB_MAX_QUEUE) {
        return;
    }
    element_state_t *s = &stub.queue[stub.n_queued++];
    memset(s, 0, sizeof(*s));
    s->id            = id;
    s->position.x    = x;
    s->position.y    = y;
    s->orientation   = orientation_identity();
    s->logical_clock = ++stub.peer_clock[id];   /* strictly newer each frame */
    s->update_seq    = s->logical_clock;
    s->energy_level  = 100;
    s->health_flags  = health_flags;
}

element_id_t transport_negotiate_id(int *n_total)
{
    stub.negotiate_calls++;
    *n_total = stub.n_total;
    return stub.id;
}

element_id_t transport_negotiate_id_retry(element_id_t id, int *n_total)
{
    stub.retry_calls++;
    *n_total = stub.n_total_after_retry ? stub.n_total_after_retry : stub.n_total;
    return id;
}

void transport_send(const element_state_t *state, uint8_t qos)
{
    if (qos < STUB_QOS_TIERS) {
        stub.sends[qos]++;
    }
    stub.last_sent = *state;
}

int transport_drain(world_model_t *wm, element_id_t own_id)
{
    (void)own_id;
    /* The real drain (gossip.c) gives the fact table its per-boot epoch on
     * first use; facts cannot be published before that. */
    if (!wm->facts.epoch_set) {
        wm_fact_set_epoch(wm, 0xBEEFu);
    }
    int n = stub.n_queued;
    for (int i = 0; i < n; i++) {
        wm_receive_gossip(wm, &stub.queue[i]);
    }
    stub.n_queued = 0;
    return n;
}
