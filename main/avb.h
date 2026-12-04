// AVB glue: the L2 frame dispatcher and the AVB control task.
//
//   EMAC receive task (core 0)          AVB control task (core 1)
//   --------------------------          -------------------------
//   gPTP  0x88F7  -> gptp queue
//   AAF   0x22F0  -> jitter buffer      AVDECC (ADP/AECP/ACMP), MSRP, MVRP
//   CRF   0x22F0  -> rate/lock            <- queue of whole frames
//   ADP/AECP/ACMP, MSRP, MVRP  --------->  binding -> avtp_rx + srp + filter
//   everything else -> lwIP
//
// The data path (AAF) never leaves the receive task; the control plane never
// runs on the audio core.

#ifndef AVB_H
#define AVB_H

#include <stdint.h>
#include "esp_err.h"

typedef struct {
    uint32_t ptp, aaf, crf, control, msrp, other_avtp, vlan_tagged;
    uint32_t control_dropped;
} avb_rx_stats_t;

esp_err_t avb_start(void);
void avb_get_rx_stats(avb_rx_stats_t *out);

#endif // AVB_H
