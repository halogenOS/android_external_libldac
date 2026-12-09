/*
 * SPDX-FileCopyrightText: The halogenOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "ldacBT_replay_abr.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define NUM_NFRM_IN_PKT (LDACBT_NFRM_TX_MAX - LDACBT_NFRM_TX_MIN + 1)

typedef struct ldacbt_replay_abr_record {
    LDAC_REPLAY_ABR_TICK tick;
    int nfrm_in_pkt;
    double neededRoomPackets[NUM_NFRM_IN_PKT];
} TICK_RECORD;

typedef struct ldacbt_replay_abr_rung {
    int frmlen;
    int nfrm_in_pkt;
} RUNG;

typedef struct ldacbt_replay_abr_memory_summary {
    unsigned int numTicks;
    unsigned int numBusyTicks;
    unsigned int numHeldTicks;
    int64_t busyLinkPackets;
    double linkLoadOfRememberedRungs;
    double meanFrames;
    double meanPackets;
} MEMORY_SUMMARY;

struct ldacbt_replay_abr {
    TICK_RECORD *pRecords;
    unsigned int capacity;
    unsigned int oldest;
    unsigned int numTicks;
    unsigned int numBusyTicks;
    unsigned int windowTicks;
    unsigned int linkHoldPackets;
    int frmlenMin;
    int frmlenMax;
    int callsOfFrame;
    int channelMode;
    int maxFrmlenOfNfrm[NUM_NFRM_IN_PKT];
    int rungsStale;
    RUNG rungs[NUM_NFRM_IN_PKT];
    int numRungs;
};

static int64_t max_int64(int64_t a, int64_t b)
{
    return a > b ? a : b;
}

static int has_drop(const LDAC_REPLAY_ABR_TICK *pTick)
{
    return pTick->queue_overflows > 0 || pTick->data_path_drops > 0;
}

static int is_held(const LDAC_REPLAY_ABR_TICK *pTick)
{
    return pTick->link_holds > 0 || has_drop(pTick);
}

static int is_busy(const LDAC_REPLAY_ABR_TICK *pTick)
{
    return pTick->queue_packets > 0 || is_held(pTick);
}

static unsigned int get_link_packets(const LDAC_REPLAY_ABR_TICK *pTick)
{
    return pTick->sent_packets > pTick->data_path_drops
                   ? pTick->sent_packets - pTick->data_path_drops
                   : 0;
}

static int64_t get_room_packets(HANDLE_LDAC_REPLAY_ABR hReplayAbr,
                                unsigned int queue_limit_packets, int nfrm_in_pkt)
{
    return (int64_t)queue_limit_packets - (int64_t)hReplayAbr->callsOfFrame * nfrm_in_pkt;
}

static unsigned int get_packets_ahead_in_tick(const LDAC_REPLAY_ABR_TICK *pTick, int nfrm_in_pkt)
{
    unsigned int packets = pTick->frames / (unsigned int)nfrm_in_pkt
                           + (pTick->frames % (unsigned int)nfrm_in_pkt != 0);
    return packets > 0 ? packets - 1 : 0;
}

static TICK_RECORD *get_record(HANDLE_LDAC_REPLAY_ABR hReplayAbr, unsigned int age_order)
{
    return &hReplayAbr->pRecords[(hReplayAbr->oldest + age_order) % hReplayAbr->capacity];
}

static void forget_ticks(HANDLE_LDAC_REPLAY_ABR hReplayAbr)
{
    hReplayAbr->oldest = 0;
    hReplayAbr->numTicks = 0;
    hReplayAbr->numBusyTicks = 0;
}

static void forget_oldest_tick(HANDLE_LDAC_REPLAY_ABR hReplayAbr)
{
    if (is_busy(&get_record(hReplayAbr, 0)->tick)) {
        hReplayAbr->numBusyTicks--;
    }
    hReplayAbr->oldest = (hReplayAbr->oldest + 1) % hReplayAbr->capacity;
    hReplayAbr->numTicks--;
}

static int holds_window_without_oldest_tick(HANDLE_LDAC_REPLAY_ABR hReplayAbr)
{
    int oldest_busy = is_busy(&get_record(hReplayAbr, 0)->tick);
    unsigned int busy = hReplayAbr->numBusyTicks - (oldest_busy ? 1 : 0);
    unsigned int clean = hReplayAbr->numTicks - hReplayAbr->numBusyTicks - (oldest_busy ? 0 : 1);
    return busy >= hReplayAbr->windowTicks || clean >= hReplayAbr->windowTicks;
}

static TICK_RECORD *remember_tick(HANDLE_LDAC_REPLAY_ABR hReplayAbr,
                                  const LDAC_REPLAY_ABR_TICK *pTick, int nfrm_in_pkt)
{
    TICK_RECORD *pRecord = get_record(hReplayAbr, hReplayAbr->numTicks);
    pRecord->tick = *pTick;
    pRecord->nfrm_in_pkt = nfrm_in_pkt;
    hReplayAbr->numTicks++;
    if (is_busy(pTick)) {
        hReplayAbr->numBusyTicks++;
    }
    while (holds_window_without_oldest_tick(hReplayAbr)) {
        forget_oldest_tick(hReplayAbr);
    }
    return pRecord;
}

static int build_rungs(HANDLE_LDAC_BT hLdacBt, HANDLE_LDAC_REPLAY_ABR hReplayAbr)
{
    int nfrm_in_pkt;
    int min_frmlen = ldacBT_get_min_frmlen_of_cm(hReplayAbr->channelMode);
    if (min_frmlen < 0) {
        return -1;
    }
    hReplayAbr->numRungs = 0;
    for (nfrm_in_pkt = LDACBT_NFRM_TX_MIN; nfrm_in_pkt <= LDACBT_NFRM_TX_MAX; ++nfrm_in_pkt) {
        int frmlen = hReplayAbr->maxFrmlenOfNfrm[nfrm_in_pkt - LDACBT_NFRM_TX_MIN];
        int nfrm_of_frmlen;
        if (frmlen < 0) {
            continue;
        }
        if (frmlen > hReplayAbr->frmlenMax) {
            frmlen = hReplayAbr->frmlenMax;
        }
        if (frmlen < hReplayAbr->frmlenMin || frmlen < min_frmlen) {
            continue;
        }
        if (hReplayAbr->numRungs > 0 &&
            hReplayAbr->rungs[hReplayAbr->numRungs - 1].frmlen == frmlen) {
            continue;
        }
        nfrm_of_frmlen = ldacBT_get_nfrm_in_pkt_of_frmlen(hLdacBt, frmlen);
        if (nfrm_of_frmlen < 0) {
            return -1;
        }
        hReplayAbr->rungs[hReplayAbr->numRungs].frmlen = frmlen;
        hReplayAbr->rungs[hReplayAbr->numRungs].nfrm_in_pkt = nfrm_of_frmlen;
        hReplayAbr->numRungs++;
    }
    hReplayAbr->rungsStale = 0;
    return 0;
}

static int forget_ticks_on_packing_change(HANDLE_LDAC_BT hLdacBt, HANDLE_LDAC_REPLAY_ABR hReplayAbr)
{
    int maxFrmlenOfNfrm[NUM_NFRM_IN_PKT];
    int nfrm_in_pkt;
    int callsOfFrame = ldacBT_get_encode_calls_of_frame(hLdacBt);
    int channelMode = ldacBT_get_channel_mode(hLdacBt);
    if (callsOfFrame < 1 || channelMode < 0) {
        return -1;
    }
    for (nfrm_in_pkt = LDACBT_NFRM_TX_MIN; nfrm_in_pkt <= LDACBT_NFRM_TX_MAX; ++nfrm_in_pkt) {
        maxFrmlenOfNfrm[nfrm_in_pkt - LDACBT_NFRM_TX_MIN] =
                ldacBT_get_max_frmlen_of_nfrm_in_pkt(hLdacBt, nfrm_in_pkt);
    }
    if (callsOfFrame != hReplayAbr->callsOfFrame || channelMode != hReplayAbr->channelMode ||
        memcmp(maxFrmlenOfNfrm, hReplayAbr->maxFrmlenOfNfrm, sizeof(maxFrmlenOfNfrm)) != 0) {
        hReplayAbr->callsOfFrame = callsOfFrame;
        hReplayAbr->channelMode = channelMode;
        memcpy(hReplayAbr->maxFrmlenOfNfrm, maxFrmlenOfNfrm, sizeof(maxFrmlenOfNfrm));
        forget_ticks(hReplayAbr);
        hReplayAbr->rungsStale = 1;
    }
    return 0;
}

static MEMORY_SUMMARY summarize_memory(HANDLE_LDAC_REPLAY_ABR hReplayAbr)
{
    MEMORY_SUMMARY summary = {
        .numTicks = hReplayAbr->numTicks,
        .numBusyTicks = hReplayAbr->numBusyTicks,
    };
    double frames = 0, packets = 0;
    unsigned int age_order, counted_ticks;
    for (age_order = 0; age_order < hReplayAbr->numTicks; ++age_order) {
        const TICK_RECORD *pRecord = get_record(hReplayAbr, age_order);
        if (is_busy(&pRecord->tick)) {
            summary.busyLinkPackets += get_link_packets(&pRecord->tick);
        }
        if (is_held(&pRecord->tick)) {
            summary.numHeldTicks++;
        }
        frames += pRecord->tick.frames;
        packets += (double)pRecord->tick.frames / pRecord->nfrm_in_pkt;
    }
    if (summary.numTicks == 0) {
        return summary;
    }
    summary.meanFrames = frames / summary.numTicks;
    summary.meanPackets = packets / summary.numTicks;
    counted_ticks = summary.numTicks > hReplayAbr->windowTicks ? summary.numTicks
                                                                : hReplayAbr->windowTicks;
    summary.linkLoadOfRememberedRungs = pow((double)summary.numHeldTicks / counted_ticks,
                                            1.0 / hReplayAbr->linkHoldPackets);
    return summary;
}

static double get_packets_waiting_for_link(HANDLE_LDAC_REPLAY_ABR hReplayAbr,
                                           const MEMORY_SUMMARY *pSummary, int nfrm_in_pkt)
{
    double load;
    if (pSummary->numHeldTicks == 0 || pSummary->meanPackets <= 0) {
        return 0;
    }
    load = pSummary->linkLoadOfRememberedRungs * pSummary->meanFrames / nfrm_in_pkt
           / pSummary->meanPackets;
    if (load >= 1) {
        return INFINITY;
    }
    return pow(load, hReplayAbr->linkHoldPackets + 1.0) / (1 - load);
}

/* Gets the frames the link sent on the tick in packets of "nfrm_in_pkt" into "pLinkFrames".
 * Returns 0 when the link set no limit on the tick. */
static int get_link_frames(const MEMORY_SUMMARY *pSummary, const LDAC_REPLAY_ABR_TICK *pTick,
                           int nfrm_in_pkt, int64_t *pLinkFrames)
{
    if (is_busy(pTick)) {
        *pLinkFrames = (int64_t)nfrm_in_pkt * get_link_packets(pTick);
        return 1;
    }
    if (pSummary->numBusyTicks == 0) {
        return 0;
    }
    *pLinkFrames = max_int64((int64_t)nfrm_in_pkt * pTick->sent_packets,
                             nfrm_in_pkt * pSummary->busyLinkPackets / pSummary->numBusyTicks);
    return 1;
}

static int64_t replay_largest_backlog_frames(HANDLE_LDAC_REPLAY_ABR hReplayAbr,
                                             const MEMORY_SUMMARY *pSummary, int nfrm_in_pkt)
{
    int64_t backlog_frames = 0, largest_frames = 0;
    unsigned int age_order;
    for (age_order = 0; age_order < hReplayAbr->numTicks; ++age_order) {
        const TICK_RECORD *pRecord = get_record(hReplayAbr, age_order);
        const LDAC_REPLAY_ABR_TICK *pTick = &pRecord->tick;
        int64_t link_frames;
        if (has_drop(pTick) && nfrm_in_pkt <= pRecord->nfrm_in_pkt) {
            int64_t room = get_room_packets(hReplayAbr, pTick->queue_limit_packets, nfrm_in_pkt);
            largest_frames =
                    max_int64(largest_frames, nfrm_in_pkt * (max_int64(room, 0) + 1));
            backlog_frames = 0;
            continue;
        }
        if (!get_link_frames(pSummary, pTick, nfrm_in_pkt, &link_frames)) {
            backlog_frames = 0;
            continue;
        }
        backlog_frames = max_int64(backlog_frames + pTick->frames - link_frames, 0);
        largest_frames = max_int64(largest_frames, backlog_frames);
    }
    return largest_frames;
}

static uint64_t get_queued_packets_of_rung(const TICK_RECORD *pRecord, int nfrm_in_pkt)
{
    uint64_t frames = (uint64_t)pRecord->tick.queue_packets * (uint64_t)pRecord->nfrm_in_pkt;
    return (frames + (uint64_t)nfrm_in_pkt - 1) / (uint64_t)nfrm_in_pkt;
}

static double get_needed_room_packets(HANDLE_LDAC_REPLAY_ABR hReplayAbr,
                                      const MEMORY_SUMMARY *pSummary, int nfrm_in_pkt,
                                      const TICK_RECORD *pRecord)
{
    double largest_backlog =
            (double)replay_largest_backlog_frames(hReplayAbr, pSummary, nfrm_in_pkt)
            / nfrm_in_pkt;
    double level = fmax(fmax((double)get_queued_packets_of_rung(pRecord, nfrm_in_pkt),
                             largest_backlog),
                        get_packets_waiting_for_link(hReplayAbr, pSummary, nfrm_in_pkt));
    return level + largest_backlog + get_packets_ahead_in_tick(&pRecord->tick, nfrm_in_pkt);
}

static void record_needed_room(HANDLE_LDAC_REPLAY_ABR hReplayAbr, TICK_RECORD *pRecord)
{
    MEMORY_SUMMARY summary = summarize_memory(hReplayAbr);
    int nfrm_in_pkt;
    for (nfrm_in_pkt = LDACBT_NFRM_TX_MIN; nfrm_in_pkt <= LDACBT_NFRM_TX_MAX; ++nfrm_in_pkt) {
        pRecord->neededRoomPackets[nfrm_in_pkt - LDACBT_NFRM_TX_MIN] =
                get_needed_room_packets(hReplayAbr, &summary, nfrm_in_pkt, pRecord);
    }
}

static int rung_fits(HANDLE_LDAC_REPLAY_ABR hReplayAbr, int nfrm_in_pkt,
                     unsigned int queue_limit_packets)
{
    double room = (double)get_room_packets(hReplayAbr, queue_limit_packets, nfrm_in_pkt);
    unsigned int age_order;
    for (age_order = 0; age_order < hReplayAbr->numTicks; ++age_order) {
        if (get_record(hReplayAbr, age_order)->neededRoomPackets[nfrm_in_pkt - LDACBT_NFRM_TX_MIN]
            > room) {
            return 0;
        }
    }
    return 1;
}

static int64_t get_room_after_bursts_packets(HANDLE_LDAC_REPLAY_ABR hReplayAbr,
                                             unsigned int queue_limit_packets, int nfrm_in_pkt)
{
    unsigned int age_order, most_ahead = 0;
    for (age_order = 0; age_order < hReplayAbr->numTicks; ++age_order) {
        unsigned int ahead =
                get_packets_ahead_in_tick(&get_record(hReplayAbr, age_order)->tick, nfrm_in_pkt);
        if (ahead > most_ahead) {
            most_ahead = ahead;
        }
    }
    return get_room_packets(hReplayAbr, queue_limit_packets, nfrm_in_pkt) - most_ahead;
}

static int pick_rung_without_fit(HANDLE_LDAC_REPLAY_ABR hReplayAbr,
                                 unsigned int queue_limit_packets)
{
    int rung, best = hReplayAbr->numRungs - 1;
    int64_t best_room = get_room_after_bursts_packets(hReplayAbr, queue_limit_packets,
                                                      hReplayAbr->rungs[best].nfrm_in_pkt);
    for (rung = hReplayAbr->numRungs - 1; rung >= 0; --rung) {
        int64_t room = get_room_after_bursts_packets(hReplayAbr, queue_limit_packets,
                                                     hReplayAbr->rungs[rung].nfrm_in_pkt);
        if (room >= 0) {
            return rung;
        }
        if (room > best_room) {
            best = rung;
            best_room = room;
        }
    }
    return best;
}

static int get_highest_rung_to_try(HANDLE_LDAC_REPLAY_ABR hReplayAbr, int nfrm_in_pkt)
{
    int rung = 0;
    while (rung < hReplayAbr->numRungs && hReplayAbr->rungs[rung].nfrm_in_pkt < nfrm_in_pkt) {
        ++rung;
    }
    return rung > 0 ? rung - 1 : 0;
}

static int pick_rung(HANDLE_LDAC_REPLAY_ABR hReplayAbr, unsigned int queue_limit_packets,
                     int nfrm_in_pkt)
{
    int highest = get_highest_rung_to_try(hReplayAbr, nfrm_in_pkt);
    int rung;
    for (rung = highest; rung < hReplayAbr->numRungs; ++rung) {
        if (rung_fits(hReplayAbr, hReplayAbr->rungs[rung].nfrm_in_pkt, queue_limit_packets)) {
            return rung;
        }
    }
    rung = pick_rung_without_fit(hReplayAbr, queue_limit_packets);
    return rung > highest ? rung : highest;
}

static int is_valid_range(int frmlenMin, int frmlenMax)
{
    return frmlenMin > 0 && frmlenMin <= frmlenMax;
}

HANDLE_LDAC_REPLAY_ABR ldac_replay_ABR_get_handle(void)
{
    return (HANDLE_LDAC_REPLAY_ABR)calloc(1, sizeof(struct ldacbt_replay_abr));
}

void ldac_replay_ABR_free_handle(HANDLE_LDAC_REPLAY_ABR hReplayAbr)
{
    if (hReplayAbr == NULL) {
        return;
    }
    free(hReplayAbr->pRecords);
    free(hReplayAbr);
}

int ldac_replay_ABR_init(HANDLE_LDAC_REPLAY_ABR hReplayAbr, unsigned int window_ticks,
                         unsigned int link_hold_packets, int frmlenMin, int frmlenMax)
{
    TICK_RECORD *pRecords;
    if (hReplayAbr == NULL || window_ticks < 1 ||
        window_ticks > LDAC_REPLAY_ABR_WINDOW_TICKS_MAX || link_hold_packets < 1 ||
        !is_valid_range(frmlenMin, frmlenMax)) {
        return -1;
    }
    pRecords = (TICK_RECORD *)calloc(2 * (size_t)window_ticks, sizeof(TICK_RECORD));
    if (pRecords == NULL) {
        return -1;
    }
    free(hReplayAbr->pRecords);
    memset(hReplayAbr, 0, sizeof(*hReplayAbr));
    hReplayAbr->pRecords = pRecords;
    hReplayAbr->capacity = 2 * window_ticks;
    hReplayAbr->windowTicks = window_ticks;
    hReplayAbr->linkHoldPackets = link_hold_packets;
    hReplayAbr->frmlenMin = frmlenMin;
    hReplayAbr->frmlenMax = frmlenMax;
    hReplayAbr->rungsStale = 1;
    return 0;
}

int ldac_replay_ABR_set_frmlen_range(HANDLE_LDAC_REPLAY_ABR hReplayAbr, int frmlenMin,
                                     int frmlenMax)
{
    if (hReplayAbr == NULL || !is_valid_range(frmlenMin, frmlenMax)) {
        return -1;
    }
    hReplayAbr->frmlenMin = frmlenMin;
    hReplayAbr->frmlenMax = frmlenMax;
    hReplayAbr->rungsStale = 1;
    return 0;
}

int ldac_replay_ABR_reset(HANDLE_LDAC_REPLAY_ABR hReplayAbr)
{
    if (hReplayAbr == NULL) {
        return -1;
    }
    forget_ticks(hReplayAbr);
    return 0;
}

int ldac_replay_ABR_proc(HANDLE_LDAC_BT hLdacBt, HANDLE_LDAC_REPLAY_ABR hReplayAbr,
                         const LDAC_REPLAY_ABR_TICK *pTick, unsigned int flagEnable)
{
    int frmlen, nfrm_in_pkt, rung;
    if (hLdacBt == NULL || hReplayAbr == NULL || pTick == NULL || hReplayAbr->pRecords == NULL) {
        return LDAC_REPLAY_ABR_E_ARGUMENT;
    }
    frmlen = ldacBT_get_frmlen(hLdacBt);
    nfrm_in_pkt = ldacBT_get_nfrm_in_tx_pkt(hLdacBt);
    if (frmlen < 0 || nfrm_in_pkt < LDACBT_NFRM_TX_MIN ||
        forget_ticks_on_packing_change(hLdacBt, hReplayAbr) != 0) {
        return LDAC_REPLAY_ABR_E_ENCODER;
    }
    record_needed_room(hReplayAbr, remember_tick(hReplayAbr, pTick, nfrm_in_pkt));
    if (!flagEnable) {
        return frmlen;
    }
    if (hReplayAbr->rungsStale && build_rungs(hLdacBt, hReplayAbr) != 0) {
        return LDAC_REPLAY_ABR_E_ENCODER;
    }
    if (hReplayAbr->numRungs == 0) {
        return LDAC_REPLAY_ABR_E_NO_RUNG;
    }
    rung = pick_rung(hReplayAbr, pTick->queue_limit_packets, nfrm_in_pkt);
    if (hReplayAbr->rungs[rung].frmlen == frmlen &&
        hReplayAbr->rungs[rung].nfrm_in_pkt == nfrm_in_pkt) {
        return frmlen;
    }
    if (ldacBT_set_frmlen(hLdacBt, hReplayAbr->rungs[rung].frmlen) != 0) {
        return LDAC_REPLAY_ABR_E_ENCODER;
    }
    return ldacBT_get_frmlen(hLdacBt);
}
