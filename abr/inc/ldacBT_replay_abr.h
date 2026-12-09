/*
 * SPDX-FileCopyrightText: The halogenOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef LDACBT_REPLAY_ABR_H
#define LDACBT_REPLAY_ABR_H

/* Adaptive bit rate for LDAC that picks the frame length from what the send queue and the link
 * did in the last encoder ticks.
 *
 * Rungs
 *   For each number of frames per packet k from LDACBT_NFRM_TX_MIN to LDACBT_NFRM_TX_MAX, the
 *   rung is the longest frame length at which the encoder puts k frames into a packet
 *   (ldacBT_get_max_frmlen_of_nfrm_in_pkt()), limited to the highest frame length of the range.
 *   Rungs below the lowest frame length of the range are left out, and rungs with the same frame
 *   length are one rung, which carries as many frames per packet as that frame length allows
 *   (ldacBT_get_nfrm_in_pkt_of_frmlen()). Each rung sends fewer packets than the rung above it,
 *   and no other frame length sends fewer packets at more audio data. The rungs follow the MTU of
 *   the encoder and the range.
 *
 * Ticks
 *   The program reports each encoder tick in an LDAC_REPLAY_ABR_TICK: the packets in the send
 *   queue at the tick, and what happened since the tick before: packets taken from the queue by
 *   the data path, link holds, queue overflows, packets dropped by the data path, and frames put
 *   into the queue, as well as the queue limit. The send queue drops the packets in it when they
 *   are more than the limit minus the ldacBT_encode() calls of the arriving packet. A packet of k
 *   frames takes c_k calls, k times ldacBT_get_encode_calls_of_frame(), or fewer when the program
 *   counts only the calls made in the tick. The handle assumes the worst case for each tick: c_k
 *   calls for each arriving packet, and all packets of the tick in the queue before the data path
 *   takes any of them.
 *   A tick is busy when the data path held a packet back, packets were left in the queue, the
 *   queue overflowed or the data path dropped a packet: on a busy tick the link limited how many
 *   packets left the queue. Otherwise the tick is clean: the link took every packet the encoder
 *   made, so the packets taken do not show how many the link could take. A busy tick is held when
 *   the data path held a packet back, the queue overflowed or the data path dropped a packet: on a
 *   held tick the link had all the packets it takes. Packets left in the queue alone do not make a
 *   tick held, since a link that carries every packet can still find one in the queue at the tick.
 *
 * Memory
 *   The handle remembers the most recent ticks until they contain "window_ticks" clean ticks or
 *   "window_ticks" busy ticks, so the memory covers more ticks when busy and clean ticks mix. The
 *   memory starts empty when ldacBT_get_encode_calls_of_frame(), the channel mode or the longest
 *   frame length for any number of frames per packet changes, as with a new MTU, channel mode or a
 *   sampling frequency with a different number of calls per frame, and when the program calls
 *   ldac_replay_ABR_reset().
 *
 * Decision
 *   The room R_k = limit - c_k of rung k is the room for queued packets next to the calls of an
 *   arriving packet, at the queue limit of the current tick.
 *   For rung k, the handle replays the remembered ticks as a queue that receives the frames of
 *   each tick in packets of k frames and sends what the link sent: the packets taken minus the
 *   packets dropped by the data path on a busy tick, and on a clean tick at least the mean of that
 *   over the busy ticks in memory, without a limit when there is no busy tick in memory. On a tick
 *   with an overflow or a drop, the replay of every rung with at most as many frames per packet as
 *   the encoder ran at reaches one packet more than its room at the queue limit of that tick, and
 *   its queue is emptied. The largest backlog of the replay is M_k.
 *   The handle divides the held ticks in memory by the remembered ticks, or by "window_ticks"
 *   when fewer ticks are remembered. With a geometric number of packets at the link, this share is
 *   the chance that the link has all "link_hold_packets" packets it takes, and its
 *   "link_hold_packets"-th root is the load of the link at the packet rates the encoder ran at.
 *   The handle scales the load to the packet rate of rung k and takes the expected number of
 *   packets waiting in front of the link, S_k = load^(link_hold_packets + 1) / (1 - load).
 *   At each tick, rung k needs room for the largest of the queued packets, M_k and S_k, plus M_k
 *   again, plus the packets of the tick that arrive ahead of the last one. The queued packets carry
 *   the frames per packet the encoder ran at, and the handle counts their frames in packets of k
 *   frames. The handle remembers
 *   this room with the tick. Rung k fits when R_k is at least the room rung k needed at every
 *   remembered tick. A clean tick shows only that the link carried the packets of the rung the
 *   encoder ran at, so the handle tries rungs above it one at a time: it considers only rungs up
 *   to one rung above the packet rate of the tick. Among those, it runs the encoder at the highest
 *   rung that fits, and sets the frame length again when the encoder runs at the frame length of
 *   that rung but puts fewer frames into a packet, as before the first ldacBT_set_frmlen() at an
 *   MTU above that of 2-DH5 links. When none fits, it runs the encoder at the lowest rung whose room R_k holds
 *   the packets ahead of the last one in every remembered tick, and when no rung has that room, at
 *   the rung that lacks the least of it. A rung that stops fitting is left at once, however many
 *   rungs down the next fitting one is, and the handle climbs back once no remembered tick needs
 *   more room than R_k.
 *
 * Use
 * - The program creates a handle with ldac_replay_ABR_get_handle() and initializes it with
 *   ldac_replay_ABR_init().
 * - The program changes the range with ldac_replay_ABR_set_frmlen_range(), without clearing the
 *   memory.
 * - The program clears the memory with ldac_replay_ABR_reset() when the ticks it remembers no
 *   longer tell what the link does, as when the stream starts again after a pause.
 * - The program calls ldac_replay_ABR_proc() at every encoder tick, before it encodes the frames of
 *   the tick. With flagEnable set to 0, the handle remembers the tick without picking a rung or
 *   changing the frame length.
 * - The program releases the handle with ldac_replay_ABR_free_handle().
 */

#ifdef __cplusplus
extern "C" {
#endif

#ifndef LDAC_REPLAY_ABR_API
#define LDAC_REPLAY_ABR_API
#endif /* LDAC_REPLAY_ABR_API */

#include <ldacBT.h> /* HANDLE_LDAC_BT */
#include <limits.h>
#include <stdint.h>

/* The most window ticks for which the replay of a full memory fits in 64-bit integers. */
#define LDAC_REPLAY_ABR_WINDOW_TICKS_MAX \
    (INT64_MAX / (2 * LDACBT_NFRM_TX_MAX * (int64_t)UINT_MAX))

/* Failures of ldac_replay_ABR_proc(). */
typedef enum ldacbt_replay_abr_error {
    /* A handle or the tick is missing, or the replay ABR handle is not initialized. */
    LDAC_REPLAY_ABR_E_ARGUMENT = -1,
    /* The LDAC handle failed, and ldacBT_get_error_code() tells why. */
    LDAC_REPLAY_ABR_E_ENCODER = -2,
    /* No rung lies in the range. */
    LDAC_REPLAY_ABR_E_NO_RUNG = -3,
} LDAC_REPLAY_ABR_ERROR;

/* LDAC replay ABR handle type */
typedef struct ldacbt_replay_abr * HANDLE_LDAC_REPLAY_ABR;

/* What happened to the send queue in one encoder tick. */
typedef struct ldacbt_replay_abr_tick {
    /* Packets in the send queue at the tick. */
    unsigned int queue_packets;
    /* Packets taken from the send queue by the data path since the tick before. */
    unsigned int sent_packets;
    /* Times the data path held a packet back since the tick before, because the link had all the
     * packets it takes. */
    unsigned int link_holds;
    /* Times the send queue overflowed and dropped the packets in it since the tick before. */
    unsigned int queue_overflows;
    /* Packets dropped by the data path after it took them from the send queue, since the tick
     * before. */
    unsigned int data_path_drops;
    /* Frames in the packets put into the send queue since the tick before. */
    unsigned int frames;
    /* Limit of the send queue, in ldacBT_encode() calls of the arriving packet and packets in the
     * queue. */
    unsigned int queue_limit_packets;
} LDAC_REPLAY_ABR_TICK;

/* Allocation of LDAC replay ABR handle.
 *  Format
 *      HANDLE_LDAC_REPLAY_ABR  ldac_replay_ABR_get_handle( void );
 *  Return value
 *      HANDLE_LDAC_REPLAY_ABR for success, NULL for failure.
 */
LDAC_REPLAY_ABR_API HANDLE_LDAC_REPLAY_ABR ldac_replay_ABR_get_handle(void);

/* Release of LDAC replay ABR handle.
 *  Format
 *      void  ldac_replay_ABR_free_handle( HANDLE_LDAC_REPLAY_ABR );
 *  Arguments
 *      hReplayAbr    HANDLE_LDAC_REPLAY_ABR    LDAC replay ABR handle, or NULL.
 */
LDAC_REPLAY_ABR_API void ldac_replay_ABR_free_handle(HANDLE_LDAC_REPLAY_ABR hReplayAbr);

/* Initialize LDAC replay ABR, with an empty memory.
 *  Format
 *      int  ldac_replay_ABR_init( HANDLE_LDAC_REPLAY_ABR, unsigned int, unsigned int, int, int );
 *  Arguments
 *      hReplayAbr          HANDLE_LDAC_REPLAY_ABR  LDAC replay ABR handle.
 *      window_ticks        unsigned int            number of clean or of busy ticks the handle
 *                                                  remembers, from 1 to
 *                                                  LDAC_REPLAY_ABR_WINDOW_TICKS_MAX.
 *      link_hold_packets   unsigned int            packets the link takes before the data path
 *                                                  holds the next one back, at least 1.
 *      frmlenMin           int                     lowest frame length, as for
 *                                                  ldac_replay_ABR_set_frmlen_range().
 *      frmlenMax           int                     highest frame length, as for
 *                                                  ldac_replay_ABR_set_frmlen_range().
 *  Return value
 *      int: 0 for success, -1 for failure.
 */
LDAC_REPLAY_ABR_API int ldac_replay_ABR_init(HANDLE_LDAC_REPLAY_ABR hReplayAbr,
                                             unsigned int window_ticks,
                                             unsigned int link_hold_packets, int frmlenMin,
                                             int frmlenMax);

/* Setup the range of frame lengths for LDAC replay ABR, without clearing the memory.
 *  Format
 *      int  ldac_replay_ABR_set_frmlen_range( HANDLE_LDAC_REPLAY_ABR, int, int );
 *  Arguments
 *      hReplayAbr      HANDLE_LDAC_REPLAY_ABR  LDAC replay ABR handle.
 *      frmlenMin       int                     lowest frame length.
 *      frmlenMax       int                     highest frame length.
 *  Return value
 *      int: 0 for success, -1 for failure.
 *  Remarks
 *    Frame lengths are lengths of the "ldac_transport_frame", frame header included, as for
 *    ldacBT_set_frmlen(), and must satisfy 0 < frmlenMin <= frmlenMax.
 */
LDAC_REPLAY_ABR_API int ldac_replay_ABR_set_frmlen_range(HANDLE_LDAC_REPLAY_ABR hReplayAbr,
                                                         int frmlenMin, int frmlenMax);

/* Clear the memory of LDAC replay ABR, keeping the window, the link hold packets and the range.
 *  Format
 *      int  ldac_replay_ABR_reset( HANDLE_LDAC_REPLAY_ABR );
 *  Arguments
 *      hReplayAbr      HANDLE_LDAC_REPLAY_ABR  LDAC replay ABR handle.
 *  Return value
 *      int: 0 for success, -1 for failure.
 */
LDAC_REPLAY_ABR_API int ldac_replay_ABR_reset(HANDLE_LDAC_REPLAY_ABR hReplayAbr);

/* LDAC replay ABR main process, once per encoder tick.
 *  Format
 *      int  ldac_replay_ABR_proc( HANDLE_LDAC_BT, HANDLE_LDAC_REPLAY_ABR,
 *                                 const LDAC_REPLAY_ABR_TICK *, unsigned int );
 *  Arguments
 *      hLdacBt        HANDLE_LDAC_BT            LDAC handle, initialized for encoding.
 *      hReplayAbr     HANDLE_LDAC_REPLAY_ABR    LDAC replay ABR handle.
 *      pTick          const LDAC_REPLAY_ABR_TICK *  the tick.
 *      flagEnable     unsigned int              1 when the handle may change the frame length,
 *                                               0 when it only remembers the tick.
 *  Return value
 *      int: frame length used by the encoder from the next packet on, frame header included, for
 *           success. Unit:Byte. An LDAC_REPLAY_ABR_ERROR for failure. With flagEnable set to 0,
 *           the frame length the encoder runs at, or LDAC_REPLAY_ABR_E_ARGUMENT or
 *           LDAC_REPLAY_ABR_E_ENCODER.
 */
LDAC_REPLAY_ABR_API int ldac_replay_ABR_proc(HANDLE_LDAC_BT hLdacBt,
                                             HANDLE_LDAC_REPLAY_ABR hReplayAbr,
                                             const LDAC_REPLAY_ABR_TICK *pTick,
                                             unsigned int flagEnable);

#ifdef __cplusplus
}
#endif

#endif /* LDACBT_REPLAY_ABR_H */
