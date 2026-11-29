/*
 * Copyright (C) 2014 - 2017 Sony Corporation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "ldacBT_abr.h"

#include <stdlib.h>
#include <string.h>

#define LDAC_ABR_OBSERVING_TIME_MS 500 /* [ms] the time length for storing Tx Queue Depth */
#define LDAC_ABR_PENALTY_MAX 4

/* These values come from LDAC_ABR_OBSERVING_COUNT_TO_JUDGE_INC_QUALITY, aEqmidToAbrQualityModeID
 * and the "- 2 * abrQualityModeID" term in ldac_ABR_Proc() in abr/src/ldacBT_abr.c of
 * https://android.googlesource.com/platform/external/libldac at android-17.0.0_r1 (checked
 * 2026-11-29). */
static const int observationsBeforeIncreaseAtHighestQuality = 12;
static const int observationsPerQualityStep = 2;
static const int aEqmidToAbrQualityModeID[]={ 0, 1, 4, 2, 3};
static const int sizeOfEqmidToAbrQualityModeIDTable = (int)(sizeof(aEqmidToAbrQualityModeID)
                                                      / sizeof(aEqmidToAbrQualityModeID[0]));
/* = 3sec. leave the frame length unchanged for the first 3sec */
#define LDAC_ABR_OBSERVING_COUNT_FOR_INIT 6
/* Each observation without a packet in the queue increases the frame length by this many bytes,
 * once the wait is over. */
#define LDAC_ABR_FRMLEN_INC_BYTES 8
/* One step decreases the frame length by this fraction of it. */
#define LDAC_ABR_FRMLEN_DEC_DIVISOR 4
/* Default value for thresholds */
#define LDAC_ABR_THRESHOLD_CRITICAL_DEFAULT 6
#define LDAC_ABR_THRESHOLD_DANGEROUSTREND_DEFAULT 4
#define LDAC_ABR_THRESHOLD_SAFETY_FOR_HQSQ_DEFAULT 2
/* Number of steady state count to judge */
#define LDAC_ABR_NUM_STEADY_STATE_TO_JUDGE_STEADY 3
/* Number of steady state count to reset at the highest frame length */
#define LDAC_ABR_NUM_STEADY_STATE_TO_RESET_PENALTY_AT_TOP 60


typedef struct _tx_queue_param
{
    unsigned char *pHist;
    unsigned int szHist;
    int  sum;
    unsigned int  cnt;
    unsigned int idx;
} TxQ_INFO;

typedef struct _ldacbt_abr_param
{
    TxQ_INFO TxQD_Info;
    int  cntToIncQuality;
    int  nSteadyState;
    int  nPenalty;
    int  frmlenSteady;
    int  frmlenMin;
    int  frmlenMax;
    int  frmlenMaxAtLastProc;
    unsigned int  numToEvaluate;
    /* thresholds */
    unsigned int  thCritical;
    unsigned int  thDangerousTrend;
    unsigned int  thSafety4HQSQ;
} LDAC_ABR_PARAMS;

#define clear_data(ptr, n) memset(ptr, 0, n)

#ifdef LOCAL_DEBUG
#include <android/log.h>
#define ABRDBG(fmt, ... ) \
    __android_log_print( ANDROID_LOG_INFO, "******** LDAC ABR ********",\
            "%s@%s:%d::"fmt, __func__, __FILE__, __LINE__, ## __VA_ARGS__ )
#else
#define ABRDBG(fmt, ...)
#endif /* LOCAL_DEBUG */

static int clamp_frmlen(HANDLE_LDAC_ABR hLdacAbr, int frmlen)
{
    if (frmlen < hLdacAbr->frmlenMin) return hLdacAbr->frmlenMin;
    if (frmlen > hLdacAbr->frmlenMax) return hLdacAbr->frmlenMax;
    return frmlen;
}

static int change_frmlen_by_steps(int frmlen, int nSteps)
{
    int i;
    if (nSteps > 0) return frmlen + LDAC_ABR_FRMLEN_INC_BYTES;
    for (i = 0; i > nSteps; --i) {
        frmlen -= frmlen / LDAC_ABR_FRMLEN_DEC_DIVISOR;
    }
    return frmlen;
}

static int get_observations_before_increase(HANDLE_LDAC_BT hLDAC, int frmlen, int nPenalty)
{
    int cm = ldacBT_get_channel_mode(hLDAC);
    int abrQualityModeID = aEqmidToAbrQualityModeID[LDACBT_EQMID_MQ];
    int eqmid;
    for (eqmid = 0; eqmid < sizeOfEqmidToAbrQualityModeIDTable; ++eqmid) {
        if ((aEqmidToAbrQualityModeID[eqmid] < abrQualityModeID) &&
            (ldacBT_get_frmlen_of_eqmid(eqmid, cm) <= frmlen)) {
            abrQualityModeID = aEqmidToAbrQualityModeID[eqmid];
        }
    }
    return (observationsBeforeIncreaseAtHighestQuality
            - observationsPerQualityStep * abrQualityModeID) * nPenalty;
}

/* Get LDAC ABR handle */
HANDLE_LDAC_ABR ldac_ABR_get_handle(void)
{
    HANDLE_LDAC_ABR hLdacAbr;
    ABRDBG( "" );
    if ((hLdacAbr = (HANDLE_LDAC_ABR)malloc(sizeof(LDAC_ABR_PARAMS))) == NULL) {
        ABRDBG( "[ERR] Failed to allocate memory for handle." );
        return NULL;
    }
    hLdacAbr->TxQD_Info.pHist = NULL;
    return hLdacAbr;
}

/* Free LDAC ABR handle */
void ldac_ABR_free_handle(HANDLE_LDAC_ABR hLdacAbr)
{
    ABRDBG( "" );
    if (hLdacAbr != NULL) {
        if (hLdacAbr->TxQD_Info.pHist) {
            free(hLdacAbr->TxQD_Info.pHist);
        }
        free(hLdacAbr);
    }
}

/* Initialize LDAC ABR */
int ldac_ABR_Init( HANDLE_LDAC_ABR hLdacAbr, unsigned int interval_ms, int frmlenMin,
              int frmlenMax )
{
    ABRDBG( "hLdacAbr:0x%x, interval_ms:%u", (unsigned int)hLdacAbr, interval_ms );
    if (hLdacAbr == NULL) return -1;
    if (interval_ms == 0) return -1;
    if (interval_ms > LDAC_ABR_OBSERVING_TIME_MS) return -1;
    if (ldac_ABR_set_frmlen_range(hLdacAbr, frmlenMin, frmlenMax)) return -1;

    hLdacAbr->numToEvaluate = LDAC_ABR_OBSERVING_TIME_MS / interval_ms;
    hLdacAbr->TxQD_Info.sum = 0;
    hLdacAbr->TxQD_Info.cnt = 0;
    hLdacAbr->TxQD_Info.idx = 0;
    hLdacAbr->TxQD_Info.szHist = hLdacAbr->numToEvaluate + 1;
    if (hLdacAbr->TxQD_Info.pHist) free(hLdacAbr->TxQD_Info.pHist);
    if ((hLdacAbr->TxQD_Info.pHist =
            (unsigned char*)malloc(hLdacAbr->TxQD_Info.szHist * sizeof(unsigned char))) == NULL){
        return -1;
    }
    clear_data(hLdacAbr->TxQD_Info.pHist, hLdacAbr->TxQD_Info.szHist * sizeof(unsigned char));

    hLdacAbr->nSteadyState = 0;
    hLdacAbr->nPenalty = 1;
    hLdacAbr->frmlenSteady = frmlenMax;
    hLdacAbr->frmlenMaxAtLastProc = frmlenMax;
    hLdacAbr->cntToIncQuality = LDAC_ABR_OBSERVING_COUNT_FOR_INIT;
    /* thresholds */
    hLdacAbr->thCritical = LDAC_ABR_THRESHOLD_CRITICAL_DEFAULT;
    hLdacAbr->thDangerousTrend = LDAC_ABR_THRESHOLD_DANGEROUSTREND_DEFAULT;
    hLdacAbr->thSafety4HQSQ = LDAC_ABR_THRESHOLD_SAFETY_FOR_HQSQ_DEFAULT;

    return 0;
}

/* Setup thresholds for LDAC ABR */
int ldac_ABR_set_thresholds( HANDLE_LDAC_ABR hLdacAbr, unsigned int thCritical,
                        unsigned int thDangerousTrend, unsigned int thSafety4HQSQ )
{
    ABRDBG( "thCritical=%u, thDangerousTrend=%u, thSafety4HQSQ=%u",
             thCritical, thDangerousTrend, thSafety4HQSQ);
    if (hLdacAbr == NULL) return -1;
    if (thCritical < thDangerousTrend) return -1;
    if (thDangerousTrend < thSafety4HQSQ) return -1;
    hLdacAbr->thCritical = thCritical;
    hLdacAbr->thDangerousTrend = thDangerousTrend;
    hLdacAbr->thSafety4HQSQ = thSafety4HQSQ;
    return 0;
}

/* Setup the range of frame lengths for LDAC ABR */
int ldac_ABR_set_frmlen_range( HANDLE_LDAC_ABR hLdacAbr, int frmlenMin, int frmlenMax )
{
    ABRDBG( "frmlenMin=%d, frmlenMax=%d", frmlenMin, frmlenMax );
    if (hLdacAbr == NULL) return -1;
    if (frmlenMin <= 0) return -1;
    if (frmlenMin > frmlenMax) return -1;
    hLdacAbr->frmlenMin = frmlenMin;
    hLdacAbr->frmlenMax = frmlenMax;
    return 0;
}

/* LDAC ABR main process */
int ldac_ABR_Proc( HANDLE_LDAC_BT hLDAC, HANDLE_LDAC_ABR hLdacAbr,
              unsigned int TxQueueDepth, unsigned int flagEnable)
{
    int nStepsToChangeFrmlen, frmlen, frmlenNew, i;
    unsigned int TxQD_curr, TxQD_prev;
#ifdef LOCAL_DEBUG
    int qd, TxQ; // for debug
#endif

    if (hLDAC == NULL) return -1;
    if (hLdacAbr == NULL) return -1;

    frmlen = ldacBT_get_frmlen(hLDAC);
#ifdef LOCAL_DEBUG
    ABRDBG( "[LDAC ABR] - frmlen : %d -- TxQue : %d --------------", frmlen, TxQueueDepth);
#endif
    if (frmlen < 0) return -1;
    if ((frmlen >= hLdacAbr->frmlenMaxAtLastProc) &&
        (hLdacAbr->frmlenMax > hLdacAbr->frmlenMaxAtLastProc)) {
        hLdacAbr->cntToIncQuality = 1;
    }
    hLdacAbr->frmlenMaxAtLastProc = hLdacAbr->frmlenMax;

    /* update */
    TxQD_curr = TxQueueDepth;
    if ((i = hLdacAbr->TxQD_Info.idx - 1) < 0 ) i = hLdacAbr->TxQD_Info.szHist - 1;
    TxQD_prev = hLdacAbr->TxQD_Info.pHist[i];

    hLdacAbr->TxQD_Info.sum -= hLdacAbr->TxQD_Info.pHist[hLdacAbr->TxQD_Info.idx];
    hLdacAbr->TxQD_Info.pHist[hLdacAbr->TxQD_Info.idx] = (unsigned char)TxQD_curr;
    if (++hLdacAbr->TxQD_Info.idx >= hLdacAbr->TxQD_Info.szHist) hLdacAbr->TxQD_Info.idx = 0;

    hLdacAbr->TxQD_Info.sum += TxQD_curr;
    ++hLdacAbr->TxQD_Info.cnt;

#ifdef LOCAL_DEBUG
    qd  = (frmlen              *   1000000);
    qd += (hLdacAbr->nPenalty  *    100000);
    qd += (hLdacAbr->cntToIncQuality *1000);
    qd += (hLdacAbr->nSteadyState);
    TxQ = TxQD_prev * 100 + TxQD_curr;
#endif

    /* judge */
    nStepsToChangeFrmlen = 0;
    if (TxQD_curr >= hLdacAbr->thCritical) {
        /* for Critical situation */
        ABRDBG("Critical: %d, %d", TxQ, qd);
        nStepsToChangeFrmlen = -2;
    }
    else if ((TxQD_curr > hLdacAbr->thDangerousTrend) && (TxQD_curr > TxQD_prev)) {
        ABRDBG("Dangerous: %d, %d", TxQ, qd);
        nStepsToChangeFrmlen = -1;
    }
    else if ((TxQD_curr > hLdacAbr->thSafety4HQSQ) &&
             (frmlen >= ldacBT_get_frmlen_of_eqmid(LDACBT_EQMID_SQ,
                                                   ldacBT_get_channel_mode(hLDAC)))) {
        ABRDBG("Safety4HQSQ: %d, %d", TxQ, qd);
        nStepsToChangeFrmlen = -1;
    }
    else if (hLdacAbr->TxQD_Info.cnt >= hLdacAbr->numToEvaluate) {
        int ave10;
        hLdacAbr->TxQD_Info.cnt = hLdacAbr->numToEvaluate;
        /* eanble average process */
        ave10 = (hLdacAbr->TxQD_Info.sum * 10) / hLdacAbr->TxQD_Info.cnt;

        if (ave10 > 15) { /* if average of TxQue_Count in 0.5[s] was larger than 1.5 */
            ABRDBG("ave: %d, %d, %d", TxQ, qd, ave10);
            nStepsToChangeFrmlen = -1;
        }
        else {
            ++hLdacAbr->nSteadyState;
#ifdef LOCAL_DEBUG
            qd  = (frmlen              *   1000000);
            qd += (hLdacAbr->nPenalty  *    100000);
            qd += (hLdacAbr->cntToIncQuality *1000);
            qd += (hLdacAbr->nSteadyState);
#endif

            if (hLdacAbr->TxQD_Info.sum == 0) {
                if (--hLdacAbr->cntToIncQuality <= 0) {
                    ABRDBG("inc1: %d, %d, %d", TxQ, qd, ave10);
                    nStepsToChangeFrmlen = 1;
                }
                else {
                    ABRDBG("reset: %d, %d, %d", TxQ, qd, ave10);
                    hLdacAbr->TxQD_Info.cnt = 0; // reset the number of sample for average proc.
                }
            }
            else {
                ABRDBG( "reset cntToIncQuality, %d,%d, %d", TxQ,qd, ave10);
                hLdacAbr->cntToIncQuality = get_observations_before_increase(hLDAC, frmlen,
                        frmlen <= hLdacAbr->frmlenSteady ? hLdacAbr->nPenalty : 1);
            }
        }
    }
#ifdef LOCAL_DEBUG
    else {
        ABRDBG("Nothing %d, hLdacAbr->TxQD_Info.cnt %u", TxQ, hLdacAbr->TxQD_Info.cnt);
    }
#endif
    if (!flagEnable) {
#ifdef LOCAL_DEBUG
        if (TxQueueDepth) {
            ABRDBG("flagEnable false: %d ,%d", TxQ, qd);
        }
#endif
        return frmlen;
    }

    frmlenNew = clamp_frmlen(hLdacAbr, change_frmlen_by_steps(frmlen, nStepsToChangeFrmlen));
    if (frmlenNew != frmlen) {
        if (ldacBT_set_frmlen(hLDAC, frmlenNew)) return -1;
        /* The encoder limits the frame length to what LDAC and the packet carry. */
        frmlenNew = ldacBT_get_frmlen(hLDAC);
    }

    if (nStepsToChangeFrmlen < 0) {
        if (hLdacAbr->nSteadyState < LDAC_ABR_NUM_STEADY_STATE_TO_JUDGE_STEADY) {
            hLdacAbr->frmlenSteady = clamp_frmlen(hLdacAbr,
                    frmlenNew + frmlenNew / (LDAC_ABR_FRMLEN_DEC_DIVISOR - 1));
            hLdacAbr->nPenalty *= 2;
            if(hLdacAbr->nPenalty > LDAC_ABR_PENALTY_MAX) {
                hLdacAbr->nPenalty = LDAC_ABR_PENALTY_MAX; // MAX PENALTY
            }
        }
        hLdacAbr->cntToIncQuality = get_observations_before_increase(hLDAC, frmlenNew,
                                                                hLdacAbr->nPenalty);
        hLdacAbr->nSteadyState = 0;
    }
    else if (nStepsToChangeFrmlen > 0) {
        if (frmlenNew >= hLdacAbr->frmlenSteady) {
            hLdacAbr->nPenalty = 1;
        }
        if (frmlenNew != frmlen) {
            hLdacAbr->cntToIncQuality = 1;
        }
        else {
            if (hLdacAbr->nSteadyState > LDAC_ABR_NUM_STEADY_STATE_TO_RESET_PENALTY_AT_TOP) {
                hLdacAbr->nPenalty = 1;
            }
            hLdacAbr->cntToIncQuality = get_observations_before_increase(hLDAC, frmlenNew,
                                                                    hLdacAbr->nPenalty);
        }
    }

    if (nStepsToChangeFrmlen) {
        // reset the number of sample for average proc.
        hLdacAbr->TxQD_Info.cnt = 0;
        ABRDBG("FRMLEN NOW %d", frmlenNew);
    }

    return frmlenNew;
}
