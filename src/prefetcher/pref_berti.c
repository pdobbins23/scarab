/* Copyright 2020 HPS/SAFARI Research Groups
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

/***************************************************************************************
 * File         : pref_berti.c
 * Description  : CSE220 Lab 4 Part B. Berti-style L1D prefetcher (after Navarro-Torres,
 *                Ros et al., "Berti: an Accurate Local-Delta Data Prefetcher", MICRO 2022).
 *
 * For each load IP, Berti learns which line deltas would have been *timely*: when a
 * demand miss on line X (issued at cycle t, fetched in L cycles) is resolved, the IP's
 * earlier accesses at cycles <= t - L are searched, and every delta X - old_line found
 * gets one coverage point.  Every EVAL_N searches each delta's coverage sets its status:
 * >= L1_THRESH -> prefetch into the L1D, >= L2_THRESH -> prefetch into the MLC, else none.
 * On a demand miss or a hit on a prefetched line, the IP's L1/L2 deltas are issued.
 *
 * Fetch latency is measured with an in-flight table that shadows the L1D MSHRs: the
 * miss is recorded with its issue cycle, and the first demand hit on the line (only
 * possible after the fill) closes it.  Hits on prefetched lines use the running mean.
 *
 * Hardware storage (defaults, per core):
 *   History      8 x 16 x (7 IP tag + 24 line + 16 time)                  = 0.73 KB
 *   Deltas       16 x (10 IP tag + 4 search ctr + 16 x (13 delta + 4 cov + 2 st))
 *                                                                          = 0.63 KB
 *   In-flight    16 x (10 IP tag + 24 line + 16 time)                     = 0.10 KB
 *   RRF          256 x 16-bit line tag                                     = 0.50 KB
 *   Total ~2 KB.  The simulator keeps full-width fields; timestamps compare as 16-bit
 *   wrapping counters in hardware (windows here are far below 64K cycles).
 ***************************************************************************************/

#include <string.h>

#include "prefetcher/pref_berti.h"

#include "globals/assert.h"
#include "globals/global_defs.h"
#include "globals/global_types.h"
#include "globals/global_vars.h"
#include "globals/utils.h"

#include "debug/debug.param.h"
#include "debug/debug_macros.h"
#include "debug/debug_print.h"

#include "core.param.h"
#include "general.param.h"
#include "memory/memory.param.h"
#include "prefetcher/pref.param.h"
#include "prefetcher/pref_berti.param.h"

#include "prefetcher/pref_common.h"
#include "statistics.h"

static Pref_Berti* berti; /* one instance (core 0), trained at the DCACHE */
extern HWP_Common pref;

void pref_berti_init(HWP* hwp) {
  if (!pref_hwp_enabled(hwp))
    return;
  ASSERTM(0, !pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UMLC) &&
                 !pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UL1),
          "TYPE_BERTI is an L1D prefetcher: list it in --pref_dcache_prefetchers only\n");
  if (!pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_DCACHE))
    return;
  ASSERTM(0, PREF_BERTI_MAX_FOUND <= BERTI_NDELTA, "pref_berti_max_found must be <= %d\n", BERTI_NDELTA);
  hwp->hwp_info->enabled = TRUE;
  berti = (Pref_Berti*)calloc(1, sizeof(Pref_Berti));
  berti->hwp_info = hwp->hwp_info;
  berti->hist = (Berti_Hist*)calloc(PREF_BERTI_HIST_SETS * PREF_BERTI_HIST_WAYS, sizeof(Berti_Hist));
  berti->hist_head = (uns*)calloc(PREF_BERTI_HIST_SETS, sizeof(uns));
  berti->ipt = (Berti_IP*)calloc(PREF_BERTI_DELTA_IPS, sizeof(Berti_IP));
  berti->infl = (Berti_Inflight*)calloc(PREF_BERTI_INFLIGHT_N, sizeof(Berti_Inflight));
  berti->rrf = (Addr*)calloc(PREF_BERTI_RRF_N, sizeof(Addr));
  berti->lat = PREF_BERTI_INIT_LAT;
}

static inline uns16 berti_tag(Addr pc) { return (uns16)(((pc >> 2) ^ (pc >> 12)) & 0x3FF); }

static Berti_IP* berti_ip_lookup(Pref_Berti* b, uns16 ip, Flag alloc) {
  for (uns i = 0; i < PREF_BERTI_DELTA_IPS; i++)
    if (b->ipt[i].valid && b->ipt[i].ip == ip)
      return &b->ipt[i];
  if (!alloc)
    return NULL;
  Berti_IP* e = &b->ipt[b->ipt_head];
  b->ipt_head = (b->ipt_head + 1) % PREF_BERTI_DELTA_IPS;
  memset(e, 0, sizeof(*e));
  e->valid = TRUE;
  e->ip = ip;
  return e;
}

static void berti_hist_insert(Pref_Berti* b, uns16 ip, Addr line) {
  uns set = ip % PREF_BERTI_HIST_SETS;
  Berti_Hist* h = &b->hist[set * PREF_BERTI_HIST_WAYS + b->hist_head[set]];
  b->hist_head[set] = (b->hist_head[set] + 1) % PREF_BERTI_HIST_WAYS;
  h->valid = TRUE;
  h->ip = ip;
  h->line = line;
  h->time = cycle_count;
}

/* Give one coverage point to delta d of entry e, allocating a slot if it is new. */
static void berti_count(Berti_IP* e, int d) {
  Berti_Delta* victim = NULL;
  for (uns i = 0; i < BERTI_NDELTA; i++) {
    Berti_Delta* s = &e->d[i];
    if (s->delta == d) {
      if (s->cov < 15)
        s->cov++;
      return;
    }
    if (s->delta == 0) {
      if (!victim || victim->delta != 0)
        victim = s;
    } else if (!victim || (victim->delta != 0 && (s->status < victim->status ||
                                                   (s->status == victim->status && s->cov < victim->cov)))) {
      victim = s;
    }
  }
  if (victim && (victim->delta == 0 || victim->status != BERTI_ST_L1)) {
    victim->delta = d;
    victim->cov = 1;
    victim->status = BERTI_ST_NONE;
  }
}

/* A demand access to `line` by `ip` at cycle t needed `lat` cycles: learn timely deltas. */
static void berti_train(Pref_Berti* b, uns16 ip, Addr line, Counter t, Counter lat) {
  STAT_EVENT(0, PREF_BERTI_TRAIN);
  Berti_IP* e = berti_ip_lookup(b, ip, TRUE);
  uns set = ip % PREF_BERTI_HIST_SETS;
  int found[BERTI_NDELTA];
  uns nfound = 0;
  /* newest first */
  for (uns k = 1; k <= PREF_BERTI_HIST_WAYS && nfound < PREF_BERTI_MAX_FOUND; k++) {
    uns way = (b->hist_head[set] + PREF_BERTI_HIST_WAYS - k) % PREF_BERTI_HIST_WAYS;
    Berti_Hist* h = &b->hist[set * PREF_BERTI_HIST_WAYS + way];
    if (!h->valid || h->ip != ip || h->time + lat > t)
      continue;
    int64 d = (int64)(line - h->line);
    if (d == 0 || d > (int64)PREF_BERTI_MAX_DELTA || d < -(int64)PREF_BERTI_MAX_DELTA)
      continue;
    Flag dup = FALSE;
    for (uns j = 0; j < nfound; j++)
      dup |= found[j] == (int)d;
    if (dup)
      continue;
    found[nfound++] = (int)d;
    berti_count(e, (int)d);
  }
  if (nfound)
    STAT_EVENT(0, PREF_BERTI_TRAIN_FOUND);
  if (++e->searches >= PREF_BERTI_EVAL_N) {
    for (uns i = 0; i < BERTI_NDELTA; i++) {
      Berti_Delta* s = &e->d[i];
      if (s->delta == 0)
        continue;
      s->status = s->cov >= PREF_BERTI_L1_THRESH ? BERTI_ST_L1
                  : s->cov >= PREF_BERTI_L2_THRESH ? BERTI_ST_L2
                                                   : BERTI_ST_NONE;
      s->cov = 0;
    }
    e->searches = 0;
  }
}

static Flag berti_issue(Pref_Berti* b, Addr line, Flag to_l1) {
  if (line == 0 || (line >> (58 - LOG2(DCACHE_LINE_SIZE))) != 0)
    return TRUE;
  uns r = (uns)((line ^ (line >> 8)) % PREF_BERTI_RRF_N);
  if (b->rrf[r] == line)
    return TRUE;
  if (!pref_addto_dest_req_queue(0, to_l1 ? PREF_TO_DCACHE : PREF_TO_UMLC, line, b->hwp_info->id))
    return FALSE;
  b->rrf[r] = line;
  STAT_EVENT(0, to_l1 ? PREF_BERTI_ISSUE_L1 : PREF_BERTI_ISSUE_MLC);
  return TRUE;
}

static void berti_predict(Pref_Berti* b, uns16 ip, Addr line) {
  Berti_IP* e = berti_ip_lookup(b, ip, FALSE);
  if (!e)
    return;
  Flag demote = PREF_BERTI_L1_Q_DEMOTE &&
                pref.cores[0]->dl0req_queue.count >= (int)PREF_BERTI_L1_Q_DEMOTE;
  uns n = 0;
  for (uns st = BERTI_ST_L1; st >= BERTI_ST_L2 && n < PREF_BERTI_DEGREE; st--) {
    if (st == BERTI_ST_L2 && !PREF_BERTI_L2_ON)
      break;
    for (uns i = 0; i < BERTI_NDELTA && n < PREF_BERTI_DEGREE; i++) {
      Berti_Delta* s = &e->d[i];
      if (s->delta == 0 || s->status != st)
        continue;
      Flag to_l1 = st == BERTI_ST_L1 && !demote;
      if (st == BERTI_ST_L1 && demote)
        STAT_EVENT(0, PREF_BERTI_DEMOTED);
      if (!berti_issue(b, line + (int64)s->delta, to_l1))
        return;
      n++;
    }
  }
}

/* A demand hit: if the line was an in-flight miss, its fill just completed -> measure. */
static void berti_close_inflight(Pref_Berti* b, Addr line) {
  for (uns i = 0; i < PREF_BERTI_INFLIGHT_N; i++) {
    Berti_Inflight* f = &b->infl[i];
    if (f->valid && f->line == line) {
      Counter lat = cycle_count - f->time;
      STAT_EVENT(0, PREF_BERTI_LAT_SAMPLES);
      INC_STAT_EVENT(0, PREF_BERTI_LAT_CYCLES, lat);
      b->lat = (7 * b->lat + lat) / 8;
      berti_train(b, f->ip, line, f->time, lat);
      f->valid = FALSE;
      return;
    }
  }
}

void pref_berti_dl0_miss(Addr lineAddr, Addr loadPC) {
  Pref_Berti* b = berti;
  if (!b || loadPC == 0)
    return;
  Addr line = lineAddr >> LOG2(DCACHE_LINE_SIZE);
  for (uns i = 0; i < PREF_BERTI_INFLIGHT_N; i++)
    if (b->infl[i].valid && b->infl[i].line == line)
      return; /* secondary miss merged into an outstanding fetch */
  uns16 ip = berti_tag(loadPC);
  Berti_Inflight* f = &b->infl[b->infl_head];
  b->infl_head = (b->infl_head + 1) % PREF_BERTI_INFLIGHT_N;
  if (f->valid)
    STAT_EVENT(0, PREF_BERTI_INFL_LOST);
  f->valid = TRUE;
  f->ip = ip;
  f->line = line;
  f->time = cycle_count;
  berti_hist_insert(b, ip, line);
  berti_predict(b, ip, line);
}

void pref_berti_dl0_hit(Addr lineAddr, Addr loadPC) {
  Pref_Berti* b = berti;
  if (!b || loadPC == 0)
    return;
  Addr line = lineAddr >> LOG2(DCACHE_LINE_SIZE);
  berti_close_inflight(b, line);
  if (PREF_BERTI_ON_HIT)
    berti_predict(b, berti_tag(loadPC), line);
}

void pref_berti_dl0_pref_hit(Addr lineAddr, Addr loadPC) {
  Pref_Berti* b = berti;
  if (!b || loadPC == 0)
    return;
  Addr line = lineAddr >> LOG2(DCACHE_LINE_SIZE);
  uns16 ip = berti_tag(loadPC);
  Flag was_inflight = FALSE;
  for (uns i = 0; i < PREF_BERTI_INFLIGHT_N; i++)
    was_inflight |= b->infl[i].valid && b->infl[i].line == line;
  if (was_inflight)
    berti_close_inflight(b, line); /* demand merged into a late prefetch */
  else
    berti_train(b, ip, line, cycle_count, b->lat); /* would have missed: learn from it */
  berti_hist_insert(b, ip, line);
  berti_predict(b, ip, line);
}
