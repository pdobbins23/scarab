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
 * File         : prefetcher/pref_spp.c
 * Description  : CSE220 Lab 4 Part B: Signature Path Prefetcher (Kim et al., MICRO 2016),
 *                trained on MLC demand loads and stores.
 *
 * Each 4KB page keeps the last block offset touched and a 12-bit signature of its recent
 * deltas. The pattern table maps a signature to the deltas that followed it, each with a
 * confidence counter. On an access the prefetcher walks the most likely path ahead:
 * every delta whose path confidence clears pf_thresh is prefetched (into the MLC above
 * fill_thresh, else into the LLC), and the path confidence is multiplied by the measured
 * global accuracy at each step, so an inaccurate phase shortens the lookahead.
 *
 * Storage (defaults): ST 256 x 43b = 1.3KB, PT 1024 x 48b = 6KB, filter 1024 x 18b =
 * 2.3KB (partial tags), GHR 8 x 32b, counters: about 10KB.
 ***************************************************************************************/

#include <string.h>

#include "prefetcher/pref_spp.h"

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
#include "prefetcher/pref_spp.param.h"

#include "prefetcher/pref_common.h"
#include "prefetcher/pref_mab.h"
#include "statistics.h"

#define DEBUG(args...) _DEBUG(DEBUG_PREF_SPP, ##args)

#define SPP_PAGE_BITS 6 /* 64 lines = 4KB */
#define SPP_PAGE_LINES (1 << SPP_PAGE_BITS)
#define SPP_SIG_MASK 0xFFF
#define SPP_C_MAX 15
#define SPP_ACC_WINDOW 1024

/* Back-pressure: the MLC prefetch queue backs up when the MLC has no free MSHR (memory is
   saturated). Hardware: an occupancy counter on the queue. */
extern HWP_Common pref;
static inline Flag spp_congested(uns8 proc_id) {
  return PREF_SPP_BW_Q && pref.cores[proc_id]->umlc_req_queue.count >= (int)PREF_SPP_BW_Q;
}

static Pref_SPP* spp_mlc; /* one instance per core, trained at the MLC */

void pref_spp_init(HWP* hwp) {
  if (!pref_hwp_enabled(hwp))
    return;
  ASSERTM(0, !pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_DCACHE) &&
                 !pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UL1),
          "TYPE_SPP is an MLC prefetcher: list it in --pref_mlc_prefetchers only\n");
  if (!pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UMLC))
    return;
  hwp->hwp_info->enabled = TRUE;
  spp_mlc = (Pref_SPP*)calloc(NUM_CORES, sizeof(Pref_SPP));
  for (uns i = 0; i < NUM_CORES; i++) {
    Pref_SPP* p = &spp_mlc[i];
    p->hwp_info = hwp->hwp_info;
    p->st = (Spp_ST_Entry*)calloc(PREF_SPP_ST_N, sizeof(Spp_ST_Entry));
    p->pt = (Spp_PT_Entry*)calloc(PREF_SPP_PT_N, sizeof(Spp_PT_Entry));
    p->filter = (Spp_Filter_Entry*)calloc(PREF_SPP_FILTER_N, sizeof(Spp_Filter_Entry));
  }
}

/* ---------------------------------------------------------------------------------- */

static inline uns spp_filter_idx(Addr line) { return (uns)((line ^ (line >> 10) ^ (line >> 20)) % PREF_SPP_FILTER_N); }

static inline uns spp_delta_enc(int delta) { return delta < 0 ? (((uns)(-delta) & 0x3F) | 0x40) : ((uns)delta & 0x3F); }

static inline uns16 spp_next_sig(uns16 sig, int delta) {
  return (uns16)(((sig << 3) ^ spp_delta_enc(delta)) & SPP_SIG_MASK);
}

/* Global accuracy in percent; optimistic until enough prefetches have been scored. */
static uns spp_alpha(Pref_SPP* p) {
  if (!PREF_SPP_ALPHA_ON || p->issued < 64)
    return 100;
  return MIN2(100, p->useful * 100 / p->issued);
}

/* A demand access to a line this prefetcher brought in (or is bringing in). */
static void spp_credit(Pref_SPP* p, uns8 proc_id, Addr line) {
  Spp_Filter_Entry* f = &p->filter[spp_filter_idx(line)];
  if (f->valid && f->line == line && !f->used) {
    f->used = TRUE;
    p->useful++;
    STAT_EVENT(proc_id, PREF_SPP_USEFUL);
  }
}

/* Queue one prefetch. Returns FALSE when the queue is full (stop this walk). */
static Flag spp_issue(Pref_SPP* p, uns8 proc_id, Addr line, Flag to_mlc) {
  if (line == 0 || (line >> (58 - LOG2(MLC_LINE_SIZE))) != proc_id)
    return TRUE;
  if (!pref_mab_spp_on(proc_id))
    return TRUE; /* bandit has this prefetcher switched off */
  Spp_Filter_Entry* f = &p->filter[spp_filter_idx(line)];
  Flag upgrade = FALSE;
  if (f->valid && f->line == line) {
    if (!to_mlc || f->mlc || !PREF_SPP_UPGRADE_ON) {
      STAT_EVENT(proc_id, PREF_SPP_FILTERED);
      return TRUE;
    }
    upgrade = TRUE; /* was only sent to the LLC; now confident enough for the MLC */
  }
  if (!pref_addto_dest_req_queue(proc_id, to_mlc ? PREF_TO_UMLC : PREF_TO_UL1, line, p->hwp_info->id)) {
    STAT_EVENT(proc_id, PREF_SPP_QUEUE_FULL);
    return FALSE;
  }
  if (upgrade) {
    f->mlc = TRUE;
    STAT_EVENT(proc_id, PREF_SPP_UPGRADE);
    return TRUE; /* already counted for accuracy when first issued */
  }
  f->valid = TRUE;
  f->line = line;
  f->used = FALSE;
  f->mlc = to_mlc;
  if (++p->issued >= SPP_ACC_WINDOW) {
    p->issued /= 2;
    p->useful /= 2;
  }
  STAT_EVENT(proc_id, to_mlc ? PREF_SPP_ISSUE_MLC : PREF_SPP_ISSUE_LLC);
  return TRUE;
}

static void spp_pt_update(Pref_SPP* p, uns16 sig, int delta) {
  Spp_PT_Entry* e = &p->pt[sig % PREF_SPP_PT_N];
  if (e->c_sig >= SPP_C_MAX) {
    e->c_sig /= 2;
    for (uns d = 0; d < SPP_NDELTA; d++)
      e->c_delta[d] /= 2;
  }
  e->c_sig++;
  uns victim = 0;
  for (uns d = 0; d < SPP_NDELTA; d++) {
    if (e->c_delta[d] && e->delta[d] == delta) {
      if (e->c_delta[d] < SPP_C_MAX)
        e->c_delta[d]++;
      return;
    }
    if (e->c_delta[d] < e->c_delta[victim])
      victim = d;
  }
  e->delta[victim] = delta;
  e->c_delta[victim] = 1;
}

/* Walk the signature path from (page, off, sig), issuing prefetches. */
static void spp_lookahead(Pref_SPP* p, uns8 proc_id, Addr page, int off, uns16 sig) {
  uns conf = 100, alpha = spp_alpha(p), n_issued = 0;
  Flag busy = spp_congested(proc_id);
  uns thresh = busy ? MAX2(PREF_SPP_PF_THRESH, PREF_SPP_BW_THRESH) : PREF_SPP_PF_THRESH;
  if (busy)
    STAT_EVENT(proc_id, PREF_SPP_CONGESTED);
  for (uns depth = 0; depth < PREF_SPP_MAX_DEPTH; depth++) {
    Spp_PT_Entry* e = &p->pt[sig % PREF_SPP_PT_N];
    if (e->c_sig == 0)
      return;
    int best_delta = 0;
    uns best_conf = 0;
    for (uns d = 0; d < SPP_NDELTA; d++) {
      if (e->c_delta[d] == 0 || e->delta[d] == 0)
        continue;
      uns dconf = conf * e->c_delta[d] / e->c_sig;
      if (dconf < thresh)
        continue;
      int t = off + e->delta[d];
      if (t >= 0 && t < SPP_PAGE_LINES) {
        Flag to_mlc = dconf >= PREF_SPP_FILL_THRESH;
        if (to_mlc || (PREF_SPP_LLC_ON && !busy)) {
          if (!spp_issue(p, proc_id, (page << SPP_PAGE_BITS) + t, to_mlc))
            return;
          if (++n_issued >= PREF_SPP_MAX_ISSUE)
            return;
        }
      } else if (PREF_SPP_GHR_ON) {
        /* leaves the page: remember the path so the next page can pick it up */
        STAT_EVENT(proc_id, PREF_SPP_PAGE_CROSS);
        uns g = 0;
        for (uns i = 0; i < SPP_GHR_N; i++) {
          if (!p->ghr[i].valid) {
            g = i;
            break;
          }
          if (p->ghr[i].conf < p->ghr[g].conf)
            g = i;
        }
        p->ghr[g].valid = TRUE;
        p->ghr[g].sig = sig;
        p->ghr[g].conf = dconf;
        p->ghr[g].last_off = (uns8)off;
        p->ghr[g].delta = e->delta[d];
      }
      if (dconf > best_conf) {
        best_conf = dconf;
        best_delta = e->delta[d];
      }
    }
    if (best_delta == 0)
      return;
    off += best_delta;
    if (off < 0 || off >= SPP_PAGE_LINES)
      return;
    sig = spp_next_sig(sig, best_delta);
    conf = best_conf * alpha / 100;
    if (conf < thresh)
      return;
  }
}

static void spp_train(Pref_SPP* p, uns8 proc_id, Addr lineAddr) {
  if (!p)
    return;
  Addr line = lineAddr >> LOG2(MLC_LINE_SIZE);
  Addr page = line >> SPP_PAGE_BITS;
  int off = (int)(line & (SPP_PAGE_LINES - 1));
  spp_credit(p, proc_id, line);
  STAT_EVENT(proc_id, PREF_SPP_TRAIN);

  Spp_ST_Entry* s = NULL;
  Spp_ST_Entry* victim = NULL;
  for (uns i = 0; i < PREF_SPP_ST_N; i++) {
    Spp_ST_Entry* c = &p->st[i];
    if (c->valid && c->page == page) {
      s = c;
      break;
    }
    if (!victim || !c->valid || (victim->valid && c->lru < victim->lru))
      victim = c;
  }

  if (s) {
    s->lru = cycle_count;
    int delta = off - (int)s->last_off;
    if (delta == 0)
      return;
    spp_pt_update(p, s->sig, delta);
    s->sig = spp_next_sig(s->sig, delta);
    s->last_off = (uns8)off;
    spp_lookahead(p, proc_id, page, off, s->sig);
    return;
  }

  /* first touch of this page: start a signature, seeded from the GHR if a path led here */
  s = victim;
  memset(s, 0, sizeof(*s));
  s->valid = TRUE;
  s->page = page;
  s->last_off = (uns8)off;
  s->lru = cycle_count;
  if (!PREF_SPP_GHR_ON)
    return;
  Spp_GHR_Entry* best = NULL;
  for (uns i = 0; i < SPP_GHR_N; i++) {
    Spp_GHR_Entry* g = &p->ghr[i];
    if (!g->valid)
      continue;
    int landed = ((int)g->last_off + g->delta) & (SPP_PAGE_LINES - 1);
    if (landed == off && (!best || g->conf > best->conf))
      best = g;
  }
  if (best) {
    STAT_EVENT(proc_id, PREF_SPP_GHR_HIT);
    s->sig = spp_next_sig(best->sig, best->delta);
    spp_lookahead(p, proc_id, page, off, s->sig);
  }
}

void pref_spp_umlc_miss(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  spp_train(spp_mlc ? &spp_mlc[proc_id] : NULL, proc_id, lineAddr);
}

void pref_spp_umlc_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  spp_train(spp_mlc ? &spp_mlc[proc_id] : NULL, proc_id, lineAddr);
}

/* A demand reached a prefetched MLC line (possibly still in flight). Only credit here:
   the demand also trains through the hit/miss hook. */
void pref_spp_umlc_pref_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  if (spp_mlc)
    spp_credit(&spp_mlc[proc_id], proc_id, lineAddr >> LOG2(MLC_LINE_SIZE));
}
