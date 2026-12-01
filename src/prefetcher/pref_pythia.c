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
 * File         : pref_pythia.c
 * Description  : CSE220 Lab 4 Part B. Pythia-style RL prefetcher at the MLC
 *                (after Bera et al., "Pythia: A Customizable Hardware Prefetching
 *                Framework Using Online Reinforcement Learning", MICRO 2021).
 *
 * State: two features of each MLC demand miss / prefetched-line hit, both hashed into a
 *   QVStore row: (load PC, last in-page delta) and (last four in-page deltas).
 * Action: one of 16 in-page offsets (0 = do not prefetch).  Q(s,a) = Q1[f1][a] + Q2[f2][a];
 *   epsilon-greedy selection.
 * Reward (assigned in the evaluation queue, EQ): a later demand to the prefetched line
 *   gives accurate-timely (line already filled: prefetched-line hit) or accurate-late
 *   (still a miss); leaving the EQ unused gives inaccurate; out-of-page gives cross-page;
 *   no-prefetch gets its own reward.  The inaccurate / no-prefetch rewards switch to
 *   their high-bandwidth values when the MLC prefetch queue is congested.
 * Update: SARSA when an entry leaves the EQ, bootstrapping from the next entry.
 *
 * Hardware storage (defaults, per core):
 *   (billed at simulated widths: Q values are fp32, line addresses 42b)
 *   QVStore   2 x 256 rows x 16 actions x 32-bit float Q                  = 32 KiB
 *   EQ        256 x (1 + 2 x 8 row + 4 act + 42 line + 1 + 32 reward)     = 3.0 KiB
 *   Pages     64 x (1 + 36 page + 6 off + 4 x 7 deltas + 6 lru)           = 0.6 KiB
 *   Registers 64-bit RNG state + 8-bit EQ head + 9-bit EQ count           = 11 B
 *   Total 36,467 B (35.6 KiB).
 *   Optional L1D instance (--pref_dcache_prefetchers TYPE_PYTHIA, not in the submitted config):
 *   2 x 64 rows x 16 x 32b = 8 KiB QV + EQ + pages.  pref_pythia_degree > 1 issues k x offset, k = 2..degree.
 ***************************************************************************************/

#include <string.h>

#include "prefetcher/pref_pythia.h"

#include "globals/assert.h"
#include "globals/global_defs.h"
#include "globals/global_types.h"
#include "globals/global_vars.h"
#include "globals/utils.h"

#include "core.param.h"
#include "general.param.h"
#include "memory/memory.param.h"
#include "prefetcher/pref.param.h"
#include "prefetcher/pref_pythia.param.h"

#include "prefetcher/pref_common.h"
#include "prefetcher/pref_mab.h"
#include "statistics.h"

extern HWP_Common pref;

static Pref_Pythia* pythia_mlc = NULL;
static Pref_Pythia* pythia_dc = NULL; /* optional L1D-trained instance */

static const int pythia_off[PYTHIA_NACT] = {0, 1, 3, 4, 5, 10, 11, 12, 16, 22, 23, 30, 32, -1, -3, -6};

#define PYTHIA_PAGE_LINES 64 /* 4KB pages of 64B lines */

static Pref_Pythia* pythia_alloc(HWP* hwp, uns level, uns rows, Flag dc) {
  Pref_Pythia* arr = (Pref_Pythia*)calloc(NUM_CORES, sizeof(Pref_Pythia));
  float q0 = 1.0f / (1.0f - PREF_PYTHIA_GAMMA); /* optimistic start, as in the paper */
  for (uns i = 0; i < NUM_CORES; i++) {
    Pref_Pythia* p = &arr[i];
    p->hwp_info = hwp->hwp_info;
    p->dest = pref_hwp_instance_dest(hwp, level);
    p->rows = rows;
    p->dc = dc;
    p->q1 = (float*)malloc(sizeof(float) * rows * PYTHIA_NACT);
    p->q2 = (float*)malloc(sizeof(float) * rows * PYTHIA_NACT);
    for (uns k = 0; k < rows * PYTHIA_NACT; k++)
      p->q1[k] = p->q2[k] = q0 / 2;
    p->pages = (Pythia_Page*)calloc(PREF_PYTHIA_PAGES, sizeof(Pythia_Page));
    p->eq = (Pythia_EQ*)calloc(PREF_PYTHIA_EQ_N, sizeof(Pythia_EQ));
    p->rng = 0x9E3779B97F4A7C15ull ^ i ^ (dc ? 0x5555ull : 0);
  }
  return arr;
}

void pref_pythia_init(HWP* hwp) {
  if (!pref_hwp_enabled(hwp))
    return;
  ASSERTM(0, !pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UL1),
          "TYPE_PYTHIA trains at the DCACHE or MLC only\n");
  hwp->hwp_info->enabled = TRUE;
  if (pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UMLC))
    pythia_mlc = pythia_alloc(hwp, PREF_TRAIN_LEVEL_UMLC, PREF_PYTHIA_ROWS, FALSE);
  if (pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_DCACHE))
    pythia_dc = pythia_alloc(hwp, PREF_TRAIN_LEVEL_DCACHE, PREF_PYTHIA_DC_ROWS, TRUE);
}

static inline uns64 pythia_rand(Pref_Pythia* p) {
  p->rng ^= p->rng << 13;
  p->rng ^= p->rng >> 7;
  p->rng ^= p->rng << 17;
  return p->rng;
}

static inline uns pythia_hash(Pref_Pythia* p, uns64 x) {
  x ^= x >> 33;
  x *= 0xff51afd7ed558ccdull;
  x ^= x >> 33;
  return (uns)(x % p->rows);
}

static inline float pythia_q(Pref_Pythia* p, uns f1, uns f2, uns a) {
  return p->q1[f1 * PYTHIA_NACT + a] + p->q2[f2 * PYTHIA_NACT + a];
}

static inline Flag pythia_high_bw(Pref_Pythia* p, uns8 proc_id) {
  if (PREF_PYTHIA_BW_DRAM)
    return pref_dram_util(proc_id) >= PREF_PYTHIA_BW_DRAM;
  if (p->dc)
    return pref.cores[proc_id]->dl0req_queue.count >= (int)PREF_PYTHIA_DC_BW_Q;
  return pref.cores[proc_id]->umlc_req_queue.count >= (int)PREF_PYTHIA_BW_Q;
}

/* Oldest EQ entry leaves: settle its reward and apply the SARSA update. */
static void pythia_eq_retire(Pref_Pythia* p, uns8 proc_id) {
  Pythia_EQ* e = &p->eq[p->eq_head];
  p->eq_head = (p->eq_head + 1) % PREF_PYTHIA_EQ_N;
  p->eq_count--;
  if (!e->valid)
    return;
  if (!e->rewarded) {
    e->reward = pythia_high_bw(p, proc_id) ? PREF_PYTHIA_R_IN_HI : PREF_PYTHIA_R_IN_LO;
    STAT_EVENT(proc_id, PREF_PYTHIA_R_INACC);
  }
  float next = 0;
  if (p->eq_count) {
    Pythia_EQ* n = &p->eq[p->eq_head];
    next = pythia_q(p, n->f1, n->f2, n->act);
  }
  float td = e->reward + PREF_PYTHIA_GAMMA * next - pythia_q(p, e->f1, e->f2, e->act);
  p->q1[e->f1 * PYTHIA_NACT + e->act] += PREF_PYTHIA_ALPHA * td;
  p->q2[e->f2 * PYTHIA_NACT + e->act] += PREF_PYTHIA_ALPHA * td;
  e->valid = FALSE;
}

static Pythia_EQ* pythia_eq_push(Pref_Pythia* p, uns8 proc_id) {
  if (p->eq_count == PREF_PYTHIA_EQ_N)
    pythia_eq_retire(p, proc_id);
  Pythia_EQ* e = &p->eq[(p->eq_head + p->eq_count) % PREF_PYTHIA_EQ_N];
  p->eq_count++;
  memset(e, 0, sizeof(*e));
  e->valid = TRUE;
  return e;
}

static Pythia_Page* pythia_page(Pref_Pythia* p, Addr page) {
  Pythia_Page* v = &p->pages[0];
  for (uns i = 0; i < PREF_PYTHIA_PAGES; i++) {
    Pythia_Page* c = &p->pages[i];
    if (c->valid && c->page == page) {
      c->lru = cycle_count;
      return c;
    }
    if (!c->valid || (v->valid && c->lru < v->lru))
      v = c;
  }
  memset(v, 0, sizeof(*v));
  v->valid = TRUE;
  v->page = page;
  v->last_off = -1;
  v->lru = cycle_count;
  return v;
}

static void pythia_trigger(Pref_Pythia* p, uns8 proc_id, Addr lineAddr, Addr pc, Flag pref_hit) {
  Addr line = lineAddr >> LOG2(p->dc ? DCACHE_LINE_SIZE : MLC_LINE_SIZE);
  STAT_EVENT(proc_id, p->dc ? PREF_PYTHIA_DC_TRIGGER : PREF_PYTHIA_TRIGGER);

  /* reward earlier prefetches of this line */
  for (uns k = 0; k < p->eq_count; k++) {
    Pythia_EQ* e = &p->eq[(p->eq_head + k) % PREF_PYTHIA_EQ_N];
    if (e->valid && !e->rewarded && e->line == line) {
      e->rewarded = TRUE;
      e->reward = pref_hit ? PREF_PYTHIA_R_AT : PREF_PYTHIA_R_AL;
      STAT_EVENT(proc_id, pref_hit ? PREF_PYTHIA_R_TIMELY : PREF_PYTHIA_R_LATE);
    }
  }

  /* state */
  Addr page = line / PYTHIA_PAGE_LINES;
  int off = (int)(line % PYTHIA_PAGE_LINES);
  Pythia_Page* pg = pythia_page(p, page);
  int delta = pg->last_off >= 0 ? off - pg->last_off : 0;
  pg->deltas[3] = pg->deltas[2];
  pg->deltas[2] = pg->deltas[1];
  pg->deltas[1] = pg->deltas[0];
  pg->deltas[0] = delta;
  pg->last_off = off;
  uns f1 = pythia_hash(p, ((uns64)pc << 8) ^ (uns64)(delta & 0x7F));
  uns64 seq = 0;
  for (uns i = 0; i < 4; i++)
    seq = (seq << 7) | (uns64)(pg->deltas[i] & 0x7F);
  uns f2 = pythia_hash(p, seq ^ 0xABCDEF1234ull);

  /* action */
  uns act = 0;
  if ((float)(pythia_rand(p) % 1000000) < PREF_PYTHIA_EPSILON * 1e6f) {
    act = (uns)(pythia_rand(p) % PYTHIA_NACT);
    STAT_EVENT(proc_id, PREF_PYTHIA_EXPLORE);
  } else {
    float best = pythia_q(p, f1, f2, 0);
    for (uns a = 1; a < PYTHIA_NACT; a++) {
      float q = pythia_q(p, f1, f2, a);
      if (q > best) {
        best = q;
        act = a;
      }
    }
  }

  Pythia_EQ* e = pythia_eq_push(p, proc_id);
  e->f1 = f1;
  e->f2 = f2;
  e->act = act;
  int toff = off + pythia_off[act];
  if (pythia_off[act] == 0) {
    e->rewarded = TRUE;
    e->reward = pythia_high_bw(p, proc_id) ? PREF_PYTHIA_R_NP_HI : PREF_PYTHIA_R_NP_LO;
    STAT_EVENT(proc_id, PREF_PYTHIA_NOPREF);
  } else if (toff < 0 || toff >= PYTHIA_PAGE_LINES) {
    e->rewarded = TRUE;
    e->reward = PREF_PYTHIA_R_CL;
    STAT_EVENT(proc_id, PREF_PYTHIA_CROSSPAGE);
  } else {
    Addr t = page * PYTHIA_PAGE_LINES + (Addr)toff;
    e->line = t;
    if (!p->dc && PREF_PYTHIA_MAB_GATE && !pref_mab_spp_on(proc_id))
      return; /* bandit has this slot switched off: learn, but do not issue */
    if (pref_addto_dest_req_queue(proc_id, p->dest, t, p->hwp_info->id))
      STAT_EVENT(proc_id, p->dc ? PREF_PYTHIA_DC_ISSUE : PREF_PYTHIA_ISSUE);
    /* optional extra degree: further multiples of the chosen offset (not EQ-tracked),
       only while the prefetch queue is not congested */
    uns deg = p->dc ? PREF_PYTHIA_DC_DEGREE : PREF_PYTHIA_DEGREE;
    for (uns k = 2; k <= deg && !pythia_high_bw(p, proc_id); k++) {
      int o2 = off + (int)k * pythia_off[act];
      if (o2 < 0 || o2 >= PYTHIA_PAGE_LINES)
        break;
      if (!pref_addto_dest_req_queue(proc_id, p->dest, page * PYTHIA_PAGE_LINES + (Addr)o2, p->hwp_info->id))
        break;
      STAT_EVENT(proc_id, PREF_PYTHIA_DEG_ISSUE);
    }
  }
}

void pref_pythia_umlc_miss(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  if (pythia_mlc)
    pythia_trigger(&pythia_mlc[proc_id], proc_id, lineAddr, loadPC, FALSE);
}

void pref_pythia_umlc_pref_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  if (pythia_mlc)
    pythia_trigger(&pythia_mlc[proc_id], proc_id, lineAddr, loadPC, TRUE);
}

void pref_pythia_dl0_miss(Addr lineAddr, Addr loadPC) {
  if (pythia_dc)
    pythia_trigger(&pythia_dc[0], 0, lineAddr, loadPC, FALSE);
}

void pref_pythia_dl0_pref_hit(Addr lineAddr, Addr loadPC) {
  if (pythia_dc)
    pythia_trigger(&pythia_dc[0], 0, lineAddr, loadPC, TRUE);
}
