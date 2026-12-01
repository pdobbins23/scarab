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
 * File         : pref_ipcp.c
 * Description  : CSE220 Lab 4 Part B. IPCP-style L1D prefetcher.
 *
 * Trained on every L1D load access (miss, hit, hit on a prefetched line) with the load
 * PC and line address. Each load IP is classified, in priority order, as
 *   CS   constant stride   : the same line delta repeats (2-bit confidence)
 *   GS   global stream     : the IP touches a 2KB region that is being swept densely
 *   CPLX complex stride    : the next delta is predicted from a signature of past deltas
 *   NL   next line         : (optional) unclassified L1D miss
 * CS/GS keep per-IP prefetch frontiers so each new line access issues about one new
 * prefetch per level; the nearest lines go to the L1D and the farther ones to the MLC.
 *
 * Hardware storage (defaults, per core), every field billed at the width the simulator
 * actually compares/stores (line address 42b, 48-bit VA):
 *   IP table   1024 x (1 valid + 9 tag + 42 last-line + 7 stride + 2 conf + 9 sig
 *                      + 7 pf-stride + 2 x 42 frontiers) = 1024 x 161 bits = 20.1 KiB
 *   DPT         512 x (7 delta + 2 conf)                               = 0.56 KiB
 *   RRF         256 x (42 line + 2 class)                              = 1.38 KiB
 *   Accuracy     4 x (16 + 16 + 2)                                     = 17 B
 *   Total 22,609 B (22.1 KiB).  The GS region table (64 entries) is only updated when
 *   pref_ipcp_gs_on is set (off in the submitted config) and is then extra.
 ***************************************************************************************/

#include <string.h>

#include "prefetcher/pref_ipcp.h"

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
#include "prefetcher/pref_ipcp.param.h"

#include "prefetcher/pref_common.h"
#include "prefetcher/pref_mab.h"
#include "statistics.h"

#define DEBUG(args...) _DEBUG(DEBUG_PREF_IPCP, ##args)

#define IPCP_MAX_DELTA ((int64)PREF_IPCP_MAX_DELTA) /* 63 = 7-bit signed line delta (default) */
#define IPCP_REGION_SHIFT 5 /* 32 lines = 2KB */

static Pref_IPCP* ipcp_dcache; /* one instance (per core), trained at the DCACHE */

static void ipcp_init_core(HWP* hwp, Pref_IPCP* p) {
  p->hwp_info = hwp->hwp_info;
  p->ipt = (Ipcp_IP_Entry*)calloc(PREF_IPCP_IP_TABLE_N, sizeof(Ipcp_IP_Entry));
  p->dpt = (Ipcp_DPT_Entry*)calloc(PREF_IPCP_DPT_N, sizeof(Ipcp_DPT_Entry));
  p->rgn = (Ipcp_Region*)calloc(PREF_IPCP_REGION_N, sizeof(Ipcp_Region));
  p->rrf = (Addr*)calloc(PREF_IPCP_RRF_N, sizeof(Addr));
  p->rrf_cls = (uns8*)malloc(PREF_IPCP_RRF_N);
  memset(p->rrf_cls, IPCP_NCLS, PREF_IPCP_RRF_N);
  for (uns c = 0; c < IPCP_NCLS; c++)
    p->acc_level[c] = 2;
}

/* Effective L1D degree of a class under the accuracy throttle. */
static uns ipcp_deg(Pref_IPCP* p, uns cls, uns deg) {
  if (!PREF_IPCP_THROTTLE_ON || deg == 0 || !(PREF_IPCP_THROTTLE_MASK & (1u << cls)))
    return deg;
  switch (p->acc_level[cls]) {
    case 2:
      return deg;
    case 1:
      return (deg + 1) / 2;
    default:
      return 1; /* keep sampling so the class can recover */
  }
}

/* End of a class's epoch: set its level from the accuracy, then age the counters
   (halving keeps credit for prefetches that are still waiting to be used). */
static void ipcp_epoch(Pref_IPCP* p, uns8 proc_id, uns cls) {
  float acc = (float)p->acc_useful[cls] / (float)p->acc_issued[cls];
  if (acc >= PREF_IPCP_ACC_HI) {
    p->acc_level[cls] = 2;
    STAT_EVENT(proc_id, PREF_IPCP_EPOCH_FULL);
  } else if (acc >= PREF_IPCP_ACC_LO) {
    p->acc_level[cls] = 1;
    STAT_EVENT(proc_id, PREF_IPCP_EPOCH_HALF);
  } else {
    p->acc_level[cls] = 0;
    STAT_EVENT(proc_id, PREF_IPCP_EPOCH_MIN);
  }
  p->acc_issued[cls] /= 2;
  p->acc_useful[cls] /= 2;
}

void pref_ipcp_init(HWP* hwp) {
  if (!pref_hwp_enabled(hwp))
    return;
  ASSERTM(0, !pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UMLC) &&
                 !pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UL1),
          "TYPE_IPCP is an L1D prefetcher: list it in --pref_dcache_prefetchers only\n");
  if (!pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_DCACHE))
    return;
  hwp->hwp_info->enabled = TRUE;
  ipcp_dcache = (Pref_IPCP*)calloc(NUM_CORES, sizeof(Pref_IPCP));
  for (uns i = 0; i < NUM_CORES; i++) {
    ipcp_dcache[i].type = pref_hwp_instance_dest(hwp, PREF_TRAIN_LEVEL_DCACHE);
    ipcp_init_core(hwp, &ipcp_dcache[i]);
  }
}

/* ---------------------------------------------------------------------------------- */

static inline uns ipcp_rrf_idx(Addr line) { return (uns)((line ^ (line >> 7)) % PREF_IPCP_RRF_N); }

/* Queue one prefetch; returns FALSE when the queue is full (stop issuing this round). */
static Flag ipcp_issue(Pref_IPCP* p, uns8 proc_id, Addr line, Flag to_l1, uns cls) {
  if (line == 0 || (line >> (58 - LOG2(DCACHE_LINE_SIZE))) != proc_id)
    return TRUE; /* wrapped below 0 / outside this core's address space: skip */
  uns r = ipcp_rrf_idx(line);
  if (p->rrf[r] == line)
    return TRUE; /* requested recently */
  HWP_Type dest = to_l1 ? PREF_TO_DCACHE : PREF_TO_UMLC;
  if (!pref_addto_dest_req_queue(proc_id, dest, line, p->hwp_info->id))
    return FALSE;
  p->rrf[r] = line;
  p->rrf_cls[r] = to_l1 ? (uns8)cls : IPCP_NCLS; /* only L1D prefetches are scored */
  STAT_EVENT(proc_id, to_l1 ? PREF_IPCP_ISSUE_L1 : PREF_IPCP_ISSUE_MLC);
  if (to_l1 && ++p->acc_issued[cls] >= PREF_IPCP_ACC_EPOCH)
    ipcp_epoch(p, proc_id, cls);
  return TRUE;
}

/* Strided lookahead window [line+stride, line+stride*(l1_deg+mlc_deg)]: lines up to
   l1_deg strides ahead go to the L1D, the rest to the MLC. Frontiers remember what was
   already sent so a steady stream issues about one new prefetch per level per step. */
static void ipcp_issue_strided(Pref_IPCP* p, uns8 proc_id, Ipcp_IP_Entry* e, Addr line, int stride,
                               uns l1_deg, uns mlc_deg, uns cls) {
  if (stride == 0)
    return;
  l1_deg = ipcp_deg(p, cls, l1_deg);
  /* CS lookahead offset: skip the nearest strides (they would arrive late) */
  uns s0 = cls == IPCP_CLS_CS ? PREF_IPCP_CS_START : 0;
  if (e->pf_stride != stride) { /* new pattern: restart both windows at the access */
    e->pf_stride = stride;
    e->l1_frontier = line;
    e->mlc_frontier = line;
  }
  /* frontiers that fell behind the access restart from it */
  if ((int64)(e->l1_frontier - line) * stride < 0)
    e->l1_frontier = line;
  if ((int64)(e->mlc_frontier - line) * stride < 0)
    e->mlc_frontier = line;

  for (uns k = 1 + s0; k <= l1_deg + s0; k++) {
    Addr t = line + (int64)stride * k;
    if ((int64)(t - e->l1_frontier) * stride <= 0)
      continue;
    if (!ipcp_issue(p, proc_id, t, TRUE, cls))
      return;
    e->l1_frontier = t;
  }
  if ((int64)(e->mlc_frontier - e->l1_frontier) * stride < 0)
    e->mlc_frontier = e->l1_frontier; /* lines already sent to the L1D need no MLC prefetch */
  for (uns k = l1_deg + s0 + 1; k <= l1_deg + s0 + mlc_deg; k++) {
    Addr t = line + (int64)stride * k;
    if ((int64)(t - e->mlc_frontier) * stride <= 0)
      continue;
    if (!ipcp_issue(p, proc_id, t, FALSE, cls))
      return;
    e->mlc_frontier = t;
  }
}

/* Region tracker for GS: returns the sweep direction (+1/-1) if the line's region, or the
   region it was entered from, is dense; else 0. */
static int ipcp_region_update(Pref_IPCP* p, Addr line) {
  Addr reg = line >> IPCP_REGION_SHIFT;
  uns bit = (uns)(line & ((1 << IPCP_REGION_SHIFT) - 1));
  Ipcp_Region* r = NULL;
  Ipcp_Region* victim = NULL;
  for (uns i = 0; i < PREF_IPCP_REGION_N; i++) {
    Ipcp_Region* c = &p->rgn[i];
    if (c->valid && c->region == reg) {
      r = c;
      break;
    }
    if (!victim || !c->valid || (victim->valid && c->lru < victim->lru))
      victim = c;
  }
  if (!r) {
    r = victim;
    memset(r, 0, sizeof(*r));
    r->valid = TRUE;
    r->region = reg;
    r->last_line = line;
  }
  r->lru = cycle_count;
  if (!(r->bitmap & (1u << bit))) {
    r->bitmap |= (1u << bit);
    r->count++;
  }
  if (line > r->last_line && r->dir < 7)
    r->dir++;
  else if (line < r->last_line && r->dir > -8)
    r->dir--;
  r->last_line = line;

  if (r->count >= PREF_IPCP_GS_DENSE)
    return r->dir >= 0 ? 1 : -1;
  /* a fresh region continues a dense neighbour's stream */
  for (uns i = 0; i < PREF_IPCP_REGION_N; i++) {
    Ipcp_Region* c = &p->rgn[i];
    if (!c->valid || c->count < PREF_IPCP_GS_DENSE)
      continue;
    if (c->region + 1 == reg && c->dir > 0)
      return 1;
    if (c->region == reg + 1 && c->dir < 0)
      return -1;
  }
  return 0;
}

static void ipcp_train(Pref_IPCP* p, uns8 proc_id, Addr lineAddr, Addr loadPC, Flag miss) {
  if (!p || loadPC == 0)
    return;
  pref_mab_tick(proc_id); /* epoch bookkeeping for the bandits (no-op when off) */
  Addr line = lineAddr >> LOG2(DCACHE_LINE_SIZE);
  int gs_dir = PREF_IPCP_GS_ON ? ipcp_region_update(p, line) : 0;

  uns idx = (uns)((loadPC ^ (loadPC >> 10) ^ (loadPC >> 20)) % PREF_IPCP_IP_TABLE_N);
  uns16 tag = (uns16)((loadPC >> 2) & 0x1FF);
  Ipcp_IP_Entry* e = &p->ipt[idx];

  if (!e->valid || e->tag != tag) {
    memset(e, 0, sizeof(*e));
    e->valid = TRUE;
    e->tag = tag;
    e->last_line = line;
    if (gs_dir)
      ipcp_issue_strided(p, proc_id, e, line, gs_dir, PREF_IPCP_GS_L1_DEG, PREF_IPCP_GS_MLC_DEG, IPCP_CLS_GS);
    return;
  }

  int64 delta = (int64)(line - e->last_line);
  if (delta == 0)
    return; /* same line: nothing new to learn or prefetch */
  e->last_line = line;
  if (delta > IPCP_MAX_DELTA || delta < -IPCP_MAX_DELTA)
    delta = 0; /* too far for the 7-bit fields: an irregular step */

  /* CS training */
  if (delta != 0 && delta == e->stride) {
    if (e->conf < 3)
      e->conf++;
  } else if (e->conf > 0) {
    e->conf--;
  } else {
    e->stride = (int)delta;
  }

  /* CPLX training: dpt[old sig] learns the delta that followed it */
  Ipcp_DPT_Entry* d = &p->dpt[e->sig % PREF_IPCP_DPT_N];
  if (delta != 0 && d->delta == delta) {
    if (d->conf < 3)
      d->conf++;
  } else if (d->conf > 0) {
    d->conf--;
  } else {
    d->delta = (int)delta;
  }
  e->sig = (uns16)(((e->sig << 1) ^ ((uns)delta & 0x7F)) % PREF_IPCP_DPT_N);

  /* prefetch, by class priority */
  if (PREF_IPCP_CS_ON && e->conf >= PREF_IPCP_CS_CONF && e->stride != 0) {
    STAT_EVENT(proc_id, PREF_IPCP_CLASS_CS);
    ipcp_issue_strided(p, proc_id, e, line, e->stride, pref_mab_l1_cs_deg(proc_id, PREF_IPCP_CS_L1_DEG),
                       PREF_IPCP_CS_MLC_DEG, IPCP_CLS_CS);
  } else if (gs_dir) {
    STAT_EVENT(proc_id, PREF_IPCP_CLASS_GS);
    ipcp_issue_strided(p, proc_id, e, line, gs_dir, PREF_IPCP_GS_L1_DEG, PREF_IPCP_GS_MLC_DEG, IPCP_CLS_GS);
  } else if (PREF_IPCP_CPLX_ON && pref_mab_l1_cplx_on(proc_id) && p->dpt[e->sig % PREF_IPCP_DPT_N].conf >= 1) {
    STAT_EVENT(proc_id, PREF_IPCP_CLASS_CPLX);
    uns16 s = e->sig;
    Addr t = line;
    uns l1_deg = ipcp_deg(p, IPCP_CLS_CPLX, PREF_IPCP_CPLX_L1_DEG);
    for (uns k = 1; k <= PREF_IPCP_CPLX_L1_DEG + PREF_IPCP_CPLX_MLC_DEG; k++) {
      if (k > l1_deg && k <= PREF_IPCP_CPLX_L1_DEG)
        continue; /* throttled L1D slots are skipped, but keep walking the chain */
      Ipcp_DPT_Entry* n = &p->dpt[s % PREF_IPCP_DPT_N];
      if (n->conf < 1 || n->delta == 0)
        break;
      t += (int64)n->delta;
      if (!ipcp_issue(p, proc_id, t, k <= PREF_IPCP_CPLX_L1_DEG, IPCP_CLS_CPLX))
        break;
      s = (uns16)(((s << 1) ^ ((uns)n->delta & 0x7F)) % PREF_IPCP_DPT_N);
    }
  } else if (PREF_IPCP_NL_ON && miss && pref_mab_l1_on(proc_id)) {
    STAT_EVENT(proc_id, PREF_IPCP_CLASS_NL);
    if (ipcp_deg(p, IPCP_CLS_NL, 1))
      ipcp_issue(p, proc_id, line + 1, TRUE, IPCP_CLS_NL);
  } else {
    STAT_EVENT(proc_id, PREF_IPCP_CLASS_NONE);
  }
}

/* The DCACHE hooks are single-core (proc 0), as in the other prefetchers. */
void pref_ipcp_dl0_miss(Addr lineAddr, Addr loadPC) { ipcp_train(ipcp_dcache, 0, lineAddr, loadPC, TRUE); }
void pref_ipcp_dl0_hit(Addr lineAddr, Addr loadPC) { ipcp_train(ipcp_dcache, 0, lineAddr, loadPC, FALSE); }
/* A demand load hit a prefetched line: credit the class that brought it in, then train. */
void pref_ipcp_dl0_pref_hit(Addr lineAddr, Addr loadPC) {
  Pref_IPCP* p = ipcp_dcache;
  if (p) {
    Addr line = lineAddr >> LOG2(DCACHE_LINE_SIZE);
    uns r = ipcp_rrf_idx(line);
    uns cls = p->rrf_cls[r];
    if (p->rrf[r] == line && cls < IPCP_NCLS) {
      p->acc_useful[cls]++;
      p->rrf_cls[r] = IPCP_NCLS;
      if (cls == IPCP_CLS_CS)
        STAT_EVENT(0, PREF_IPCP_USEFUL_CS);
      else if (cls == IPCP_CLS_CPLX)
        STAT_EVENT(0, PREF_IPCP_USEFUL_CPLX);
    }
  }
  ipcp_train(p, 0, lineAddr, loadPC, FALSE);
}
