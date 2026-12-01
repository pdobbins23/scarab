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
 * File         : pref_bingo.c
 * Description  : CSE220 Lab 4 Part B. Bingo-style spatial footprint MLC prefetcher
 *                (Bakhshalipour et al., HPCA 2019).
 *
 * Regions of PREF_BINGO_REGION_LINES lines.  The first MLC access to a region not in the
 * accumulation table (AT) is its trigger: we record (PC, trigger line) and accumulate the
 * bitmap of lines the MLC sees in that region until the entry leaves the AT; the bitmap
 * is then stored in the pattern history table (PHT).  The PHT is indexed by hash(PC,
 * trigger offset) and each entry also carries a hash of (PC, trigger line).  On a new
 * trigger: an entry matching (PC, line) gives its footprint directly ("long event");
 * otherwise the (PC, offset) matches in the set vote and lines present in at least
 * PREF_BINGO_VOTE percent of them are prefetched ("short event").
 *
 * Hardware storage (defaults, per core):
 *   PHT  128 sets x 16 ways x (32b footprint + 16b long tag + 8b short tag + 4b LRU + 1b) = 15.25 KiB
 *   AT   64 x (1b + 37b region + 48b PC + 42b trigger line + 32b footprint + 6b LRU)     = 1.30 KiB
 *   Total 16,944 B (16.5 KiB), AT fields billed at simulated (full) width.
 *   The accuracy filter (pref_bingo_filt_n x 13b) is extra; it is 0 in the submitted config.
 ***************************************************************************************/

#include <string.h>

#include "prefetcher/pref_bingo.h"

#include "globals/assert.h"
#include "globals/global_defs.h"
#include "globals/global_types.h"
#include "globals/global_vars.h"
#include "globals/utils.h"

#include "core.param.h"
#include "general.param.h"
#include "memory/memory.param.h"
#include "prefetcher/pref.param.h"
#include "prefetcher/pref_bingo.param.h"

#include "prefetcher/pref_common.h"
#include "prefetcher/pref_mab.h"
#include "statistics.h"

extern HWP_Common pref;

static Pref_Bingo* bingo_mlc = NULL;

void pref_bingo_init(HWP* hwp) {
  if (!pref_hwp_enabled(hwp))
    return;
  ASSERTM(0, !pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_DCACHE) &&
                 !pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UL1),
          "TYPE_BINGO is an MLC prefetcher: list it in --pref_mlc_prefetchers only\n");
  ASSERTM(0, PREF_BINGO_REGION_LINES <= 64, "pref_bingo_region_lines must be <= 64\n");
  if (!pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UMLC))
    return;
  hwp->hwp_info->enabled = TRUE;
  bingo_mlc = (Pref_Bingo*)calloc(NUM_CORES, sizeof(Pref_Bingo));
  for (uns i = 0; i < NUM_CORES; i++) {
    Pref_Bingo* p = &bingo_mlc[i];
    p->hwp_info = hwp->hwp_info;
    p->dest = pref_hwp_instance_dest(hwp, PREF_TRAIN_LEVEL_UMLC);
    p->at = (Bingo_AT*)calloc(PREF_BINGO_AT_N, sizeof(Bingo_AT));
    p->pht = (Bingo_PHT*)calloc(PREF_BINGO_PHT_SETS * PREF_BINGO_PHT_WAYS, sizeof(Bingo_PHT));
    p->filt = (uns16*)calloc(PREF_BINGO_FILT_N, sizeof(uns16));
    p->on = TRUE;
  }
}

static inline uns64 bingo_mix(uns64 x) {
  x ^= x >> 33;
  x *= 0xff51afd7ed558ccdull;
  x ^= x >> 33;
  x *= 0xc4ceb9fe1a85ec53ull;
  x ^= x >> 33;
  return x;
}

static inline uns bingo_set(Addr pc, uns off) {
  return (uns)(bingo_mix(((uns64)pc << 6) ^ off) % PREF_BINGO_PHT_SETS);
}
static inline uns16 bingo_long_tag(Addr pc, Addr line) { return (uns16)bingo_mix(((uns64)pc << 20) ^ line ^ 0x5bd1e995ull); }
static inline uns8 bingo_short_tag(Addr pc, uns off) { return (uns8)(bingo_mix(((uns64)pc << 6) ^ off) >> 40); }

/* Accuracy filter: every predicted line (issued or not) leaves a 12-bit tag + valid bit in a
   direct-mapped table; a later demand access to it counts as useful.  Each epoch of
   PREF_BINGO_EPOCH predictions, issuing is switched on iff useful/predicted >= ACC_LO%. */
static inline uns bingo_fidx(Addr line) { return (uns)(bingo_mix(line ^ 0x9e3779b9ull) % PREF_BINGO_FILT_N); }
static inline uns16 bingo_ftag(Addr line) { return (uns16)(0x8000 | ((bingo_mix(line) >> 20) & 0xfff)); }

static void bingo_demand(Pref_Bingo* p, Addr line) {
  if (!PREF_BINGO_FILT_N)
    return;
  uns i = bingo_fidx(line);
  if (p->filt[i] == bingo_ftag(line)) {
    p->filt[i] = 0;
    p->useful++;
  }
}

static void bingo_predicted(Pref_Bingo* p, uns8 proc_id, Addr line) {
  if (!PREF_BINGO_FILT_N)
    return;
  p->filt[bingo_fidx(line)] = bingo_ftag(line);
  if (++p->predicted >= PREF_BINGO_EPOCH) {
    p->on = p->useful * 100 >= PREF_BINGO_ACC_LO * p->predicted;
    STAT_EVENT(proc_id, p->on ? PREF_BINGO_EPOCH_ON : PREF_BINGO_EPOCH_OFF);
    p->useful = p->predicted = 0;
  }
}

/* AT entry leaves: store its footprint in the PHT. */
static void bingo_commit(Pref_Bingo* p, Bingo_AT* a) {
  if (!a->valid)
    return;
  uns off = (uns)(a->trig_line % PREF_BINGO_REGION_LINES);
  Bingo_PHT* set = &p->pht[bingo_set(a->pc, off) * PREF_BINGO_PHT_WAYS];
  uns16 lt = bingo_long_tag(a->pc, a->trig_line);
  Bingo_PHT* v = &set[0];
  for (uns w = 0; w < PREF_BINGO_PHT_WAYS; w++) {
    Bingo_PHT* e = &set[w];
    if (e->valid && e->long_tag == lt) {
      v = e;
      break;
    }
    if (!e->valid || (v->valid && e->lru < v->lru))
      v = e;
  }
  v->valid = TRUE;
  v->long_tag = lt;
  v->short_tag = bingo_short_tag(a->pc, off);
  v->footprint = a->footprint;
  v->lru = cycle_count;
  STAT_EVENT(0, PREF_BINGO_COMMIT);
}

/* Set dueling (DIP-style) on MLC demand misses: 1/PREF_BINGO_DUEL of the regions always
   issue, another 1/PREF_BINGO_DUEL never issue; a 10-bit PSEL picks for the rest. */
static inline int bingo_duel_group(Addr region) {
  if (!PREF_BINGO_DUEL)
    return 0;
  uns h = (uns)(bingo_mix(region ^ 0xd1b54a32ull) % PREF_BINGO_DUEL);
  return h == 0 ? 1 : h == 1 ? -1 : 0; /* 1 = leader on, -1 = leader off, 0 = follower */
}

static void bingo_duel_miss(Pref_Bingo* p, uns8 proc_id, Addr lineAddr) {
  int g = bingo_duel_group((lineAddr >> LOG2(MLC_LINE_SIZE)) / PREF_BINGO_REGION_LINES);
  if (g > 0 && p->psel < 511)
    p->psel++;
  else if (g < 0 && p->psel > -512)
    p->psel--;
}

static void bingo_access(Pref_Bingo* p, uns8 proc_id, Addr lineAddr, Addr pc) {
  Addr line = lineAddr >> LOG2(MLC_LINE_SIZE);
  Addr region = line / PREF_BINGO_REGION_LINES;
  uns off = (uns)(line % PREF_BINGO_REGION_LINES);

  bingo_demand(p, line);
  Bingo_AT* v = &p->at[0];
  for (uns i = 0; i < PREF_BINGO_AT_N; i++) {
    Bingo_AT* a = &p->at[i];
    if (a->valid && a->region == region) {
      a->footprint |= 1ull << off;
      a->lru = cycle_count;
      return;
    }
    if (!a->valid || (v->valid && a->lru < v->lru))
      v = a;
  }

  /* trigger access: new region */
  STAT_EVENT(proc_id, PREF_BINGO_TRIGGER);
  bingo_commit(p, v);
  v->valid = TRUE;
  v->region = region;
  v->pc = pc;
  v->trig_line = line;
  v->footprint = 1ull << off;
  v->lru = cycle_count;

  Bingo_PHT* set = &p->pht[bingo_set(pc, off) * PREF_BINGO_PHT_WAYS];
  uns16 lt = bingo_long_tag(pc, line);
  uns8 st = bingo_short_tag(pc, off);
  uns64 fp = 0;
  Flag found = FALSE;
  for (uns w = 0; w < PREF_BINGO_PHT_WAYS; w++)
    if (set[w].valid && set[w].long_tag == lt) {
      fp = set[w].footprint;
      set[w].lru = cycle_count;
      found = TRUE;
      STAT_EVENT(proc_id, PREF_BINGO_LONG_HIT);
      break;
    }
  if (!found) {
    uns n = 0, cnt[64];
    memset(cnt, 0, sizeof(cnt));
    for (uns w = 0; w < PREF_BINGO_PHT_WAYS; w++)
      if (set[w].valid && set[w].short_tag == st) {
        n++;
        for (uns b = 0; b < PREF_BINGO_REGION_LINES; b++)
          if (set[w].footprint >> b & 1)
            cnt[b]++;
      }
    if (!n)
      return;
    STAT_EVENT(proc_id, PREF_BINGO_SHORT_HIT);
    for (uns b = 0; b < PREF_BINGO_REGION_LINES; b++)
      if (cnt[b] * 100 >= PREF_BINGO_VOTE * n)
        fp |= 1ull << b;
  }

  if (PREF_BINGO_MAB_GATE && !pref_mab_spp_on(proc_id))
    return;
  if (!pref_mab_bingo_on(proc_id))
    return;
  if (PREF_BINGO_DUEL) {
    int g = bingo_duel_group(region);
    if (g < 0 || (g == 0 && p->psel > (int)PREF_BINGO_DUEL_BIAS)) {
      STAT_EVENT(proc_id, PREF_BINGO_DUEL_SKIP);
      return;
    }
  }
  if (PREF_BINGO_BW_DRAM && pref_dram_util(proc_id) >= PREF_BINGO_BW_DRAM)
    return; /* DRAM busy: hold off the spatial footprint */
  uns issued = 0;
  for (uns d = 1; d < PREF_BINGO_REGION_LINES; d++) {
    /* issue nearest-first around the trigger */
    for (int s = 0; s < 2; s++) {
      int b = s ? (int)off - (int)d : (int)off + (int)d;
      if (b < 0 || b >= (int)PREF_BINGO_REGION_LINES || !(fp >> b & 1))
        continue;
      Addr pl = region * PREF_BINGO_REGION_LINES + (Addr)b;
      bingo_predicted(p, proc_id, pl);
      if (!p->on)
        continue;
      if (pref.cores[proc_id]->umlc_req_queue.count >= (int)PREF_BINGO_BW_Q)
        return;
      if (!pref_addto_dest_req_queue(proc_id, p->dest, pl, p->hwp_info->id))
        return;
      STAT_EVENT(proc_id, PREF_BINGO_ISSUE);
      if (PREF_BINGO_MAX_DEG && ++issued >= PREF_BINGO_MAX_DEG)
        return;
    }
  }
}

void pref_bingo_umlc_miss(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  if (bingo_mlc && PREF_BINGO_DUEL)
    bingo_duel_miss(&bingo_mlc[proc_id], proc_id, lineAddr);
  if (bingo_mlc)
    bingo_access(&bingo_mlc[proc_id], proc_id, lineAddr, loadPC);
}

void pref_bingo_umlc_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  if (bingo_mlc)
    bingo_access(&bingo_mlc[proc_id], proc_id, lineAddr, loadPC);
}

void pref_bingo_umlc_pref_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  if (bingo_mlc)
    bingo_access(&bingo_mlc[proc_id], proc_id, lineAddr, loadPC);
}
