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
 * File         : prefetcher/pref_tmp.c
 * Description  : CSE220 Lab 4 Part B: PC-localized temporal prefetcher at the MLC.
 *
 * Irregular (pointer-chasing) loads defeat stream/stride/delta prefetchers, but the
 * sequence of lines a given load misses on tends to repeat. A per-PC training table
 * remembers each load's previous MLC miss; on a new miss B by the same load, the pair
 * (A -> B) is stored in a set-associative correlation table. On an MLC miss or a demand
 * hit to a prefetched line at A, the prefetcher follows the chain A -> B -> C ... up to
 * `degree` links and prefetches each successor into the MLC. Pairs closer than
 * `min_dist` lines are not stored: the stream prefetcher already covers them.
 *
 * Storage, billed at simulated widths. Only compact mode (--pref_tmp_compact 1) is
 * budget-valid: non-compact mode matches on the full trigger line and stores the full
 * successor (42b each), e.g. 1920 x 16 x 89b = 334 KiB.
 * Submitted config (compact, 1920 sets x 16 ways, recent filter 128):
 *   correlation 1920 x 16 x (1 valid + 10 tag + 16 low succ + 6 LUT idx + 4 LRU + 1 conf)
 *                = 1920 x 16 x 38b = 142.5 KiB
 *   training    256 x (1 + 48b PC + 42b line) = 2.8 KiB
 *   LUT         64 x (1 + 26b upper bits)     = 0.2 KiB
 *   filter      128 x 42b                     = 0.7 KiB
 *   pointers    6b LUT replacement + 7b filter position = 2 B
 *   Total 149,722 B (146.2 KiB).
 ***************************************************************************************/

#include "prefetcher/pref_tmp.h"

#include "globals/assert.h"
#include "globals/global_defs.h"
#include "globals/global_types.h"
#include "globals/global_vars.h"
#include "globals/utils.h"

#include "core.param.h"
#include "general.param.h"
#include "memory/memory.param.h"
#include "prefetcher/pref.param.h"
#include "prefetcher/pref_tmp.param.h"

#include "prefetcher/pref_common.h"
#include "prefetcher/pref_mab.h"
#include "statistics.h"

static Pref_Tmp* tmp_mlc = NULL;

/* Back-pressure from the MLC prefetch queue (see pref_spp.c). */
extern HWP_Common pref;

void pref_tmp_init(HWP* hwp) {
  if (!pref_hwp_enabled(hwp))
    return;
  ASSERTM(0, !pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_DCACHE) &&
                 !pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UL1),
          "TYPE_TMP is an MLC prefetcher: list it in --pref_mlc_prefetchers only\n");
  if (!pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UMLC))
    return;
  hwp->hwp_info->enabled = TRUE;
  tmp_mlc = (Pref_Tmp*)calloc(NUM_CORES, sizeof(Pref_Tmp));
  for (uns i = 0; i < NUM_CORES; i++) {
    Pref_Tmp* p = &tmp_mlc[i];
    p->hwp_info = hwp->hwp_info;
    p->dest = pref_hwp_instance_dest(hwp, PREF_TRAIN_LEVEL_UMLC);
    p->train = (Tmp_Train_Entry*)calloc(PREF_TMP_TRAIN_N, sizeof(Tmp_Train_Entry));
    p->meta = (Tmp_Meta_Entry*)calloc(PREF_TMP_SETS * PREF_TMP_WAYS, sizeof(Tmp_Meta_Entry));
    p->recent = (Addr*)calloc(PREF_TMP_RECENT_N, sizeof(Addr));
    p->lut = (Addr*)calloc(PREF_TMP_LUT_N, sizeof(Addr));
    p->lut_valid = (Flag*)calloc(PREF_TMP_LUT_N, sizeof(Flag));
  }
}

static inline uns tmp_set(Addr line) { return (uns)((line ^ (line >> 13) ^ (line >> 26)) % PREF_TMP_SETS); }

/* Compact mode (Triage-style entry compression): the trigger is kept only as a
   PREF_TMP_TAG_BITS partial tag, and the successor as its low 16 bits plus an index
   into a small LUT of upper bits.  Aliasing and LUT replacement are modelled, so a
   stale entry can decode to a wrong line exactly as the hardware would. */
static inline Addr tmp_key(Addr line) {
  if (!PREF_TMP_COMPACT)
    return line;
  return ((line >> 11) ^ (line >> 21) ^ (line >> 31)) & ((1ull << PREF_TMP_TAG_BITS) - 1);
}

static Addr tmp_encode(Pref_Tmp* p, Addr line) {
  if (!PREF_TMP_COMPACT)
    return line;
  Addr hi = line >> 16;
  uns i;
  for (i = 0; i < PREF_TMP_LUT_N; i++)
    if (p->lut_valid[i] && p->lut[i] == hi)
      break;
  if (i == PREF_TMP_LUT_N) {
    i = p->lut_pos++ % PREF_TMP_LUT_N;
    p->lut[i] = hi;
    p->lut_valid[i] = TRUE;
    STAT_EVENT(0, PREF_TMP_LUT_REPLACE);
  }
  return ((Addr)i << 16) | (line & 0xFFFF);
}

static inline Addr tmp_decode(Pref_Tmp* p, Addr enc) {
  if (!PREF_TMP_COMPACT)
    return enc;
  return (p->lut[enc >> 16] << 16) | (enc & 0xFFFF);
}

static Tmp_Meta_Entry* tmp_lookup(Pref_Tmp* p, Addr trig) {
  Tmp_Meta_Entry* set = &p->meta[tmp_set(trig) * PREF_TMP_WAYS];
  Addr key = tmp_key(trig);
  for (uns w = 0; w < PREF_TMP_WAYS; w++)
    if (set[w].valid && set[w].trig == key)
      return &set[w];
  return NULL;
}

static void tmp_store(Pref_Tmp* p, Addr a, Addr b) {
  Tmp_Meta_Entry* e = tmp_lookup(p, a);
  b = tmp_encode(p, b);
  if (e) {
    e->lru = cycle_count;
    if (e->next == b)
      e->conf = TRUE;
    else if (e->conf)
      e->conf = FALSE;
    else
      e->next = b;
    return;
  }
  Tmp_Meta_Entry* set = &p->meta[tmp_set(a) * PREF_TMP_WAYS];
  Tmp_Meta_Entry* v = &set[0];
  for (uns w = 0; w < PREF_TMP_WAYS; w++) {
    if (!set[w].valid) {
      v = &set[w];
      break;
    }
    if (set[w].lru < v->lru)
      v = &set[w];
  }
  v->valid = TRUE;
  v->trig = tmp_key(a);
  v->next = b;
  v->conf = FALSE;
  v->lru = cycle_count;
}

/* Returns FALSE when the prefetch queue is full. */
static Flag tmp_issue(Pref_Tmp* p, uns8 proc_id, Addr line, uns dest) {
  if (line == 0 || (line >> (58 - LOG2(MLC_LINE_SIZE))) != proc_id)
    return TRUE;
  if (!pref_mab_tmp_on(proc_id))
    return TRUE; /* bandit has this prefetcher switched off */
  for (uns i = 0; i < PREF_TMP_RECENT_N; i++)
    if (p->recent[i] == line) {
      STAT_EVENT(proc_id, PREF_TMP_FILTERED);
      return TRUE;
    }
  if (!pref_addto_dest_req_queue(proc_id, dest, line, p->hwp_info->id)) {
    STAT_EVENT(proc_id, PREF_TMP_QUEUE_FULL);
    return FALSE;
  }
  p->recent[p->recent_pos++ % PREF_TMP_RECENT_N] = line;
  STAT_EVENT(proc_id, PREF_TMP_ISSUE);
  return TRUE;
}

static void tmp_trigger(Pref_Tmp* p, uns8 proc_id, Addr lineAddr, Addr pc, Flag train) {
  Addr line = lineAddr >> LOG2(MLC_LINE_SIZE);
  STAT_EVENT(proc_id, PREF_TMP_TRIGGER);

  if (train && pc) {
    Tmp_Train_Entry* t = &p->train[(uns)((pc ^ (pc >> 9)) % PREF_TMP_TRAIN_N)];
    if (t->valid && t->pc == pc && t->last != line) {
      Addr d = t->last > line ? t->last - line : line - t->last;
      if (d >= PREF_TMP_MIN_DIST) {
        tmp_store(p, t->last, line);
        STAT_EVENT(proc_id, PREF_TMP_TRAIN);
      } else
        STAT_EVENT(proc_id, PREF_TMP_TRAIN_NEAR);
    }
    t->valid = TRUE;
    t->pc = pc;
    t->last = line;
  }

  uns degree = PREF_TMP_DEGREE;
  if (PREF_TMP_BW_Q && pref.cores[proc_id]->umlc_req_queue.count >= (int)PREF_TMP_BW_Q) {
    degree = MIN2(degree, PREF_TMP_BW_DEGREE);
    STAT_EVENT(proc_id, PREF_TMP_CONGESTED);
  }
  /* nearest K successors fill the L1D directly (PREF_TMP_L1_FIRST, or all of them when the
     dest bandit picks its L1D arm); the rest go to the configured destination */
  uns l1k = PREF_TMP_L1_FIRST;
  if (pref_mab_tmp_l1(proc_id))
    l1k = l1k ? l1k : degree;
  else if (pref_mab_tmpdest_live(proc_id))
    l1k = 0;
  if (PREF_TMP_BW_DRAM && pref_dram_util(proc_id) >= PREF_TMP_BW_DRAM) {
    degree = MIN2(degree, PREF_TMP_BW_DEGREE);
    STAT_EVENT(proc_id, PREF_TMP_CONGESTED);
  }
  Addr cur = line;
  for (uns d = 0; d < degree; d++) {
    Tmp_Meta_Entry* e = tmp_lookup(p, cur);
    if (!e) {
      if (d == 0)
        STAT_EVENT(proc_id, PREF_TMP_META_MISS);
      return;
    }
    if (d == 0)
      STAT_EVENT(proc_id, PREF_TMP_META_HIT);
    e->lru = cycle_count;
    Addr next = tmp_decode(p, e->next);
    if (next == line || !tmp_issue(p, proc_id, next, d < l1k ? PREF_TO_DCACHE : p->dest))
      return;
    cur = next;
  }
}

void pref_tmp_umlc_miss(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  if (tmp_mlc)
    tmp_trigger(&tmp_mlc[proc_id], proc_id, lineAddr, loadPC, TRUE);
}

/* A demand reached a prefetched line: the load would have missed here, so it continues
   both the training sequence and the prefetch chain. */
void pref_tmp_umlc_pref_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  if (tmp_mlc && PREF_TMP_PREF_HIT)
    tmp_trigger(&tmp_mlc[proc_id], proc_id, lineAddr, loadPC, TRUE);
}
