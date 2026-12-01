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
 * File         : prefetcher/pref_mab.c
 * Description  : CSE220 Lab 4 Part B: bandit controller for the MLC prefetchers.
 *
 * Which MLC prefetchers help depends on the program: SPP wins big on cactuBSSN, the
 * temporal prefetcher on gcc, a long stream distance on mcf/lbm, while the same choices
 * cost bandwidth-bound codes (lbm, fotonik, roms) several percent. Following the
 * Micro-Armed Bandit (MICRO 2023), the controller treats each ensemble setting as an
 * arm, runs one arm per epoch of PREF_MAB_EPOCH retired instructions, and uses the
 * epoch's IPC as the reward in a Discounted-UCB policy so it tracks phase changes.
 * SPP and tmp keep training while their arm is off; only issuing is gated.
 *
 * A second, independent bandit (PREF_MAB_L1_ON) picks the L1D IPCP aggressiveness the
 * same way: cactuBSSN/povray/namd lose L1D hits to IPCP pollution while bwaves/wrf need it.
 *
 * Hardware: per arm a discounted reward sum and count (billed at the simulated 64-bit
 * double width), current-arm registers, and instruction/cycle counters. With the MLC,
 * Bingo and temporal-destination bandits plus the DRAM meter: 235 B in total.
 ***************************************************************************************/

#include "prefetcher/pref_mab.h"

#include <math.h>

#include "globals/assert.h"
#include "globals/global_defs.h"
#include "globals/global_types.h"
#include "globals/global_vars.h"
#include "globals/utils.h"

#include "core.param.h"
#include "prefetcher/pref_mab.param.h"
#include "statistics.h"

#define MAB_MAX_ARMS 8
#define MAB_ARMS 8
#define MAB_L1_ARMS 5

typedef struct {
  uns dist;
  Flag spp;
  Flag tmp;
} Mab_Arm;

/* MLC arm table: stream distance, SPP on, tmp on */
static const Mab_Arm mab_arms[MAB_ARMS] = {
    {16, FALSE, FALSE}, {32, FALSE, FALSE}, {64, FALSE, FALSE}, {16, FALSE, TRUE},
    {64, FALSE, TRUE},  {16, TRUE, TRUE},   {64, TRUE, TRUE},   {16, TRUE, FALSE},
};

typedef struct {
  uns cs_deg;  /* 0 = IPCP L1D prefetching off */
  Flag cplx;
} Mab_L1_Arm;

/* L1D arm table: IPCP constant-stride degree, complex-stride class on */
static const Mab_L1_Arm mab_l1_arms[MAB_L1_ARMS] = {
    {6, TRUE}, {3, TRUE}, {6, FALSE}, {12, TRUE}, {0, FALSE},
};

typedef struct {
  double n[MAB_MAX_ARMS];
  double s[MAB_MAX_ARMS];
  Flag tried[MAB_MAX_ARMS];
  uns cur;
} Mab_Bandit;

typedef struct {
  Mab_Bandit mlc;
  Mab_Bandit l1;
  Mab_Bandit bg; /* independent 2-arm bandit: Bingo off (0) / on (1) */
  Mab_Bandit td; /* independent 2-arm bandit: temporal fills MLC (0) / L1D (1) */
  Counter start_inst;
  Counter start_cycle;
  Flag started;
  double ema; /* running mean epoch IPC (PREF_MAB_NORM) */
  uns rot;    /* which bandit re-picks this epoch (PREF_MAB_ROT) */
} Mab_State;

static Mab_State mab_state[MAX_NUM_PROCS];

static uns mab_pick(Mab_Bandit* b, uns narms, uns mask, int fixed) {
  if (fixed >= 0)
    return (uns)fixed;
  double ntot = 0, stot = 0;
  for (uns a = 0; a < narms; a++) {
    if (!((mask >> a) & 1))
      continue;
    if (!b->tried[a])
      return a; /* initial round-robin */
    ntot += b->n[a];
    stot += b->s[a];
  }
  double rbar = stot / ntot;
  double best = -1e30;
  uns best_a = b->cur;
  for (uns a = 0; a < narms; a++) {
    if (!((mask >> a) & 1))
      continue;
    double v = b->s[a] / b->n[a] + PREF_MAB_C * rbar * sqrt(log(ntot) / b->n[a]);
    if (v > best) {
      best = v;
      best_a = a;
    }
  }
  return best_a;
}

static void mab_reward(Mab_Bandit* b, uns narms, double r) {
  for (uns a = 0; a < narms; a++) {
    b->n[a] *= PREF_MAB_GAMMA;
    b->s[a] *= PREF_MAB_GAMMA;
  }
  b->n[b->cur] += 1.0;
  b->s[b->cur] += r;
  b->tried[b->cur] = TRUE;
}

static void mab_choose_rot(Mab_State* m) {
  /* re-pick one bandit per epoch so a reward change can be credited to one switch */
  for (uns k = 0; k < 4; k++) {
    uns w = (m->rot + k) % 4;
    if (w == 0 && PREF_MAB_ON) {
      m->mlc.cur = mab_pick(&m->mlc, MAB_ARMS, PREF_MAB_ARM_MASK, PREF_MAB_FIXED);
    } else if (w == 1 && PREF_MAB_L1_ON) {
      m->l1.cur = mab_pick(&m->l1, MAB_L1_ARMS, PREF_MAB_L1_ARM_MASK, PREF_MAB_L1_FIXED);
    } else if (w == 2 && PREF_MAB_BINGO_ON) {
      m->bg.cur = mab_pick(&m->bg, 2, 3, -1);
    } else if (w == 3 && PREF_MAB_TMPDEST_ON) {
      m->td.cur = mab_pick(&m->td, 2, 3, -1);
    } else {
      continue;
    }
    m->rot = (w + 1) % 4;
    return;
  }
}

static void mab_choose(Mab_State* m) {
  m->mlc.cur = mab_pick(&m->mlc, MAB_ARMS, PREF_MAB_ARM_MASK, PREF_MAB_FIXED);
  m->l1.cur = mab_pick(&m->l1, MAB_L1_ARMS, PREF_MAB_L1_ARM_MASK, PREF_MAB_L1_FIXED);
  m->bg.cur = mab_pick(&m->bg, 2, 3, -1);
  m->td.cur = mab_pick(&m->td, 2, 3, -1);
}

/* DRAM bandwidth meter (as in Pythia/FDP: the memory controller's access count, sampled per
   window): lines moved over the bus per PREF_DRAM_WIN cycles, as % of single-channel peak
   (one 64B line per PREF_DRAM_LINE_X3/3 core cycles). Two counters per core. */
static struct {
  Counter cyc;
  Counter acc;
  uns util;
} dram_m[MAX_NUM_PROCS];

static void dram_meter(uns8 proc_id) {
  Counter now = cycle_count;
  if (now - dram_m[proc_id].cyc < PREF_DRAM_WIN)
    return;
  Counter acc = GET_STAT_EVENT(proc_id, BUS_DEMAND_ACCESS) + GET_STAT_EVENT(proc_id, BUS_PREF_ACCESS);
  Counter dc = now - dram_m[proc_id].cyc;
  if (dram_m[proc_id].cyc) {
    Counter u = (acc - dram_m[proc_id].acc) * PREF_DRAM_LINE_X3 * 100 / (3 * dc);
    dram_m[proc_id].util = (uns)MIN2(u, 100);
    STAT_EVENT(proc_id, PREF_DRAM_WINS);
    INC_STAT_EVENT(proc_id, PREF_DRAM_UTIL_SUM, dram_m[proc_id].util);
  }
  dram_m[proc_id].cyc = now;
  dram_m[proc_id].acc = acc;
}

uns pref_dram_util(uns8 proc_id) {
  return dram_m[proc_id].util;
}

void pref_mab_tick(uns8 proc_id) {
  dram_meter(proc_id);
  if (!PREF_MAB_ON && !PREF_MAB_L1_ON && !PREF_MAB_BINGO_ON && !PREF_MAB_TMPDEST_ON)
    return;
  Mab_State* m = &mab_state[proc_id];
  if (!m->started) {
    m->started = TRUE;
    mab_choose(m);
    m->start_inst = inst_count[proc_id];
    m->start_cycle = cycle_count;
    return;
  }
  Counter insts = inst_count[proc_id] - m->start_inst;
  if (insts < PREF_MAB_EPOCH)
    return;
  Counter cycles = cycle_count - m->start_cycle;
  double r = cycles ? (double)insts / (double)cycles : 0.0;
  if (PREF_MAB_NORM) {
    /* reward relative to the running mean IPC: cancels slow phase drift */
    double ipc = r;
    if (m->ema <= 0)
      m->ema = ipc;
    r = m->ema > 0 ? ipc / m->ema : 1.0;
    m->ema += (ipc - m->ema) / (double)PREF_MAB_NORM;
  }
  mab_reward(&m->mlc, MAB_ARMS, r);
  mab_reward(&m->l1, MAB_L1_ARMS, r);
  if (PREF_MAB_BINGO_ON)
    mab_reward(&m->bg, 2, r);
  if (PREF_MAB_TMPDEST_ON)
    mab_reward(&m->td, 2, r);
  if (PREF_MAB_ROT)
    mab_choose_rot(m);
  else
    mab_choose(m);
  if (PREF_MAB_ON)
    STAT_EVENT(proc_id, PREF_MAB_EPOCH_ARM0 + m->mlc.cur);
  if (PREF_MAB_L1_ON)
    STAT_EVENT(proc_id, PREF_MAB_L1_EPOCH_ARM0 + m->l1.cur);
  if (PREF_MAB_BINGO_ON)
    STAT_EVENT(proc_id, m->bg.cur ? PREF_MAB_BINGO_EPOCH_ON : PREF_MAB_BINGO_EPOCH_OFF);
  if (PREF_MAB_TMPDEST_ON)
    STAT_EVENT(proc_id, m->td.cur ? PREF_MAB_TMPDEST_EPOCH_L1 : PREF_MAB_TMPDEST_EPOCH_MLC);
  m->start_inst = inst_count[proc_id];
  m->start_cycle = cycle_count;
}

static inline Flag mab_live(uns8 proc_id, Flag on) {
  return on && mab_state[proc_id].started;
}

uns pref_mab_distance(uns8 proc_id, uns dflt) {
  return mab_live(proc_id, PREF_MAB_ON) ? mab_arms[mab_state[proc_id].mlc.cur].dist : dflt;
}

Flag pref_mab_spp_on(uns8 proc_id) {
  return !mab_live(proc_id, PREF_MAB_ON) || mab_arms[mab_state[proc_id].mlc.cur].spp;
}

Flag pref_mab_tmp_on(uns8 proc_id) {
  return !mab_live(proc_id, PREF_MAB_ON) || mab_arms[mab_state[proc_id].mlc.cur].tmp;
}

uns pref_mab_l1_cs_deg(uns8 proc_id, uns dflt) {
  return mab_live(proc_id, PREF_MAB_L1_ON) ? mab_l1_arms[mab_state[proc_id].l1.cur].cs_deg : dflt;
}

Flag pref_mab_l1_cplx_on(uns8 proc_id) {
  return !mab_live(proc_id, PREF_MAB_L1_ON) || mab_l1_arms[mab_state[proc_id].l1.cur].cplx;
}

Flag pref_mab_l1_on(uns8 proc_id) {
  return !mab_live(proc_id, PREF_MAB_L1_ON) || mab_l1_arms[mab_state[proc_id].l1.cur].cs_deg > 0;
}

Flag pref_mab_bingo_on(uns8 proc_id) {
  return !mab_live(proc_id, PREF_MAB_BINGO_ON) || mab_state[proc_id].bg.cur == 1;
}

Flag pref_mab_tmpdest_live(uns8 proc_id) {
  return mab_live(proc_id, PREF_MAB_TMPDEST_ON);
}

Flag pref_mab_tmp_l1(uns8 proc_id) {
  return mab_live(proc_id, PREF_MAB_TMPDEST_ON) && mab_state[proc_id].td.cur == 1;
}
