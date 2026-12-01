/* CSE220 Lab 4 Part B: Pythia-style MLC prefetcher parameters */
#ifndef __PREF_PYTHIA_PARAM_H__
#define __PREF_PYTHIA_PARAM_H__

#include "globals/global_types.h"

#define DEF_PARAM(name, variable, type, func, def, const) extern const type variable;
#include "pref_pythia.param.def"
#undef DEF_PARAM

#endif
