/* CSE220 Lab 4 Part B: MLC bandit controller parameters */
#ifndef __PREF_MAB_PARAM_H__
#define __PREF_MAB_PARAM_H__

#include "globals/global_types.h"

#define DEF_PARAM(name, variable, type, func, def, const) extern const type variable;
#include "pref_mab.param.def"
#undef DEF_PARAM

#endif
