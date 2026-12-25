#pragma once
#include "tiny_api.hpp"

// Two states, one input, fixed rho. Only solution is public, never work->x or work->u.
// State bounds are checked, not optimized: a violation returns no solution.
int tiny_solve_box(TinySolver *s, double &kkt);
