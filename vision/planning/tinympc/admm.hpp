#pragma once

#include "types.hpp"
#include <cmath>

enum TinyResult { TINY_OK = 0, TINY_LIMIT = 1, TINY_INVALID = 2, TINY_NUMERIC = 3 };

inline bool valid_budget(double pri, double dual, int iterations, int interval) {
    return std::isfinite(pri) && pri > 0 && std::isfinite(dual) && dual > 0 &&
           interval > 0 && iterations >= interval;
}

inline bool valid_matrix(const tinyMatrix &m, int rows, int cols) {
    return m.rows() == rows && m.cols() == cols && m.allFinite();
}

inline bool valid_bounds(const tinyMatrix &lo, const tinyMatrix &hi, int rows, int cols) {
    return valid_matrix(lo, rows, cols) && valid_matrix(hi, rows, cols) && (lo.array() <= hi.array()).all();
}

inline int invalidate_solution(TinySolver *s, int result) {
    s->solution->solved = 0;
    s->solution->iter = result == TINY_OK ? 0 : s->work->iter;
    s->solution->x.resize(0, 0);
    s->solution->u.resize(0, 0);
    s->work->status = 11; // TINY_UNSOLVED
    return result;
}

#ifdef __cplusplus
extern "C" {
#endif

int solve(TinySolver *solver);

void update_primal(TinySolver *solver);
void backward_pass_grad(TinySolver *solver);
void forward_pass(TinySolver *solver);
void update_slack(TinySolver *solver);
void update_dual(TinySolver *solver);
void update_linear_cost(TinySolver *solver);
bool termination_condition(TinySolver *solver);

/**
 * Project a vector s onto the second order cone defined by mu
 * @param s, mu
 * @return projection onto cone if s is outside cone. Return s if s is inside cone.
*/
tinyVector project_soc(tinyVector s, float mu);

/**
 * Project a vector z onto a hyperplane defined by a^T z = b
 * Implements equation (21): ΠH(z) = z - (⟨z, a⟩ − b)/||a||² * a
 * @param z Vector to project
 * @param a Normal vector of the hyperplane
 * @param b Offset of the hyperplane
 * @return Projection of z onto the hyperplane
 */
tinyVector project_hyperplane(const tinyVector& z, const tinyVector& a, tinytype b);
#ifdef __cplusplus
}
#endif
