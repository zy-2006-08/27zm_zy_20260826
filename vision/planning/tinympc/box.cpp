#include "box.hpp"
#include <algorithm>
#include <limits>
#include <vector>

int tiny_solve_box(TinySolver *s, double &kkt) {
    using Vec = Eigen::Vector2d;
    using Mat = Eigen::Matrix2d;
    kkt = std::numeric_limits<double>::infinity();
    if (!s || !s->work || !s->settings || !s->solution || !s->cache) return TINY_INVALID;
    auto &w = *s->work;
    const auto &opt = *s->settings;
    w.iter = 0;
    invalidate_solution(s, TINY_INVALID);
    const int n = w.N-1;
    const double rho = s->cache->rho;
    if (w.nx!=2 || w.nu!=1 || n<1 || w.rejected_inputs || !opt.en_input_bound ||
        opt.adaptive_rho || opt.en_state_soc || opt.en_input_soc || opt.en_input_linear || opt.en_state_linear ||
        !valid_budget(opt.abs_pri_tol, opt.abs_dua_tol, opt.max_iter, opt.check_termination) ||
        !std::isfinite(rho) || rho<=0 || !valid_matrix(s->cache->Pinf,2,2) ||
        !valid_matrix(w.Adyn,2,2) || !valid_matrix(w.Bdyn,2,1) || !valid_matrix(w.fdyn,2,1) ||
        !valid_matrix(w.Q,2,1) || w.Q.minCoeff()<0 || !valid_matrix(w.R,1,1) || w.R[0]<=0 ||
        !valid_matrix(w.Xref,2,n+1) || !valid_matrix(w.Uref,1,n) || !w.x.col(0).allFinite() ||
        !valid_bounds(w.u_min,w.u_max,1,n) ||
        (opt.en_state_bound && !valid_bounds(w.x_min,w.x_max,2,n+1))) return TINY_INVALID;

    const Mat A=w.Adyn, Q=w.Q.asDiagonal();
    const Vec B=w.Bdyn, f=w.fdyn;
    const double R=w.R[0];
    // Preserve this library's effective terminal quadratic and linear terms separately.
    const Mat P=s->cache->Pinf;
    const Mat terminal=(P+P.transpose())*.5-rho*Mat::Identity();
    const Vec linear=-P.transpose()*w.Xref.col(n);
    if (!terminal.allFinite() || terminal.llt().info()!=Eigen::Success || !linear.allFinite()) return TINY_NUMERIC;
    const auto lo=w.u_min.row(0), hi=w.u_max.row(0);
    Eigen::RowVectorXd u=lo.cwiseMax(0.).cwiseMin(hi), trial(n), offset(n);
    Eigen::Matrix<double,2,Eigen::Dynamic> K(2,n), x(2,n+1);
    x.col(0)=w.x.col(0);
    std::vector<int> active(n);
    for (int j=0;j<n;++j) if (lo[j]==hi[j]) active[j]=1;
    while (w.iter < opt.max_iter) {
        ++w.iter;
        // Solve the equality-constrained subproblem by a finite-horizon Riccati sweep.
        Mat H=terminal;
        Vec h=linear;
        for (int j=n-1;j>=0;--j) {
            const Vec hb=H*B, g=H*f+h, cross=A.transpose()*hb;
            const double d=R+B.dot(hb);
            if (!(d>0) || !std::isfinite(d)) return invalidate_solution(s,TINY_NUMERIC);
            if (active[j]) {
                K.col(j).setZero();
                offset[j]=u[j];
            } else {
                K.col(j)=-cross/d;
                offset[j]=(R*w.Uref(0,j)-B.dot(g))/d;
            }
            H=(Q+A.transpose()*H*A+cross*K.col(j).transpose()).eval();
            h=A.transpose()*g-Q*w.Xref.col(j)+cross*offset[j];
        }
        // First sweep seeds a feasible active set. Later sweeps pivot one bound at a time.
        double alpha=1;
        int hit=-1;
        for (int j=0;j<n;++j) {
            trial[j]=K.col(j).dot(x.col(j))+offset[j];
            if (!std::isfinite(trial[j])) return invalidate_solution(s,TINY_NUMERIC);
            if (w.iter==1 && (trial[j]<lo[j] || trial[j]>hi[j])) {
                active[j]=trial[j]<lo[j] ? -1 : 1;
                trial[j]=std::clamp(trial[j],lo[j],hi[j]);
                hit=j;
            }
            x.col(j+1)=A*x.col(j)+B*trial[j]+f;
            if (trial[j]<lo[j] || trial[j]>hi[j]) {
                const double bound=trial[j]<lo[j] ? lo[j] : hi[j];
                const double t=(bound-u[j])/(trial[j]-u[j]);
                if (t<=alpha) {alpha=t; hit=j;}
            }
        }
        if (!x.allFinite()) return invalidate_solution(s,TINY_NUMERIC);
        if (hit>=0) {
            if (w.iter==1) {u=trial; continue;}
            u=(u+alpha*(trial-u)).cwiseMax(lo).cwiseMin(hi);
            active[hit]=trial[hit]<lo[hit] ? -1 : 1;
            u[hit]=active[hit]<0 ? lo[hit] : hi[hit];
            continue;
        }
        u=trial;
        // Check stationarity using an independent adjoint sweep. Drop a wrong-sign bound.
        Vec adj=terminal*x.col(n)+linear;
        double residual=0, worst=0;
        int release=-1;
        for (int j=n-1;j>=0;--j) {
            const double grad=R*(u[j]-w.Uref(0,j))+B.dot(adj);
            if (!std::isfinite(grad)) return invalidate_solution(s,TINY_NUMERIC);
            if (lo[j]!=hi[j]) {
                const double violation=active[j] ? active[j]*grad : std::abs(grad);
                residual=std::max(residual,violation);
                if (active[j] && violation>worst) {worst=violation; release=j;}
            }
            adj=(A.transpose()*adj+Q*(x.col(j)-w.Xref.col(j))).eval();
        }
        constexpr double stationarity=1e-7;
        if (release>=0 && (worst>stationarity || worst>=opt.abs_dua_tol)) {active[release]=0; continue;}
        if (residual>stationarity || residual>=opt.abs_dua_tol || !adj.allFinite() ||
            (u.array()<lo.array()).any() || (u.array()>hi.array()).any()) return invalidate_solution(s,TINY_NUMERIC);
        if (opt.en_state_bound && ((x.array()<w.x_min.array()).any() || (x.array()>w.x_max.array()).any()))
            return invalidate_solution(s,TINY_INVALID);
        for (int j=0;j<n;++j) {
            const Vec error=x.col(j+1)-(A*x.col(j)+B*u[j]+f);
            if (!error.allFinite() || error.cwiseAbs().maxCoeff()>=opt.abs_pri_tol)
                return invalidate_solution(s,TINY_NUMERIC);
        }
        s->solution->x=x;
        s->solution->u=u;
        s->solution->iter=w.iter;
        s->solution->solved=1;
        w.status=1;
        kkt=residual;
        return TINY_OK;
    }
    return invalidate_solution(s,TINY_LIMIT);
}
