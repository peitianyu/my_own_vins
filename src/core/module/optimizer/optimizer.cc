#include "module/optimizer/optimizer.h"

#include <cmath>
#include <chrono>
#include <iostream>

namespace vins {

int Optimizer::totalDimension() const
{
    int n = 0;
    for (const auto &v : m_vars)
    {
        n += v.dim;
    }
    return n;
}

void Optimizer::addResidualBlock(ResidualBlock *block, const std::vector<int> &var_ids, double huber_delta)
{
    BlockEntry e;
    e.block = block;
    e.var_ids = var_ids;
    e.params.reserve(var_ids.size());
    for (int id : var_ids)
    {
        e.params.push_back(m_vars[id].ptr);
    }
    e.huber = huber_delta;
    m_blocks.push_back(std::move(e));
}

void Optimizer::addQuadraticPrior(const std::vector<int> &var_ids,
                                  const Eigen::MatrixXd &H,
                                  const Eigen::VectorXd &g,
                                  double c,
                                  std::function<Eigen::VectorXd()> dx_func)
{
    QuadBlock qb;
    qb.var_ids = var_ids;
    qb.H = H;
    qb.g = g;
    qb.c = c;
    qb.dx_func = std::move(dx_func);
    m_quad_blocks.push_back(std::move(qb));
}

void Optimizer::fixVariable(int id)
{
    if (id >= 0 && id < static_cast<int>(m_vars.size()))
    {
        m_vars[id].fixed = true;
    }
}

void Optimizer::setFixedSubspace(int id, const Eigen::MatrixXd &U, int nfix)
{
    if (id < 0 || id >= static_cast<int>(m_vars.size())) return;
    VarEntry &v = m_vars[id];
    if (U.rows() != v.dim || U.cols() != v.dim) return;
    v.sub_basis = U;
    v.sub_nfix = nfix;
}

void Optimizer::markEliminable(int id)
{
    if (id >= 0 && id < static_cast<int>(m_vars.size()))
    {
        m_vars[id].eliminable = true;
    }
}

int Optimizer::variableOffset(int id) const
{
    if (id < 0 || id >= static_cast<int>(m_vars.size())) return -1;
    return m_vars[id].offset;
}

int Optimizer::variableDim(int id) const
{
    if (id < 0 || id >= static_cast<int>(m_vars.size())) return 0;
    return m_vars[id].dim;
}

bool Optimizer::linearize(Eigen::MatrixXd &H, Eigen::VectorXd &g, double &cost)
{
    if (m_vars.empty() || m_blocks.empty())
    {
        return false;
    }
    int offset = 0;
    for (auto &v : m_vars)
    {
        v.offset = offset;
        offset += v.dim;
    }
    const int n = offset;
    if (n == 0)
    {
        return false;
    }
    H.resize(n, n);
    g.resize(n);
    evalAll(cost, &H, &g);
    m_last_H = H;
    m_last_g = g;
    m_last_cost = cost;
    m_has_last = true;
    return true;
}

bool Optimizer::getLastNormalEquations(Eigen::MatrixXd &H, Eigen::VectorXd &g, double &cost) const
{
    if (!m_has_last) return false;
    H = m_last_H;
    g = m_last_g;
    cost = m_last_cost;
    return true;
}

int Optimizer::findEliminableTailOffset() const
{
    // 找出「从某个变量开始到末尾都是 eliminable 且 dim==1」的起始 offset
    int start = -1;
    for (int i = static_cast<int>(m_vars.size()) - 1; i >= 0; --i)
    {
        const auto &v = m_vars[i];
        if (v.eliminable && v.dim == 1)
        {
            start = v.offset;
        }
        else
        {
            break;
        }
    }
    return start;
}

void Optimizer::evalAll(double &cost, Eigen::MatrixXd *H, Eigen::VectorXd *g)
{
    const int n = totalDimension();
    cost = 0.0;
    if (H)
    {
        H->setZero(n, n);
    }
    if (g)
    {
        g->setZero(n);
    }

    const bool want_jac = (H != nullptr && g != nullptr);
    const int nb = static_cast<int>(m_blocks.size());

    // 阶段 1：并行评估各因子残差/雅可比（每块写自己的复用缓冲，互不干扰）
    std::vector<unsigned char> eval_ok(static_cast<size_t>(nb), 0);
    for (int bi = 0; bi < nb; ++bi)
    {
        BlockEntry &be = m_blocks[bi];
        if (be.params.size() == be.var_ids.size() &&
            be.block->evaluate(be.params, be.r_buf, be.jac_buf))
        {
            eval_ok[bi] = 1;
        }
    }

    // 阶段 2：串行按原顺序累加代价与正规方程（保证浮点结果确定）
    for (int bi = 0; bi < nb; ++bi)
    {
        if (!eval_ok[bi])
        {
            continue;  // 当前状态不可投影 / 无效，跳过该块
        }
        const BlockEntry &be = m_blocks[bi];
        const Eigen::VectorXd &r = be.r_buf;
        const std::vector<Eigen::MatrixXd> &jacs = be.jac_buf;

        const double s = r.norm();
        double weight = 1.0;
        if (be.huber > 0.0 && s > be.huber)
        {
            weight = be.huber / s;
            cost += be.huber * (s - 0.5 * be.huber);
        }
        else
        {
            cost += 0.5 * s * s;
        }

        if (!want_jac)
        {
            continue;
        }
        if (jacs.size() != be.var_ids.size())
        {
            continue;
        }

        // g += w * J_a^T r
        const size_t nv = be.var_ids.size();
        for (size_t a = 0; a < nv; ++a)
        {
            const VarEntry &va = m_vars[be.var_ids[a]];
            const Eigen::MatrixXd &Ja = jacs[a];
            if (Ja.rows() != r.size() || Ja.cols() != va.dim) continue;
            g->segment(va.offset, va.dim).noalias() += weight * (Ja.transpose() * r);
        }
        // H += w * J_a^T J_b（只算上三角，另一半直接复用转置，避免重复矩阵乘；
        // 同 offset 重复变量直接累加）
        Eigen::MatrixXd tmp;
        for (size_t a = 0; a < nv; ++a)
        {
            const VarEntry &va = m_vars[be.var_ids[a]];
            const Eigen::MatrixXd &Ja = jacs[a];
            if (Ja.rows() != r.size() || Ja.cols() != va.dim) continue;
            for (size_t b = 0; b < nv; ++b)
            {
                const VarEntry &vb = m_vars[be.var_ids[b]];
                const Eigen::MatrixXd &Jb = jacs[b];
                if (Jb.rows() != r.size() || Jb.cols() != vb.dim) continue;
                if (va.offset > vb.offset) continue;
                tmp.noalias() = weight * (Ja.transpose() * Jb);
                H->block(va.offset, vb.offset, va.dim, vb.dim).noalias() += tmp;
                if (a != b && va.offset != vb.offset)
                {
                    H->block(vb.offset, va.offset, vb.dim, va.dim).noalias() += tmp.transpose();
                }
            }
        }
    }

    // 二次型 prior 块：cost += 0.5 dx^T H dx + g^T dx + c，并直接累加正规方程
    for (const auto &qb : m_quad_blocks)
    {
        if (!qb.dx_func || qb.H.rows() == 0) continue;
        const Eigen::VectorXd dx = qb.dx_func();
        if (dx.size() != qb.H.rows()) continue;
        const Eigen::VectorXd Hdx = qb.H * dx;
        cost += 0.5 * dx.dot(Hdx) + qb.g.dot(dx) + qb.c;
        if (!want_jac) continue;
        const Eigen::VectorXd grad = Hdx + qb.g;
        int row_off = 0;
        for (size_t a = 0; a < qb.var_ids.size(); ++a)
        {
            const VarEntry &va = m_vars[qb.var_ids[a]];
            g->segment(va.offset, va.dim) += grad.segment(row_off, va.dim);
            int col_off = 0;
            for (size_t b = 0; b < qb.var_ids.size(); ++b)
            {
                const VarEntry &vb = m_vars[qb.var_ids[b]];
                H->block(va.offset, vb.offset, va.dim, vb.dim) +=
                    qb.H.block(row_off, col_off, va.dim, vb.dim);
                col_off += vb.dim;
            }
            row_off += va.dim;
        }
    }
}

Optimizer::Summary Optimizer::solve(int max_iterations, double lambda_init)
{
    Summary summary;
    if (m_vars.empty() || m_blocks.empty())
    {
        return summary;
    }

    // 计算各变量在总切线向量中的偏移
    int offset = 0;
    for (auto &v : m_vars)
    {
        v.offset = offset;
        offset += v.dim;
    }
    const int n = offset;
    if (n == 0)
    {
        return summary;
    }

    auto now_t = []() { return std::chrono::steady_clock::now(); };
    auto ms_t = [](std::chrono::steady_clock::time_point a, std::chrono::steady_clock::time_point b) {
        return std::chrono::duration<double, std::milli>(b - a).count();
    };

    Eigen::MatrixXd H;
    Eigen::VectorXd g;
    double cost = 0.0;
    {
        const auto te0 = now_t();
        evalAll(cost, &H, &g);
        summary.t_eval_ms += ms_t(te0, now_t());
    }
    summary.initial_cost = cost;
    double lambda = lambda_init;

    for (int iter = 0; iter < max_iterations; ++iter)
    {
        summary.iterations = iter + 1;

        // 阻尼正规方程 (H + λ·diag(H)) δ = -g
        Eigen::MatrixXd A = H;
        Eigen::VectorXd g_step = g;
        for (int i = 0; i < n; ++i)
        {
            A(i, i) += lambda * std::max(H(i, i), 1e-6);
        }
        // 子空间约束变量：A <- U^T A U（行、列），g <- U^T g（在 U 基下前 nfix 维固定）
        for (const auto &v : m_vars)
        {
            if (v.sub_basis.size() == 0) continue;
            const int o = v.offset, d = v.dim;
            const Eigen::MatrixXd Ar = v.sub_basis.transpose() * A.block(o, 0, d, n);
            A.block(o, 0, d, n) = Ar;
            const Eigen::MatrixXd Ac = A.block(0, o, n, d) * v.sub_basis;
            A.block(0, o, n, d) = Ac;
            g_step.segment(o, d) = v.sub_basis.transpose() * g_step.segment(o, d);
        }
        // 固定变量 / 固定子空间方向的切线段：行/列清零、对角置 1、梯度置 0（步长恒为 0）
        for (const auto &v : m_vars)
        {
            int n_zero = 0;
            if (v.fixed)
            {
                n_zero = v.dim;
            }
            else if (v.sub_nfix > 0)
            {
                n_zero = v.sub_nfix;
            }
            for (int i = v.offset; i < v.offset + n_zero; ++i)
            {
                A.row(i).setZero();
                A.col(i).setZero();
                A(i, i) = 1.0;
                g_step(i) = 0.0;
            }
        }
        const auto tl0 = now_t();
        Eigen::VectorXd delta;
        bool solve_ok = true;
        const int schur_nk = findEliminableTailOffset();
        if (schur_nk > 0 && schur_nk < n)
        {
            // Schur 消元：尾部为 1 维标量变量（特征逆深度）
            const int ne = n - schur_nk;
            const Eigen::MatrixXd A_kk = A.topLeftCorner(schur_nk, schur_nk);
            const Eigen::MatrixXd A_ke = A.block(0, schur_nk, schur_nk, ne);
            const Eigen::VectorXd A_ee = A.diagonal().segment(schur_nk, ne);
            Eigen::VectorXd inv(ne);
            for (int i = 0; i < ne; ++i) inv(i) = 1.0 / std::max(A_ee(i), 1e-12);
            const Eigen::MatrixXd A_red = A_kk - A_ke * inv.asDiagonal() * A_ke.transpose();
            const Eigen::VectorXd g_red = g_step.head(schur_nk) - A_ke * (inv.cwiseProduct(g_step.segment(schur_nk, ne)));
            Eigen::LDLT<Eigen::MatrixXd> ldlt_red(A_red);
            if (ldlt_red.info() == Eigen::Success)
            {
                const Eigen::VectorXd dk = ldlt_red.solve(-g_red);
                if (ldlt_red.info() == Eigen::Success && dk.allFinite())
                {
                    const Eigen::VectorXd de = -inv.cwiseProduct(
                        g_step.segment(schur_nk, ne) + A_ke.transpose() * dk);
                    delta.resize(n);
                    delta.head(schur_nk) = dk;
                    delta.tail(ne) = de;
                }
                else
                {
                    solve_ok = false;
                }
            }
            else
            {
                solve_ok = false;
            }
        }
        else
        {
            Eigen::LDLT<Eigen::MatrixXd> ldlt(A);
            if (ldlt.info() == Eigen::Success)
            {
                delta = ldlt.solve(-g_step);
                solve_ok = (ldlt.info() == Eigen::Success && delta.allFinite());
            }
            else
            {
                solve_ok = false;
            }
        }
        summary.t_linear_ms += ms_t(tl0, now_t());
        if (!solve_ok || !delta.allFinite())
        {
            lambda *= 10.0;
            if (lambda > 1e12) break;
            continue;
        }

        // 子空间约束变量：把 U 基下的增量变回原切空间
        for (const auto &v : m_vars)
        {
            if (v.sub_basis.size() == 0) continue;
            const int o = v.offset, d = v.dim;
            delta.segment(o, d) = v.sub_basis * delta.segment(o, d);
        }

        // 备份 -> 施加增量 -> 评估新代价（同时得到 H2/g2，接受时直接复用，省一次全量评估）
        for (auto &v : m_vars) v.backup();
        for (const auto &v : m_vars)
        {
            v.plus(delta.segment(v.offset, v.dim));
        }

        double new_cost = 0.0;
        Eigen::MatrixXd H2;
        Eigen::VectorXd g2;
        {
            const auto te0 = now_t();
            evalAll(new_cost, &H2, &g2);
            summary.t_eval_ms += ms_t(te0, now_t());
        }

        if (new_cost < cost)
        {
            const double rel = (cost - new_cost) / std::max(cost, 1e-12);
            if (m_verbose)
            {
                std::cout << "[Optimizer] iter " << (iter + 1) << " cost " << cost << " -> " << new_cost
                          << " lambda " << lambda << " |delta| " << delta.norm() << std::endl;
            }
            cost = new_cost;
            H.swap(H2);
            g.swap(g2);
            lambda = std::max(lambda * 0.1, 1e-7);
            if (delta.norm() < 1e-8 || rel < 1e-9)
            {
                summary.converged = true;
                break;
            }
        }
        else
        {
            for (auto &v : m_vars) v.restore();
            lambda *= 10.0;
            if (m_verbose)
            {
                std::cout << "[Optimizer] iter " << (iter + 1) << " reject, lambda -> " << lambda << std::endl;
            }
            if (lambda > 1e12)
            {
                break;
            }
        }
    }

    summary.final_cost = cost;
    m_last_H = H;
    m_last_g = g;
    m_last_cost = cost;
    m_has_last = true;
    return summary;
}

}  // namespace vins
