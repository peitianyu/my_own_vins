#ifndef __VINS_MODULE_OPTIMIZER_OPTIMIZER_H__
#define __VINS_MODULE_OPTIMIZER_OPTIMIZER_H__

// 轻量非线性最小二乘（Levenberg-Marquardt，稠密 LDLT，纯 Eigen 实现，不依赖 Ceres）
//   - 变量块：任意类型 + 切线维度 + boxPlus 更新函数（类型擦除，指针指向用户内存）
//   - 残差块：virtual evaluate() 输出残差 r 与对每个变量切线的雅可比 J
//   - 鲁棒核：Huber（可选，按残差向量范数）
//   - 求解：H = Σ w JᵀJ, g = Σ w Jᵀr；(H + λ·diag(H)) δ = -g，接受/拒绝步 + λ 调整
//
// 约定：
//   J 的列对应变量的切线增量 delta（残差 r(x ⊞ delta) ≈ r + J·delta）
//   r 的维数由 ResidualBlock::numResiduals() 决定

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <eigen3/Eigen/Dense>

namespace vins {

class ResidualBlock {
  public:
    virtual ~ResidualBlock() = default;
    virtual int numResiduals() const = 0;
    // params: 与 addResidualBlock 注册顺序一致的变量原始指针
    // residuals: 输出残差 (numResiduals)
    // jacobians: 输出各变量雅可比 (numResiduals x dim_i)，可为空（只算残差）
    virtual bool evaluate(const std::vector<const void *> &params,
                          Eigen::VectorXd &residuals,
                          std::vector<Eigen::MatrixXd> &jacobians) const = 0;
};

class Optimizer {
  public:
    struct Summary {
        int iterations = 0;
        double initial_cost = 0.0;
        double final_cost = 0.0;
        bool converged = false;
        double t_eval_ms = 0.0;    // 残差/雅可比评估累计耗时
        double t_linear_ms = 0.0;  // 正规方程求解（LDLT）累计耗时
    };

    // 注册变量：ptr 指向变量对象（地址在 solve 期间需保持稳定）
    template <typename T>
    int addVariable(T *var, int dim, std::function<void(T *, const Eigen::VectorXd &)> plus_fn)
    {
        VarEntry e;
        e.ptr = static_cast<const void *>(var);
        e.dim = dim;
        auto saved = std::make_shared<T>();  // 备份缓冲
        e.plus = [var, plus_fn](const Eigen::VectorXd &d) { plus_fn(var, d); };
        e.backup = [var, saved]() { *saved = *var; };
        e.restore = [var, saved]() { *var = *saved; };
        m_vars.push_back(std::move(e));
        return static_cast<int>(m_vars.size()) - 1;
    }

    // 添加残差块（不接管所有权）；huber_delta <= 0 表示不用鲁棒核
    void addResidualBlock(ResidualBlock *block, const std::vector<int> &var_ids, double huber_delta = 0.0);

    // 直接以二次型贡献正规方程的 prior 块（VINS-VINS 风格，避免 20x20 块 J^T J 组装）：
    //   cost += 0.5 dx^T H dx + g^T dx + c，dx 按 var_ids 顺序拼接各变量切空间差（由 dx_func 给出）
    void addQuadraticPrior(const std::vector<int> &var_ids,
                           const Eigen::MatrixXd &H,
                           const Eigen::VectorXd &g,
                           double c,
                           std::function<Eigen::VectorXd()> dx_func);

    // 固定某个变量（不参与优化，但残差块仍能看到它）
    void fixVariable(int id);

    // 标记可消元的标量变量（须为 1 维且连续注册在末尾）：求解时 Schur 消元，减小线性求解规模
    void markEliminable(int id);

    // 在变量切空间内固定一个子空间：U 为 dim x dim 正交矩阵，前 nfix 列张成被固定方向，
    // 其余列为可自由优化方向（例如位姿只固定平移 3 + 偏航 1，允许 roll/pitch 调整）
    void setFixedSubspace(int id, const Eigen::MatrixXd &U, int nfix);

    // 最近一次 solve 结束时的正规方程（未阻尼、当前线性化状态）；无解时返回 false
    bool getLastNormalEquations(Eigen::MatrixXd &H, Eigen::VectorXd &g, double &cost) const;

    // 直接在当前状态线性化（不迭代求解），导出正规方程 H/g/cost
    bool linearize(Eigen::MatrixXd &H, Eigen::VectorXd &g, double &cost);

    // 变量在总切线向量中的偏移/维度（solve/linearize 之后有效）
    int variableOffset(int id) const;
    int variableDim(int id) const;

    Summary solve(int max_iterations = 10, double lambda_init = 1e-3);

    void setVerbose(bool v) { m_verbose = v; }
    int numVariables() const { return static_cast<int>(m_vars.size()); }
    int totalDimension() const;

  private:
    struct VarEntry {
        const void *ptr = nullptr;
        int dim = 0;
        int offset = 0;
        bool fixed = false;
        bool eliminable = false;
        Eigen::MatrixXd sub_basis;  // 非空时：切空间基变换（前 nfix 列固定，其余自由）
        int sub_nfix = 0;
        std::function<void(const Eigen::VectorXd &)> plus;
        std::function<void()> backup;
        std::function<void()> restore;
    };
    struct QuadBlock {
        std::vector<int> var_ids;
        Eigen::MatrixXd H;
        Eigen::VectorXd g;
        double c = 0.0;
        std::function<Eigen::VectorXd()> dx_func;
    };
    struct BlockEntry {
        ResidualBlock *block = nullptr;
        std::vector<int> var_ids;
        std::vector<const void *> params;  // 变量指针缓存（注册后地址不变，省每轮分配）
        double huber = 0.0;
        // 评估缓冲区：跨迭代/多次 evalAll 复用，避免重复分配
        mutable Eigen::VectorXd r_buf;
        mutable std::vector<Eigen::MatrixXd> jac_buf;
    };

    // 计算总代价；若 H/g 非空则同时组装正规方程
    void evalAll(double &cost, Eigen::MatrixXd *H, Eigen::VectorXd *g);

    std::vector<VarEntry> m_vars;
    std::vector<BlockEntry> m_blocks;
    std::vector<QuadBlock> m_quad_blocks;
    bool m_verbose = false;
    // solve 结束时的正规方程缓存
    bool m_has_last = false;
    Eigen::MatrixXd m_last_H;
    Eigen::VectorXd m_last_g;
    double m_last_cost = 0.0;

    int findEliminableTailOffset() const;
};

// 中心差分数值雅可比（用于验证解析雅可比 / 临时给复杂因子用）
// 用法：f(residual) 计算残差；plus(delta)/restore 对变量做切线扰动/恢复
template <typename ResidualFn, typename PlusFn, typename RestoreFn>
Eigen::MatrixXd numericJacobian(ResidualFn &&f, int res_dim, int var_dim,
                                PlusFn &&plus, RestoreFn &&restore, double eps = 1e-6)
{
    Eigen::MatrixXd J(res_dim, var_dim);
    Eigen::VectorXd rp;
    Eigen::VectorXd rm;
    for (int k = 0; k < var_dim; ++k)
    {
        Eigen::VectorXd d = Eigen::VectorXd::Zero(var_dim);
        d(k) = eps;
        plus(d);
        f(rp);
        restore();
        d(k) = -eps;
        plus(d);
        f(rm);
        restore();
        J.col(k) = (rp - rm) / (2.0 * eps);
    }
    return J;
}

}  // namespace vins

#endif  // __VINS_MODULE_OPTIMIZER_OPTIMIZER_H__
