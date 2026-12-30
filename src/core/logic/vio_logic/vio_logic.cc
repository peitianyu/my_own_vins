#include "logic/vio_logic/vio_logic.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <cstdlib>
#include <chrono>

#include "module/estimator/factor/imu_factor.h"
#include "module/estimator/factor/inverse_depth_factor.h"
#include "module/estimator/factor/prior_factor.h"
#include "module/geometry/pnp.h"
#include "module/optimizer/optimizer.h"

namespace vins {
namespace {

void PosePlus(Pose3D *p, const Eigen::VectorXd &d)
{
    Eigen::Matrix<double, 6, 1> dd = d;
    *p = p->boxPlus(dd);
}

void SpeedBiasPlus(SpeedBias *sb, const Eigen::VectorXd &d)
{
    Eigen::Matrix<double, 9, 1> dd = d;
    sb->boxPlus(dd);
}

void DoublePlus(double *v, const Eigen::VectorXd &d)
{
    *v += d(0);
}

}  // namespace

VioLogic::VioLogic() = default;
VioLogic::~VioLogic() = default;

bool VioLogic::Init(const VioConfig &cfg)
{
    m_cfg = cfg;
    if (m_cfg.m_cam0 == nullptr)
    {
        return false;
    }
    if (m_cfg.m_window_size <= 0 || m_cfg.m_window_size + 1 > MAX_WINDOW)
    {
        return false;
    }
    if (m_cfg.m_init_frames < 2)
    {
        m_cfg.m_init_frames = 2;
    }
    if (m_cfg.m_init_frames > m_cfg.m_window_size + 1)
    {
        m_cfg.m_init_frames = m_cfg.m_window_size + 1;
    }

    // 重置状态
    m_fm.reset();
    m_prior.reset();
    m_imu_buf.clear();
    m_last_acc.setZero();
    m_last_gyr.setZero();
    m_has_frame = false;
    m_initialized = false;
    m_fc = -1;
    m_prev_frame_t = -1.0;
    for (int i = 0; i <= MAX_WINDOW; ++i)
    {
        m_pose[i] = Pose3D();
        m_sb[i] = SpeedBias();
        m_time[i] = 0.0;
    }
    for (int i = 0; i < MAX_WINDOW; ++i)
    {
        m_preint[i].reset();
    }

    if (m_cfg.m_cam1 != nullptr)
    {
        m_tracker.reset(new FeatureTracker(m_cfg.m_cam0.get(), m_cfg.m_cam1.get(), m_cfg.m_tracker_cfg));
    }
    else
    {
        m_tracker.reset(new FeatureTracker(m_cfg.m_cam0.get(), m_cfg.m_tracker_cfg));
    }
    return true;
}

void VioLogic::FeedImu(double t, const Vec3 &acc, const Vec3 &gyr)
{
    ImuSample s(t, gyr, acc);
    m_imu_buf.push_back(s);
    // 上限保护：长时间没有图像时不要无限增长（保留最近 5000 条）
    while (m_imu_buf.size() > 5000)
    {
        m_imu_buf.pop_front();
    }
}

std::unique_ptr<ImuPreintegration> VioLogic::BuildPreint(double t_prev, double t_cur)
{
    // 取出 (t_prev, t_cur] 内的样本；保留一条 > t_cur 的样本作为右端点
    std::vector<ImuSample> seg;
    while (!m_imu_buf.empty() && m_imu_buf.front().m_time_stamp <= t_cur)
    {
        seg.push_back(m_imu_buf.front());
        m_imu_buf.pop_front();
    }
    // 起始 acc/gyr：上一区间遗留的边界样本（若无则用本区间第一个 / 零）
    Vec3 acc0 = m_last_acc;
    Vec3 gyr0 = m_last_gyr;
    if (seg.empty() && !m_imu_buf.empty())
    {
        acc0 = m_imu_buf.front().m_acc;
        gyr0 = m_imu_buf.front().m_gyro;
    }
    else if (seg.empty())
    {
        return nullptr;
    }

    std::unique_ptr<ImuPreintegration> pre(
        new ImuPreintegration(acc0, gyr0, SpeedBias().m_ba, SpeedBias().m_bg, m_cfg.m_noise));

    double t_last = t_prev;
    for (const auto &s : seg)
    {
        const double dt = s.m_time_stamp - t_last;
        if (dt > 0.0)
        {
            pre->pushBack(dt, s.m_acc, s.m_gyro);
        }
        t_last = s.m_time_stamp;
        m_last_acc = s.m_acc;
        m_last_gyr = s.m_gyro;
    }
    // 尾部：用下一条（> t_cur）样本作右端点，dt = t_cur - t_last
    if (!m_imu_buf.empty())
    {
        const ImuSample &nxt = m_imu_buf.front();
        const double dt = t_cur - t_last;
        if (dt > 0.0)
        {
            pre->pushBack(dt, nxt.m_acc, nxt.m_gyro);
        }
        m_last_acc = nxt.m_acc;
        m_last_gyr = nxt.m_gyro;
    }
    else if (seg.size() >= 1)
    {
        // 没有未来样本：用最后一个样本补齐到 t_cur
        const ImuSample &last = seg.back();
        const double dt = t_cur - t_last;
        if (dt > 0.0)
        {
            pre->pushBack(dt, last.m_acc, last.m_gyro);
        }
    }
    return pre;
}

void VioLogic::InitFirstFrame(double t, const FrameFeatures &feats)
{
    // 用 t 之前的 IMU 加速度均值做重力对齐（初始姿态）
    Vec3 avg = Vec3::Zero();
    int n = 0;
    while (!m_imu_buf.empty() && m_imu_buf.front().m_time_stamp <= t)
    {
        avg += m_imu_buf.front().m_acc;
        m_last_acc = m_imu_buf.front().m_acc;
        m_last_gyr = m_imu_buf.front().m_gyro;
        ++n;
        m_imu_buf.pop_front();
    }
    if (n > 0)
    {
        avg /= static_cast<double>(n);
        m_pose[0] = Pose3D(gravityToRotation(avg), Point3D(Vec3::Zero()));
    }
    else
    {
        m_pose[0] = Pose3D();
    }
    m_sb[0] = SpeedBias();
    m_time[0] = t;
    m_fc = 0;
    m_fm.reset();
    m_fm.addFrameFeatures(0, feats);
    m_fm.triangulate(1, m_pose, m_cfg.m_T_b_c0, m_cfg.m_T_b_c1);
    m_fm.prune(2);
}

bool VioLogic::InitFramePoseByPnp(int idx, int num_slots)
{
    std::vector<Point3D> pts3d;
    std::vector<Vec2> obs2d;
    pts3d.reserve(150);
    obs2d.reserve(150);
    for (const auto &kv : m_fm.tracks())
    {
        const FeatureTrack &tr = kv.second;
        if (tr.m_inv_depth <= 0.0) continue;
        const int k = idx - tr.m_start_frame;
        if (k < 0 || k >= static_cast<int>(tr.m_obs.size())) continue;
        if (tr.m_start_frame < 0 || tr.m_start_frame >= num_slots) continue;

        const Vec3 host_h(tr.m_obs[0].m_norm.x(), tr.m_obs[0].m_norm.y(), 1.0);
        const Vec3 P_cam = host_h / tr.m_inv_depth;
        const Vec3 P_b = m_cfg.m_T_b_c0.R() * P_cam + m_cfg.m_T_b_c0.t();
        const Pose3D &T_start = m_pose[tr.m_start_frame];
        const Vec3 P_w = T_start.R() * P_b + T_start.t();
        pts3d.emplace_back(P_w);
        obs2d.push_back(tr.m_obs[k].m_norm);
    }
    if (pts3d.size() < 6)
    {
        return false;
    }
    // 初值：当前槽位（已置为上一帧位姿）
    Pose3D T_w_c0 = m_pose[idx] * m_cfg.m_T_b_c0;
    if (!solvePoseByPnp(pts3d, obs2d, T_w_c0, 1e-2, nullptr))
    {
        return false;
    }
    m_pose[idx] = T_w_c0 * m_cfg.m_T_b_c0.inverse();
    return true;
}

void VioLogic::SolveGyroBiasAndRepropagate(int num_slots)
{
    Eigen::Matrix3d A = Eigen::Matrix3d::Zero();
    Eigen::Vector3d b = Eigen::Vector3d::Zero();
    for (int k = 0; k + 1 < num_slots; ++k)
    {
        if (!m_preint[k]) continue;
        const ImuPreintegration &pre = *m_preint[k];
        const Eigen::Quaterniond q_ij = m_pose[k].q().conjugate() * m_pose[k + 1].q();
        const Vec3 r = 2.0 * (pre.deltaQ().inverse() * q_ij).vec();
        const Mat3 J = pre.jacobian().block<3, 3>(ImuPreintegration::O_R, ImuPreintegration::O_BG);
        A += J.transpose() * J;
        b += J.transpose() * r;
    }
    if (std::abs(A.determinant()) > 1e-12)
    {
        const Vec3 dbg = A.ldlt().solve(b);
        if (dbg.allFinite() && dbg.norm() < 1.0)
        {
            for (int i = 0; i < num_slots; ++i)
            {
                m_sb[i].m_bg += dbg;
            }
        }
    }
    for (int k = 0; k + 1 < num_slots; ++k)
    {
        if (m_preint[k])
        {
            m_preint[k]->repropagate(m_sb[k].m_ba, m_sb[k].m_bg);
        }
    }
}

int VioLogic::RemoveOutliers(int num_slots)
{
    auto projectErr2 = [](const CameraModel *cam, const Pose3D &Twb, const Pose3D &Tbc,
                          const Vec3 &Pw, const Vec2 &obs_uv) -> double {
        const Pose3D Twc = Twb * Tbc;
        const Vec3 Pc = Twc.R().transpose() * (Pw - Twc.t());
        Vec2 uv;
        if (!cam->spaceToPlane(Pc, uv))
        {
            return 1e9;
        }
        return (uv - obs_uv).squaredNorm();
    };

    // 默认 VINS 式特征平均重投影误差剔除；VINS_OUTLIER_MODE=perobs 回单观测阈值模式
    const char *om = std::getenv("VINS_OUTLIER_MODE");
    const bool outlier_avg_mode = (om == nullptr) || (std::string(om) != "perobs");
    double outlier_avg_px = 2.5;
    if (const char *oa = std::getenv("VINS_OUTLIER_AVG_PX")) outlier_avg_px = std::atof(oa);

    int removed = 0;
    for (auto it = m_fm.tracks().begin(); it != m_fm.tracks().end();)
    {
        FeatureTrack &tr = it->second;
        bool bad = false;
        if (tr.m_inv_depth > 0.0 && tr.m_start_frame >= 0 && tr.m_start_frame < num_slots &&
            !tr.m_obs.empty())
        {
            const int i = tr.m_start_frame;
            const int nobs = std::min<int>(static_cast<int>(tr.m_obs.size()), num_slots - i);
            const Vec3 host_h(tr.m_obs[0].m_norm.x(), tr.m_obs[0].m_norm.y(), 1.0);
            const Vec3 P_b = m_cfg.m_T_b_c0.R() * (host_h / tr.m_inv_depth) + m_cfg.m_T_b_c0.t();
            const Vec3 P_w = m_pose[i].R() * P_b + m_pose[i].t();
            if (outlier_avg_mode)
            {
                // VINS 式：used_num>=4 的特征，按所有左/右观测的平均像素重投影误差 > 阈值才删除
                if (nobs >= 4)
                {
                    double err_sum = 0.0;
                    int err_cnt = 0;
                    for (int k = 0; k < nobs; ++k)
                    {
                        const int j = i + k;
                        const FeatureObs &ob = tr.m_obs[k];
                        const double e2 = projectErr2(m_cfg.m_cam0.get(), m_pose[j], m_cfg.m_T_b_c0, P_w, ob.m_uv);
                        const double e = std::sqrt(std::max(0.0, e2));
                        err_sum += e;
                        ++err_cnt;
                        if (ob.m_has_right && m_cfg.m_cam1 != nullptr)
                        {
                            const double e2r = projectErr2(m_cfg.m_cam1.get(), m_pose[j], m_cfg.m_T_b_c1, P_w, ob.m_uv_right);
                            err_sum += std::sqrt(std::max(0.0, e2r));
                            ++err_cnt;
                        }
                    }
                    const double ave = err_cnt > 0 ? err_sum / err_cnt : 0.0;
                    if (ave > outlier_avg_px) bad = true;
                }
            }
            else
            {
                for (int k = 0; k < nobs && !bad; ++k)
                {
                    const int j = i + k;
                    const FeatureObs &ob = tr.m_obs[k];
                    const double e2 = projectErr2(m_cfg.m_cam0.get(), m_pose[j], m_cfg.m_T_b_c0, P_w, ob.m_uv);
                    if (e2 > m_cfg.m_outlier_thresh_px * m_cfg.m_outlier_thresh_px)
                    {
                        bad = true;
                        break;
                    }
                    if (ob.m_has_right && m_cfg.m_cam1 != nullptr)
                    {
                        const double e2r = projectErr2(m_cfg.m_cam1.get(), m_pose[j], m_cfg.m_T_b_c1, P_w, ob.m_uv_right);
                        if (e2r > m_cfg.m_outlier_thresh_px * m_cfg.m_outlier_thresh_px)
                        {
                            bad = true;
                            break;
                        }
                    }
                }
            }
        }
        if (bad)
        {
            it = m_fm.tracks().erase(it);
            ++removed;
        }
        else
        {
            ++it;
        }
    }
    m_diagf.m_outlier_removed = removed;
    if (m_verbose && removed > 0)
    {
        std::cout << "[VioLogic] remove outliers: " << removed << std::endl;
    }
    return removed;
}

void VioLogic::BuildWindow(Optimizer &opt, int num_slots, WindowFactors &wf)
{
    const int nf = num_slots - 1;  // edge 数
    wf.m_pose_ids.assign(num_slots, -1);
    wf.m_sb_ids.assign(num_slots, -1);
    for (int i = 0; i < num_slots; ++i)
    {
        wf.m_pose_ids[i] = opt.addVariable<Pose3D>(&m_pose[i], 6, PosePlus);
        wf.m_sb_ids[i] = opt.addVariable<SpeedBias>(&m_sb[i], 9, SpeedBiasPlus);
    }

    // IMU 因子（连续存储，避免逐因子堆分配）
    const Vec3 g(0.0, 0.0, m_cfg.m_gravity);
    wf.m_imu_factors.clear();
    wf.m_sqrts.clear();
    wf.m_imu_factors.reserve(nf);
    wf.m_sqrts.reserve(nf);
    for (int k = 0; k < nf; ++k)
    {
        if (!m_preint[k]) continue;
        wf.m_sqrts.push_back(m_preint[k]->sqrtInformation());
        wf.m_imu_factors.emplace_back(m_preint[k].get(), g, wf.m_sqrts.back());
        opt.addResidualBlock(&wf.m_imu_factors.back(),
                             {wf.m_pose_ids[k], wf.m_sb_ids[k], wf.m_pose_ids[k + 1], wf.m_sb_ids[k + 1]});
    }

    // 槽位 0 规范锚定：
    //   默认：只固定 4 自由度（平移 3 + 世界偏航 1，roll/pitch 交给 IMU 重力约束），配合均衡化 Schur 先验
    //   VINS_LEGACY_PRIOR=1：旧路径，固定 6 自由度 + 未均衡 Schur + 阈值 1e-6（稳定但精度 0.79m）
    const bool subspace_gauge = (std::getenv("VINS_LEGACY_PRIOR") == nullptr);
    if (subspace_gauge)
    {
        const Mat3 R0 = m_pose[0].R();
        Eigen::Matrix<double, 4, 6> C;
        C.setZero();
        C(0, 0) = 1.0;
        C(1, 1) = 1.0;
        C(2, 2) = 1.0;
        const Vec3 yaw_axis_body = R0.transpose() * Vec3(0.0, 0.0, 1.0);
        C(3, 3) = yaw_axis_body.x();
        C(3, 4) = yaw_axis_body.y();
        C(3, 5) = yaw_axis_body.z();
        Eigen::HouseholderQR<Eigen::Matrix<double, 6, 4>> qr(C.transpose());
        const Eigen::MatrixXd U = qr.householderQ();
        opt.setFixedSubspace(wf.m_pose_ids[0], U, 4);
    }
    else
    {
        opt.fixVariable(wf.m_pose_ids[0]);
    }

    // 边缘化先验（二次型形式：直接贡献 cost/g/H，避免 20x20 块 J^T J 组装）
    // 支持槽位子集（SECOND_NEW 丢次新帧后 prior 可能不含某槽位）
    wf.m_prior_factor.reset();
    if (m_prior && m_prior->m_num_slots > 0 && m_prior->m_Hq.rows() == m_prior->totalDim())
    {
        const int np = m_prior->m_num_slots;
        const bool has_slots = (static_cast<int>(m_prior->m_slot_indices.size()) == np);
        std::vector<int> slots(np);
        bool valid = true;
        for (int k = 0; k < np; ++k)
        {
            slots[k] = has_slots ? m_prior->m_slot_indices[k] : k;
            if (slots[k] < 0 || slots[k] >= num_slots)
            {
                valid = false;
                break;
            }
        }
        if (valid)
        {
            std::vector<int> pvars;
            pvars.reserve(2 * np);
            for (int k = 0; k < np; ++k)
            {
                pvars.push_back(wf.m_pose_ids[slots[k]]);
                pvars.push_back(wf.m_sb_ids[slots[k]]);
            }
            std::shared_ptr<PriorData> prior = m_prior;
            VioLogic *self = this;
            auto dxf = [self, prior, slots]() {
                Eigen::VectorXd dx(prior->totalDim());
                for (int k = 0; k < prior->m_num_slots; ++k)
                {
                    const int s = slots[k];
                    dx.segment<6>(k * 15) = self->m_pose[s].boxMinus(prior->m_pose_ref[k]);
                    dx.segment<9>(k * 15 + 6) = self->m_sb[s].boxMinus(prior->m_sb_ref[k]);
                }
                return dx;
            };
            opt.addQuadraticPrior(pvars, prior->m_Hq, prior->m_gq, prior->m_const, std::move(dxf));
        }
    }

    // 逆深度重投影因子
    wf.m_proj_factors.clear();
    wf.m_proj_factors.reserve(4096);  // 防止扩容导致指针失效
    wf.m_rho_ids.clear();
    wf.m_rho_info.clear();
    wf.m_rho_ids.reserve(512);
    wf.m_rho_info.reserve(512);
    wf.m_added_proj = 0;
    wf.m_added_feats = 0;
    double huber = 1.0;
    if (const char *hb = std::getenv("VINS_HUBER")) huber = std::atof(hb);
    for (auto &kv : m_fm.tracks())
    {
        FeatureTrack &tr = kv.second;
        if (tr.m_inv_depth <= 0.0) continue;
        const int i = tr.m_start_frame;
        if (i < 0 || i >= num_slots) continue;
        const int nobs = std::min<int>(static_cast<int>(tr.m_obs.size()), num_slots - i);
        if (nobs <= 0) continue;
        const bool stereo_single = (nobs == 1 && tr.m_obs[0].m_has_right);
        if (nobs < m_cfg.m_min_obs_for_factor && !stereo_single) continue;

        const int rho_id = opt.addVariable<double>(&tr.m_inv_depth, 1, DoublePlus);
        opt.markEliminable(rho_id);  // 标量变量尾部 Schur 消元
        wf.m_rho_ids.push_back(rho_id);
        ++wf.m_added_feats;
        RhoVarInfo rvi;
        rvi.m_start_frame = tr.m_start_frame;
        rvi.m_feature_id = kv.first;
        wf.m_rho_info.push_back(rvi);

        const Vec3 host_h(tr.m_obs[0].m_norm.x(), tr.m_obs[0].m_norm.y(), 1.0);
        for (int k = 0; k < nobs; ++k)
        {
            const int j = i + k;
            const FeatureObs &ob = tr.m_obs[k];
            const bool has_right = (ob.m_has_right && m_cfg.m_cam1 != nullptr);
            // j == i 且无右目观测时左目残差恒为 0，跳过
            if (j == i && !has_right) continue;
            // 左目为主观测；有右目观测时合并进同一个因子（4 维残差，共用中间量）
            wf.m_proj_factors.emplace_back(m_cfg.m_cam0.get(), m_cfg.m_T_b_c0, m_cfg.m_T_b_c0,
                                           host_h, ob.m_uv, m_cfg.m_sigma_px);
            if (has_right)
            {
                wf.m_proj_factors.back().setRightObservation(m_cfg.m_cam1.get(), m_cfg.m_T_b_c1, ob.m_uv_right);
            }
            opt.addResidualBlock(&wf.m_proj_factors.back(),
                                 {wf.m_pose_ids[i], wf.m_pose_ids[j], rho_id}, huber);
            ++wf.m_added_proj;
        }
    }
}

void VioLogic::FillLinearization(Optimizer &opt, const WindowFactors &wf, int num_slots,
                                 WindowLinearization *lin)
{
    if (lin == nullptr)
    {
        return;
    }
    lin->m_pose_offsets.assign(num_slots, -1);
    lin->m_sb_offsets.assign(num_slots, -1);
    for (int i = 0; i < num_slots; ++i)
    {
        lin->m_pose_offsets[i] = opt.variableOffset(wf.m_pose_ids[i]);
        lin->m_sb_offsets[i] = opt.variableOffset(wf.m_sb_ids[i]);
    }
    lin->m_rho_vars = wf.m_rho_info;
    for (size_t k = 0; k < wf.m_rho_ids.size() && k < lin->m_rho_vars.size(); ++k)
    {
        lin->m_rho_vars[k].m_offset = opt.variableOffset(wf.m_rho_ids[k]);
    }
    double cost = 0.0;
    if (!opt.getLastNormalEquations(lin->m_H, lin->m_g, cost))
    {
        lin->m_H.resize(0, 0);
    }
}

bool VioLogic::OptimizeWindow(int num_slots, WindowLinearization *lin)
{
    if (num_slots < 2)
    {
        return false;
    }
    Optimizer opt;
    WindowFactors wf;
    BuildWindow(opt, num_slots, wf);
    if (wf.m_added_proj == 0)
    {
        return false;
    }

    opt.setVerbose(m_verbose);
    const Pose3D pose_before_solve = m_pose[num_slots - 1];
    const SpeedBias sb_before_solve = m_sb[num_slots - 1];
    const auto t_solve0 = std::chrono::steady_clock::now();
    const auto s = opt.solve(m_cfg.m_max_solver_iter, 1e-3);
    const double t_solve = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_solve0).count();
    m_diagf.m_proj_factors = wf.m_added_proj;
    m_diagf.m_feats_used = wf.m_added_feats;
    m_diagf.m_prior_rank = m_prior ? m_prior->rank() : 0;
    m_diagf.m_init_cost = s.initial_cost;
    m_diagf.m_final_cost = s.final_cost;
    m_diagf.m_opt_iter = s.iterations;
    m_diagf.m_opt_conv = s.converged ? 1 : 0;
    m_diagf.m_t_eval = s.t_eval_ms;
    m_diagf.m_t_linear = s.t_linear_ms;
    m_diagf.m_t_solve = t_solve;
    m_diagf.m_pred_err_pos = (m_pose[num_slots - 1].t() - pose_before_solve.t()).norm();
    m_diagf.m_pred_err_vel = (m_sb[num_slots - 1].m_v - sb_before_solve.m_v).norm();
    if (m_verbose)
    {
        std::cout << "[VioLogic] optimize slots=" << num_slots << " proj=" << wf.m_added_proj
                  << " feats=" << m_fm.featureCount()
                  << " prior=" << (m_prior ? m_prior->rank() : 0)
                  << " cost " << s.initial_cost << " -> " << s.final_cost
                  << " iter=" << s.iterations << " conv=" << s.converged
                  << " t_solve=" << t_solve << "ms (eval=" << s.t_eval_ms
                  << " linear=" << s.t_linear_ms << ")" << std::endl;
    }
    FillLinearization(opt, wf, num_slots, lin);
    return s.final_cost <= s.initial_cost;
}

bool VioLogic::LinearizeWindow(int num_slots, WindowLinearization *lin)
{
    if (num_slots < 2 || lin == nullptr)
    {
        return false;
    }
    Optimizer opt;
    WindowFactors wf;
    BuildWindow(opt, num_slots, wf);
    if (wf.m_added_proj == 0)
    {
        return false;
    }
    Eigen::MatrixXd H;
    Eigen::VectorXd g;
    double cost = 0.0;
    if (!opt.linearize(H, g, cost))
    {
        return false;
    }
    FillLinearization(opt, wf, num_slots, lin);
    return true;
}

void VioLogic::MarginalizeOldest(int num_slots)
{
    if (num_slots < 2)
    {
        return;
    }
    const auto tm0 = std::chrono::steady_clock::now();

    // 只边缘化“与即将丢弃的槽位 0 相关”的因子（VINS-Fusion 做法）：
    //   旧 prior（作用于 slots 0..W-1）+ edge0 IMU + start_frame==0 特征的投影因子
    // 窗口内其余 IMU/特征因子不参与本次边缘化（下一帧继续作为因子），避免整窗信息重复计入。
    Optimizer mopt;
    std::vector<int> pose_id(num_slots), sb_id(num_slots);
    for (int i = 0; i < num_slots; ++i)
    {
        pose_id[i] = mopt.addVariable<Pose3D>(&m_pose[i], 6, PosePlus);
        sb_id[i] = mopt.addVariable<SpeedBias>(&m_sb[i], 9, SpeedBiasPlus);
    }

    // 旧先验（二次型；支持槽位子集）
    if (m_prior && m_prior->m_num_slots > 0 && m_prior->m_Hq.rows() == m_prior->totalDim())
    {
        const int np = m_prior->m_num_slots;
        const bool has_slots = (static_cast<int>(m_prior->m_slot_indices.size()) == np);
        std::vector<int> slots(np);
        bool valid = true;
        for (int k = 0; k < np; ++k)
        {
            slots[k] = has_slots ? m_prior->m_slot_indices[k] : k;
            if (slots[k] < 0 || slots[k] >= num_slots)
            {
                valid = false;
                break;
            }
        }
        if (valid)
        {
            std::vector<int> pvars;
            pvars.reserve(2 * np);
            for (int k = 0; k < np; ++k)
            {
                pvars.push_back(pose_id[slots[k]]);
                pvars.push_back(sb_id[slots[k]]);
            }
            std::shared_ptr<PriorData> prior = m_prior;
            VioLogic *self = this;
            auto dxf = [self, prior, slots]() {
                Eigen::VectorXd dx(prior->totalDim());
                for (int k = 0; k < prior->m_num_slots; ++k)
                {
                    const int s = slots[k];
                    dx.segment<6>(k * 15) = self->m_pose[s].boxMinus(prior->m_pose_ref[k]);
                    dx.segment<9>(k * 15 + 6) = self->m_sb[s].boxMinus(prior->m_sb_ref[k]);
                }
                return dx;
            };
            mopt.addQuadraticPrior(pvars, prior->m_Hq, prior->m_gq, prior->m_const, std::move(dxf));
        }
    }

    // edge0 IMU（slots 0 <-> 1）
    const Vec3 g(0.0, 0.0, m_cfg.m_gravity);
    std::vector<ImuFactor> imu_factors;
    std::vector<Eigen::Matrix<double, 15, 15>> sqrts;
    if (m_preint[0])
    {
        sqrts.push_back(m_preint[0]->sqrtInformation());
        imu_factors.emplace_back(m_preint[0].get(), g, sqrts.back());
        mopt.addResidualBlock(&imu_factors.back(),
                              {pose_id[0], sb_id[0], pose_id[1], sb_id[1]});
    }

    // start_frame==0 特征的投影因子（其 rho 随槽位 0 一起消元）
    std::vector<InverseDepthFactor> proj_factors;
    proj_factors.reserve(2048);
    std::vector<int> rho_ids;
    rho_ids.reserve(256);
    double huber = 1.0;
    if (const char *hb = std::getenv("VINS_HUBER")) huber = std::atof(hb);
    int marg_feats = 0;
    int marg_obs_sum = 0;
    std::vector<int> marg_feature_ids;
    int max_marg_repeat = 1000000;  // 默认无限（VINS 行为）；VINS_MAX_MARG_REPEAT 可限制
    if (const char *mr = std::getenv("VINS_MAX_MARG_REPEAT")) max_marg_repeat = std::atoi(mr);
    for (auto &kv : m_fm.tracks())
    {
        FeatureTrack &tr = kv.second;
        if (tr.m_start_frame != 0) continue;
        if (tr.m_marg_count >= max_marg_repeat) continue;  // 限制同一特征进入边缘化先验的次数
        if (tr.m_inv_depth <= 0.0) continue;
        const int nobs = std::min<int>(static_cast<int>(tr.m_obs.size()), num_slots);
        if (nobs <= 0) continue;
        const bool stereo_single = (nobs == 1 && tr.m_obs[0].m_has_right);
        if (nobs < m_cfg.m_min_obs_for_factor && !stereo_single) continue;

        ++tr.m_marg_count;
        const int rho_id = mopt.addVariable<double>(&tr.m_inv_depth, 1, DoublePlus);
        rho_ids.push_back(rho_id);
        marg_feature_ids.push_back(kv.first);
        ++marg_feats;
        marg_obs_sum += nobs;

        const Vec3 host_h(tr.m_obs[0].m_norm.x(), tr.m_obs[0].m_norm.y(), 1.0);
        for (int k = 0; k < nobs; ++k)
        {
            const int j = k;  // host 帧 = slot 0
            const FeatureObs &ob = tr.m_obs[k];
            const bool has_right = (ob.m_has_right && m_cfg.m_cam1 != nullptr);
            if (j == 0 && !has_right) continue;
            proj_factors.emplace_back(m_cfg.m_cam0.get(), m_cfg.m_T_b_c0, m_cfg.m_T_b_c0,
                                      host_h, ob.m_uv, m_cfg.m_sigma_px);
            if (has_right)
            {
                proj_factors.back().setRightObservation(m_cfg.m_cam1.get(), m_cfg.m_T_b_c1, ob.m_uv_right);
            }
            mopt.addResidualBlock(&proj_factors.back(), {pose_id[0], pose_id[j], rho_id}, huber);
        }
    }

    // 在当前（优化后）状态线性化
    Eigen::MatrixXd H_full;
    Eigen::VectorXd g_full;
    double cost = 0.0;
    if (!mopt.linearize(H_full, g_full, cost) || H_full.rows() == 0)
    {
        return;
    }
    const int n_total = static_cast<int>(H_full.rows());

    // D = 槽位 0 位姿(6)+速度偏置(9)+start0 特征的 rho(1 each)
    // K = 槽位 1..W 的 [pose(6), sb(9)] per slot（即下一帧新窗口的 slots 0..W-1）
    std::vector<int> D;
    std::vector<int> K;
    auto appendRange = [](std::vector<int> &idx, int off, int dim) {
        for (int i = 0; i < dim; ++i) idx.push_back(off + i);
    };
    appendRange(D, mopt.variableOffset(pose_id[0]), 6);
    appendRange(D, mopt.variableOffset(sb_id[0]), 9);
    for (int rid : rho_ids) appendRange(D, mopt.variableOffset(rid), 1);
    for (int s = 1; s < num_slots; ++s)
    {
        appendRange(K, mopt.variableOffset(pose_id[s]), 6);
        appendRange(K, mopt.variableOffset(sb_id[s]), 9);
    }
    const int nd = static_cast<int>(D.size());
    const int nk = static_cast<int>(K.size());
    if (nd == 0 || nk == 0) return;
    for (int i : D) if (i < 0 || i >= n_total) return;
    for (int i : K) if (i < 0 || i >= n_total) return;

    // 对角均衡后 Schur（变量量级跨越 1e12~1，先均衡避免大数相减误差）
    const int np = nd + nk;
    std::vector<int> P(np);
    for (int i = 0; i < nd; ++i) P[i] = D[i];
    for (int j = 0; j < nk; ++j) P[nd + j] = K[j];
    Eigen::MatrixXd H_P(np, np);
    Eigen::VectorXd g_P(np);
    for (int i = 0; i < np; ++i)
    {
        g_P(i) = g_full(P[i]);
        for (int j = 0; j < np; ++j) H_P(i, j) = H_full(P[i], P[j]);
    }
    Eigen::VectorXd scale_s(np);
    for (int i = 0; i < np; ++i)
    {
        scale_s(i) = std::sqrt(std::max(std::abs(H_P(i, i)), 1e-12));
    }
    Eigen::MatrixXd Hn(np, np);
    Eigen::VectorXd gn(np);
    for (int i = 0; i < np; ++i)
    {
        gn(i) = g_P(i) / scale_s(i);
        for (int j = 0; j < np; ++j) Hn(i, j) = H_P(i, j) / (scale_s(i) * scale_s(j));
    }
    Hn = 0.5 * (Hn + Hn.transpose());

    const Eigen::MatrixXd Hn_DD = Hn.topLeftCorner(nd, nd) +
                                  1e-12 * Eigen::MatrixXd::Identity(nd, nd);
    const Eigen::MatrixXd Hn_DK = Hn.topRightCorner(nd, nk);
    const Eigen::MatrixXd Hn_KK = Hn.bottomRightCorner(nk, nk);
    const Eigen::VectorXd gn_D = gn.head(nd);
    const Eigen::VectorXd gn_K = gn.tail(nk);
    Eigen::LDLT<Eigen::MatrixXd> ldlt(Hn_DD);
    if (ldlt.info() != Eigen::Success)
    {
        return;
    }
    const Eigen::MatrixXd X = ldlt.solve(Hn_DK);
    const Eigen::VectorXd y = ldlt.solve(gn_D);
    if (!X.allFinite() || !y.allFinite())
    {
        return;
    }
    Eigen::MatrixXd Hn_prior = Hn_KK - Hn_DK.transpose() * X;
    Eigen::VectorXd gn_prior = gn_K - Hn_DK.transpose() * y;
    Hn_prior = 0.5 * (Hn_prior + Hn_prior.transpose());

    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(Hn_prior);
    if (es.info() != Eigen::Success)
    {
        return;
    }
    const Eigen::VectorXd evals = es.eigenvalues();
    const Eigen::MatrixXd evecs = es.eigenvectors();
    const double lam_max = evals.cwiseAbs().maxCoeff();
    double rel_thresh = 1e-6;  // 默认几乎保留全部正方向，仅丢数值零空间（VINS 式；env 可调）
    if (const char *rt = std::getenv("VINS_PRIOR_THRESH")) rel_thresh = std::atof(rt);
    const double lam_thresh = rel_thresh * std::max(1.0, lam_max);
    std::vector<int> keep_idx;
    for (int i = 0; i < nk; ++i)
    {
        if (evals(i) > lam_thresh) keep_idx.push_back(i);
    }
    const int rank = static_cast<int>(keep_idx.size());
    {
        double total_pos = 0.0, drop_pos = 0.0;
        std::vector<unsigned char> is_keep(nk, 0);
        for (int k : keep_idx) is_keep[k] = 1;
        double max_drop = 0.0;
        for (int i = 0; i < nk; ++i)
        {
            if (evals(i) > 0.0) total_pos += evals(i);
            if (!is_keep[i])
            {
                if (evals(i) > max_drop) max_drop = evals(i);
                if (evals(i) > 0.0) drop_pos += evals(i);
            }
        }
        m_diagf.m_marg_feats = marg_feats;
        m_diagf.m_marg_nd = nd;
        m_diagf.m_marg_rank = rank;
        m_diagf.m_marg_obs_mean = marg_feats > 0 ? (double)marg_obs_sum / marg_feats : 0.0;
        m_diagf.m_marg_eig_max = lam_max;
        m_diagf.m_marg_eig_min_keep = (rank > 0 && lam_max > 0) ? evals(keep_idx[0]) / lam_max : 0.0;
        m_diagf.m_marg_eig_max_drop = lam_max > 0 ? max_drop / lam_max : 0.0;
        m_diagf.m_marg_drop_energy_frac = total_pos > 0 ? drop_pos / total_pos : 0.0;
    }

    auto prior = std::make_shared<PriorData>();
    prior->m_num_slots = num_slots - 1;
    prior->m_pose_ref.resize(prior->m_num_slots);
    prior->m_sb_ref.resize(prior->m_num_slots);
    for (int s = 0; s < prior->m_num_slots; ++s)
    {
        prior->m_pose_ref[s] = m_pose[s + 1];
        prior->m_sb_ref[s] = m_sb[s + 1];
    }
    prior->m_quad_rank = rank;
    prior->m_slot_indices.resize(prior->m_num_slots);
    for (int s = 0; s < prior->m_num_slots; ++s) prior->m_slot_indices[s] = s;
    prior->m_E.resize(0, 0);
    prior->m_c.resize(0);
    const Eigen::VectorXd scale_K = scale_s.tail(nk);

    Eigen::MatrixXd Vk(nk, rank);
    Eigen::VectorXd Sk(rank);
    for (int r = 0; r < rank; ++r)
    {
        Vk.col(r) = evecs.col(keep_idx[r]);
        Sk(r) = evals(keep_idx[r]);
    }
    const Eigen::MatrixXd Hn_keep = Vk * Sk.asDiagonal() * Vk.transpose();
    const Eigen::VectorXd gn_keep = Vk * (Vk.transpose() * gn_prior);
    const Eigen::MatrixXd Hx = scale_K.asDiagonal() * Hn_keep * scale_K.asDiagonal();
    prior->m_Hq = 0.5 * (Hx + Hx.transpose());
    prior->m_gq = scale_K.cwiseProduct(gn_keep);
    Eigen::VectorXd cvec(rank);
    for (int r = 0; r < rank; ++r)
    {
        cvec(r) = Vk.col(r).dot(gn_prior) / std::sqrt(std::max(Sk(r), 1e-30));
    }
    prior->m_const = 0.5 * cvec.squaredNorm();

    m_prior = prior;
    if (std::getenv("VINS_DROP_MARG_FEATS") != nullptr)
    {
        // 边缘化后删除 start0 特征，避免它们的后续观测与先验中信息重复计入
        for (int id : marg_feature_ids)
        {
            m_fm.tracks().erase(id);
        }
    }
    m_diagf.m_t_marg = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - tm0).count();
    if (m_verbose)
    {
        const double t_marg = m_diagf.m_t_marg;
        std::cout << "[VioLogic] marginalize: nd=" << nd << " nk=" << nk
                  << " marg_feats=" << marg_feats << " rank=" << rank
                  << " |g_D|=" << gn_D.norm() << " |g_K|=" << gn_K.norm()
                  << " Hn_prior_eig=[" << evals.cwiseAbs().minCoeff() << "," << lam_max << "]"
                  << " |gn_prior|=" << gn_prior.norm() << " cost=" << cost
                  << " t_marg=" << t_marg << "ms" << std::endl;
    }
}

bool VioLogic::DecideKeyframe(int num_slots)
{
    const int W = num_slots - 1;  // 当前新帧槽位（window_size）
    int last_track_num = 0, long_track_num = 0, new_feat_num = 0;
    double par_sum = 0.0;
    int par_num = 0;
    for (const auto &kv : m_fm.tracks())
    {
        const FeatureTrack &tr = kv.second;
        const int len = static_cast<int>(tr.m_obs.size());
        if (len <= 0) continue;
        const int end = tr.endFrame();
        if (tr.m_start_frame == W)
        {
            ++new_feat_num;
            continue;
        }
        if (end == W)
        {
            ++last_track_num;
            if (len >= 4) ++long_track_num;
            if (W >= 1 && len >= 2)
            {
                const Vec2 duv = tr.m_obs[len - 1].m_uv - tr.m_obs[len - 2].m_uv;
                par_sum += duv.norm();
                ++par_num;
            }
        }
    }
    double par_thresh = 10.0;
    if (const char *pt = std::getenv("VINS_KEYFRAME_PARALLAX_PX")) par_thresh = std::atof(pt);
    const double avg_par = par_num > 0 ? par_sum / par_num : 0.0;
    // 参考 VINS addFeatureCheckParallax 的视差/特征条件
    bool key = (last_track_num < 20 || long_track_num < 40 ||
                new_feat_num > 0.5 * last_track_num || par_num == 0 || avg_par >= par_thresh);
    // 防止连续 SECOND_NEW 把相邻 IMU 边合并成过长时间跨度（VINS 对 sum_dt>10s 的边直接跳过；
    // 这里改为超过阈值就强制 KEY，避免长跨度预积分用固定线性化 bias 积分产生大误差）
    double max_merge_dt = 10.0;
    if (const char *md = std::getenv("VINS_KEYFRAME_MAX_MERGE_DT")) max_merge_dt = std::atof(md);
    if (!key && m_preint[W - 2] && m_preint[W - 1] &&
        m_preint[W - 2]->sumDt() + m_preint[W - 1]->sumDt() > max_merge_dt)
    {
        key = true;
    }
    m_diagf.m_keyframe = key ? 1 : 0;
    m_diagf.m_parallax_px = avg_par;
    m_diagf.m_last_track_num = last_track_num;
    m_diagf.m_long_track_num = long_track_num;
    m_diagf.m_new_feat_num = new_feat_num;
    if (m_verbose)
    {
        std::cout << "[VioLogic] keyframe=" << (key ? 1 : 0) << " par=" << avg_par
                  << " last=" << last_track_num << " long=" << long_track_num
                  << " new=" << new_feat_num << std::endl;
    }
    return key;
}

// 非关键帧滑窗（MARGIN_SECOND_NEW）的 prior 更新：
// 丢弃次新帧槽位 W-1 时，把旧 prior 中该槽位的 15 维变量 Schur 消元掉（若 prior 不含它则不变）
void VioLogic::MarginalizeSecondNew()
{
    const auto tm0 = std::chrono::steady_clock::now();
    const int W = m_cfg.m_window_size;
    const int drop_slot = W - 1;
    if (!m_prior || m_prior->m_Hq.rows() == 0 || m_prior->m_num_slots <= 0)
    {
        return;
    }
    const int n = m_prior->m_num_slots;
    const bool has_slots = (static_cast<int>(m_prior->m_slot_indices.size()) == n);
    std::vector<int> slots(n);
    for (int k = 0; k < n; ++k) slots[k] = has_slots ? m_prior->m_slot_indices[k] : k;
    int kd = -1;
    for (int k = 0; k < n; ++k)
    {
        if (slots[k] == drop_slot)
        {
            kd = k;
            break;
        }
    }
    if (kd < 0)
    {
        // prior 不含次新帧（连续 SECOND_NEW 时），保持不变
        m_diagf.m_marg_feats = 0;
        m_diagf.m_marg_nd = 0;
        m_diagf.m_marg_rank = m_prior->m_quad_rank;
        m_diagf.m_t_marg = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - tm0).count();
        if (m_verbose)
        {
            std::cout << "[VioLogic] margSecondNew: prior unchanged (n=" << n << ")\n";
        }
        return;
    }

    // 把旧 prior 的二次型平移到当前状态（与 VINS MarginalizationFactor::Evaluate 用当前 dx 一致）：
    //   dx = 当前状态 - 旧 refs；g_cur = g_old + H * dx；c_cur = c_old + g_old^T dx + 0.5 dx^T H dx
    Eigen::VectorXd d0(m_prior->totalDim());
    for (int k = 0; k < n; ++k)
    {
        const int s = slots[k];
        d0.segment<6>(k * 15) = m_pose[s].boxMinus(m_prior->m_pose_ref[k]);
        d0.segment<9>(k * 15 + 6) = m_sb[s].boxMinus(m_prior->m_sb_ref[k]);
    }
    const Eigen::VectorXd g_cur = m_prior->m_gq + m_prior->m_Hq * d0;
    const double c_cur = m_prior->m_const + m_prior->m_gq.dot(d0) +
                         0.5 * d0.dot(m_prior->m_Hq * d0);

    const int dim = 15 * n;
    const int dkeep = dim - 15;
    Eigen::MatrixXd Hp(dim, dim);
    Eigen::VectorXd gp(dim);
    std::vector<int> order;
    order.reserve(n);
    for (int k = 0; k < n; ++k)
    {
        if (k != kd) order.push_back(k);
    }
    order.push_back(kd);
    for (int a = 0; a < n; ++a)
    {
        for (int b = 0; b < n; ++b)
        {
            Hp.block(15 * a, 15 * b, 15, 15) = m_prior->m_Hq.block(15 * order[a], 15 * order[b], 15, 15);
        }
    }
    for (int a = 0; a < n; ++a)
    {
        gp.segment(15 * a, 15) = g_cur.segment(15 * order[a], 15);
    }
    const Eigen::MatrixXd Hkk = Hp.topLeftCorner(dkeep, dkeep);
    const Eigen::MatrixXd Hkd = Hp.topRightCorner(dkeep, 15);
    const Eigen::MatrixXd Hdd = Hp.bottomRightCorner(15, 15);
    const Eigen::VectorXd gk = gp.head(dkeep);
    const Eigen::VectorXd gd = gp.tail(15);
    // 均衡化伪逆：Hdd_inv = S^-1 V Λ+ Vᵀ S^-1（弱/零方向置 0）
    Eigen::VectorXd sc(15);
    for (int i = 0; i < 15; ++i) sc(i) = std::sqrt(std::max(std::abs(Hdd(i, i)), 1e-12));
    Eigen::MatrixXd Hn(15, 15);
    for (int i = 0; i < 15; ++i)
        for (int j = 0; j < 15; ++j) Hn(i, j) = Hdd(i, j) / (sc(i) * sc(j));
    Hn = 0.5 * (Hn + Hn.transpose());
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(Hn);
    if (es.info() != Eigen::Success) return;
    const Eigen::VectorXd ev = es.eigenvalues();
    const Eigen::MatrixXd V = es.eigenvectors();
    const double lmax = ev.cwiseAbs().maxCoeff();
    const double thr = 1e-9 * std::max(1.0, lmax);
    Eigen::VectorXd inv_ev(15);
    for (int i = 0; i < 15; ++i) inv_ev(i) = (ev(i) > thr) ? (1.0 / ev(i)) : 0.0;
    const Eigen::MatrixXd Hn_inv = V * inv_ev.asDiagonal() * V.transpose();
    const Eigen::MatrixXd Hdd_inv = sc.asDiagonal().inverse() * Hn_inv * sc.asDiagonal().inverse();
    const Eigen::MatrixXd X = Hkd * Hdd_inv;
    Eigen::MatrixXd Hnew = Hkk - X * Hkd.transpose();
    Hnew = 0.5 * (Hnew + Hnew.transpose());
    const Eigen::VectorXd gnew = gk - X * gd;
    const double cnew = c_cur - 0.5 * gd.dot(Hdd_inv * gd);

    auto prior = std::make_shared<PriorData>();
    prior->m_num_slots = n - 1;
    prior->m_slot_indices.resize(n - 1);
    prior->m_pose_ref.resize(n - 1);
    prior->m_sb_ref.resize(n - 1);
    int kk = 0;
    for (int k = 0; k < n; ++k)
    {
        if (k == kd) continue;
        prior->m_slot_indices[kk] = slots[k];
        // 新 prior 的线性化参考点更新为当前状态（新坐标 y = x - 当前）
        prior->m_pose_ref[kk] = m_pose[slots[k]];
        prior->m_sb_ref[kk] = m_sb[slots[k]];
        ++kk;
    }
    prior->m_quad_rank = m_prior->m_quad_rank;
    prior->m_Hq = Hnew;
    prior->m_gq = gnew;
    prior->m_const = cnew;
    prior->m_E.resize(0, 0);
    prior->m_c.resize(0);
    m_prior = prior;

    m_diagf.m_marg_feats = 0;
    m_diagf.m_marg_nd = 15;
    m_diagf.m_marg_rank = prior->m_quad_rank;
    m_diagf.m_marg_eig_max = lmax;
    m_diagf.m_marg_eig_min_keep = 0.0;
    m_diagf.m_marg_drop_energy_frac = 0.0;
    m_diagf.m_t_marg = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - tm0).count();
    if (m_verbose)
    {
        std::cout << "[VioLogic] margSecondNew: drop slot " << drop_slot << " prior n " << n
                  << " -> " << (n - 1) << " t=" << m_diagf.m_t_marg << "ms" << std::endl;
    }
}

// 非关键帧滑窗：最新帧搬到槽位 W-1（丢弃次新帧），
// 合并预积分边 (W-2→W-1) 与 (W-1→W) -> 新边 (W-2→新 W-1)，特征删除次新帧观测
void VioLogic::SlideWindowSecondNew()
{
    const int W = m_cfg.m_window_size;
    const Pose3D T_w_c0_old_host = m_pose[W - 1] * m_cfg.m_T_b_c0;
    const Pose3D T_w_c0_new_host = m_pose[W] * m_cfg.m_T_b_c0;
    if (m_preint[W - 2] && m_preint[W - 1])
    {
        m_preint[W - 2]->append(*m_preint[W - 1]);
    }
    m_preint[W - 1].reset();
    m_pose[W - 1] = m_pose[W];
    m_sb[W - 1] = m_sb[W];
    m_time[W - 1] = m_time[W];
    m_fm.removeSecondNew(W, T_w_c0_old_host, T_w_c0_new_host);
}

void VioLogic::SlideWindow()
{
    const int W = m_cfg.m_window_size;  // 状态槽位 0..W
    // 记录丢帧前后的 host 相机位姿，用于特征逆深度重参数化
    const Pose3D T_w_c0_old = m_pose[0] * m_cfg.m_T_b_c0;
    const Pose3D T_w_c0_new = m_pose[1] * m_cfg.m_T_b_c0;
    for (int i = 0; i < W; ++i)
    {
        m_pose[i] = m_pose[i + 1];
        m_sb[i] = m_sb[i + 1];
        m_time[i] = m_time[i + 1];
    }
    for (int i = 0; i + 1 < W; ++i)
    {
        m_preint[i] = std::move(m_preint[i + 1]);
    }
    m_preint[W - 1].reset();
    m_fm.dropFrame0(T_w_c0_old, T_w_c0_new);
}

void VioLogic::PublishOdometry(double t)
{
    if (m_fc < 0)
    {
        return;
    }
    Odometry odom;
    odom.m_time_stamp = t;
    odom.m_pose = m_pose[m_fc];
    odom.m_velocity = m_sb[m_fc].m_v;
    odom.m_valid = m_initialized;
    m_last_odom = odom;  // 诊断/可视化用（无回调时也更新）
    if (!m_cb)
    {
        return;
    }
    m_cb(odom);
}

void VioLogic::FeedImage(double t, const Image &img0, const Image *img1)
{
    if (!m_tracker)
    {
        return;
    }
    const auto t_frame0 = std::chrono::steady_clock::now();
    FrameFeatures feats;
    if (img1 != nullptr && m_cfg.m_cam1 != nullptr)
    {
        feats = m_tracker->trackStereo(img0, *img1, t);
    }
    else
    {
        feats = m_tracker->track(img0, t);
    }
    const auto t_track1 = std::chrono::steady_clock::now();
    // 默认启用关键帧滑窗（VINS 式 MARGIN_OLD/SECOND_NEW）；VINS_LEGACY_SLIDE=1 回旧行为
    const bool kf_slide = (std::getenv("VINS_LEGACY_SLIDE") == nullptr);
    int prune_obs = 2;  // 删除特征的最小观测数（固定 2；进入因子的 min_obs 由 VINS_MIN_OBS 单独控制）
    if (const char *po = std::getenv("VINS_PRUNE_OBS")) prune_obs = std::atoi(po);
    {
        const double diag_dt = (m_has_frame && m_prev_frame_t >= 0.0) ? (t - m_prev_frame_t) : 0.0;
        m_diagf = DiagFrame();
        m_diagf.m_t = t;
        m_diagf.m_dt = diag_dt;
        const TrackerStats &st = m_tracker->lastStats();
        m_diagf.m_input_pts = st.m_input_pts;
        m_diagf.m_tracked_ok = st.m_tracked_ok;
        m_diagf.m_left_reject = st.m_left_reject;
        m_diagf.m_new_pts = st.m_new_pts;
        m_diagf.m_out_feats = st.m_out;
        m_diagf.m_right_ok = st.m_right_ok;
        m_diagf.m_right_reject = st.m_right_reject;
        if (!m_diag_init)
        {
            m_diag_init = true;
            if (const char *p = std::getenv("VINS_DIAG_CSV"))
            {
                m_diag_csv.open(p);
                if (m_diag_csv)
                {
                    m_diag_csv << "frame,t,dt,input_pts,tracked_ok,left_reject,new_pts,out_feats,right_ok,right_reject,"
                               << "tracks,depth_tracks,obs1,obs2,obs3,obs4p,obs_mean,start0,start0_depth,start0_obs_mean,"
                               << "proj_factors,feats_used,prior_rank,opt_init_cost,opt_final_cost,opt_iter,opt_conv,"
                               << "t_eval_ms,t_linear_ms,t_solve_ms,outlier_removed,marg_feats,marg_nd,marg_rank,marg_obs_mean,"
                               << "marg_eig_max,marg_eig_min_keep,marg_eig_max_drop,marg_drop_energy_frac,t_marg_ms,"
                               << "reproj_mean_px,reproj_max_px,huber_frac,n_obs_eval,"
                               << "ba_x,ba_y,ba_z,bg_x,bg_y,bg_z,vel_x,vel_y,vel_z,pred_err_pos,pred_err_vel,keyframe,parallax_px,last_track_num,long_track_num,new_feat_num\n";
                    m_diag_csv.flush();
                }
            }
        }
    }

    auto recordStats = [&]() {
        const auto t_end = std::chrono::steady_clock::now();
        const double track_ms = std::chrono::duration<double, std::milli>(t_track1 - t_frame0).count();
        const double total_ms = std::chrono::duration<double, std::milli>(t_end - t_frame0).count();
        m_stat_track += track_ms;
        m_stat_total += total_ms;
        ++m_stat_frames;
        m_diagf.m_t_track_ms = track_ms;
        m_diagf.m_t_total_ms = total_ms;
        m_diagf.m_initialized = m_initialized ? 1 : 0;
        FillDiagSnapshot(t, m_has_frame ? (m_fc + 1) : 0);
        if (m_diag_csv.is_open())
        {
            WriteDiagFrame(t);
        }
        if (m_verbose && m_stat_frames % 50 == 0)
        {
            std::cout << "[VioLogic] avg ms/frame (" << m_stat_frames << "): track="
                      << m_stat_track / m_stat_frames << " opt=" << m_stat_opt / m_stat_frames
                      << " total=" << m_stat_total / m_stat_frames << " other="
                      << (m_stat_total - m_stat_track - m_stat_opt) / m_stat_frames << std::endl;
        }
    };

    if (!m_has_frame)
    {
        InitFirstFrame(t, feats);
        m_has_frame = true;
        m_prev_frame_t = t;
        recordStats();
        return;
    }

    std::unique_ptr<ImuPreintegration> edge = BuildPreint(m_prev_frame_t, t);
    m_prev_frame_t = t;

    if (!m_initialized)
    {
        const int idx = m_fc + 1;
        if (idx > m_cfg.m_window_size)
        {
            return;
        }
        m_time[idx] = t;
        m_pose[idx] = m_pose[idx - 1];  // PnP 初值：沿用上一帧位姿
        m_sb[idx] = SpeedBias(Vec3::Zero(), m_sb[idx - 1].m_ba, m_sb[idx - 1].m_bg);
        if (edge)
        {
            m_preint[idx - 1] = std::move(edge);
            m_preint[idx - 1]->repropagate(m_sb[idx - 1].m_ba, m_sb[idx - 1].m_bg);
        }
        m_fm.addFrameFeatures(idx, feats);
        const int slots = idx + 1;
        InitFramePoseByPnp(idx, slots);  // 先用已有深度的特征 PnP 定当前帧位姿
        m_fm.triangulate(slots, m_pose, m_cfg.m_T_b_c0, m_cfg.m_T_b_c1);
        m_fm.prune(prune_obs);
        m_fc = idx;

        if (m_fc + 1 >= m_cfg.m_init_frames)
        {
            SolveGyroBiasAndRepropagate(slots);
            const auto t_opt0 = std::chrono::steady_clock::now();
            const bool ok_opt = OptimizeWindow(slots, nullptr);
            m_diagf.m_ok_opt = ok_opt ? 1 : 0;
            if (ok_opt)
            {
                m_initialized = true;
                RemoveOutliers(slots);
                MarginalizeOldest(slots);
                if (kf_slide)
                {
                    SlideWindow();  // 关键帧状态机：初始化后最新帧位于 slot W-1
                    m_fc = m_cfg.m_window_size - 1;
                }
                PublishOdometry(t);
            }
            m_stat_opt += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_opt0).count();
        }
        recordStats();
        return;
    }

    // === 正常运行 ===
    if (!kf_slide)
    {
        // 旧路径：每帧都 MARGIN_OLD（固定滑窗）
        SlideWindow();
        const int idx = m_cfg.m_window_size;
        m_time[idx] = t;
        // 新帧初值：优先用 IMU 预积分预测（与 ImuFactor 残差定义一致），否则复制上一帧
        m_pose[idx] = m_pose[idx - 1];
        m_sb[idx] = SpeedBias(m_sb[idx - 1].m_v, m_sb[idx - 1].m_ba, m_sb[idx - 1].m_bg);
        if (edge)
        {
            m_preint[idx - 1] = std::move(edge);
            m_preint[idx - 1]->repropagate(m_sb[idx - 1].m_ba, m_sb[idx - 1].m_bg);
            const ImuPreintegration &pre = *m_preint[idx - 1];
            Vec3 dp = Vec3::Zero(), dv = Vec3::Zero();
            Eigen::Quaterniond dq = Eigen::Quaterniond::Identity();
            pre.correctedDeltas(m_sb[idx - 1].m_ba, m_sb[idx - 1].m_bg, dp, dq, dv);
            const double dt = pre.sumDt();
            if (dt > 1e-6)
            {
                const Vec3 g(0.0, 0.0, m_cfg.m_gravity);
                const Pose3D &Ti = m_pose[idx - 1];
                const SpeedBias &Si = m_sb[idx - 1];
                const Eigen::Quaterniond q_pred = (Ti.q() * dq).normalized();
                const Vec3 p_pred = Ti.t() + Si.m_v * dt - 0.5 * g * dt * dt + Ti.R() * dp;
                const Vec3 v_pred = Si.m_v - g * dt + Ti.R() * dv;
                m_pose[idx] = Pose3D(q_pred, Point3D(p_pred));
                m_sb[idx] = SpeedBias(v_pred, Si.m_ba, Si.m_bg);
            }
        }
        m_fm.addFrameFeatures(idx, feats);
        m_fm.triangulate(idx + 1, m_pose, m_cfg.m_T_b_c0, m_cfg.m_T_b_c1);
        m_fm.prune(prune_obs);

        const auto t_opt0 = std::chrono::steady_clock::now();
        const bool ok_opt = OptimizeWindow(idx + 1, nullptr);
        m_diagf.m_ok_opt = ok_opt ? 1 : 0;
        if (ok_opt)
        {
            RemoveOutliers(idx + 1);
            MarginalizeOldest(idx + 1);
        }
        m_stat_opt += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_opt0).count();
        recordStats();
        PublishOdometry(t);
        return;
    }

    // 关键帧状态机（VINS 风格）：
    //   - 状态槽位 0..W-1 为上一帧滑窗后的窗口（最新状态在 W-1），slot W 为当前新帧
    //   - 视差/特征足够 -> KEY：边缘化 slot 0，滑窗左移（MARGIN_OLD）
    //   - 视差不足     -> NONKEY：丢次新帧 W-1（MARGIN_SECOND_NEW），保留老帧与先验
    {
        const int W = m_cfg.m_window_size;
        const int idx = W;
        m_time[idx] = t;
        m_pose[idx] = m_pose[idx - 1];
        m_sb[idx] = SpeedBias(m_sb[idx - 1].m_v, m_sb[idx - 1].m_ba, m_sb[idx - 1].m_bg);
        if (edge)
        {
            m_preint[idx - 1] = std::move(edge);
            m_preint[idx - 1]->repropagate(m_sb[idx - 1].m_ba, m_sb[idx - 1].m_bg);
            const ImuPreintegration &pre = *m_preint[idx - 1];
            Vec3 dp = Vec3::Zero(), dv = Vec3::Zero();
            Eigen::Quaterniond dq = Eigen::Quaterniond::Identity();
            pre.correctedDeltas(m_sb[idx - 1].m_ba, m_sb[idx - 1].m_bg, dp, dq, dv);
            const double dt = pre.sumDt();
            if (dt > 1e-6)
            {
                const Vec3 g(0.0, 0.0, m_cfg.m_gravity);
                const Pose3D &Ti = m_pose[idx - 1];
                const SpeedBias &Si = m_sb[idx - 1];
                const Eigen::Quaterniond q_pred = (Ti.q() * dq).normalized();
                const Vec3 p_pred = Ti.t() + Si.m_v * dt - 0.5 * g * dt * dt + Ti.R() * dp;
                const Vec3 v_pred = Si.m_v - g * dt + Ti.R() * dv;
                m_pose[idx] = Pose3D(q_pred, Point3D(p_pred));
                m_sb[idx] = SpeedBias(v_pred, Si.m_ba, Si.m_bg);
            }
        }
        m_fm.addFrameFeatures(idx, feats);
        m_fm.triangulate(idx + 1, m_pose, m_cfg.m_T_b_c0, m_cfg.m_T_b_c1);
        m_fm.prune(prune_obs);
        const bool is_key = DecideKeyframe(idx + 1);
        m_fc = idx;

        const auto t_opt0 = std::chrono::steady_clock::now();
        const bool ok_opt = OptimizeWindow(idx + 1, nullptr);
        m_diagf.m_ok_opt = ok_opt ? 1 : 0;
        if (ok_opt)
        {
            RemoveOutliers(idx + 1);
            if (is_key)
            {
                MarginalizeOldest(idx + 1);
                SlideWindow();  // MARGIN_OLD：丢最老帧
            }
            else
            {
                MarginalizeSecondNew();
                SlideWindowSecondNew();  // MARGIN_SECOND_NEW：丢次新帧
            }
            m_fc = W - 1;
        }
        m_stat_opt += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_opt0).count();
        recordStats();
        PublishOdometry(t);
    }
}

// 每帧结束时的只读诊断快照：派生统计 + 当前帧特征视图 + 滑窗状态
void VioLogic::FillDiagSnapshot(double t, int num_slots)
{
    (void)t;
    DiagDerived d;
    m_feat_views.clear();
    m_window_states.clear();

    int start0_obs_sum = 0, obs_len_sum = 0;
    for (const auto &kv : m_fm.tracks())
    {
        const FeatureTrack &tr = kv.second;
        ++d.m_active;
        const int nobs = static_cast<int>(tr.m_obs.size());
        obs_len_sum += nobs;
        if (tr.m_inv_depth > 0.0)
        {
            ++d.m_depth;
            if (nobs == 1) ++d.m_obs1;
            else if (nobs == 2) ++d.m_obs2;
            else if (nobs == 3) ++d.m_obs3;
            else ++d.m_obs4p;
        }
        if (tr.m_start_frame == 0)
        {
            ++d.m_start0;
            start0_obs_sum += nobs;
            if (tr.m_inv_depth > 0.0) ++d.m_start0_depth;
        }
    }
    d.m_obs_mean = d.m_active > 0 ? static_cast<double>(obs_len_sum) / d.m_active : 0.0;
    d.m_start0_obs_mean = d.m_start0 > 0 ? static_cast<double>(start0_obs_sum) / d.m_start0 : 0.0;

    double huber = 1.0;
    if (const char *hb = std::getenv("VINS_HUBER")) huber = std::atof(hb);

    double mean_err = 0.0, max_err = 0.0;
    int n_obs = 0, n_huber = 0;
    if (num_slots > 0)
    {
        for (const auto &kv : m_fm.tracks())
        {
            const FeatureTrack &tr = kv.second;
            if (tr.m_inv_depth <= 0.0 || tr.m_obs.empty()) continue;
            const int i = tr.m_start_frame;
            if (i < 0 || i >= num_slots) continue;
            const int nobs = std::min<int>(static_cast<int>(tr.m_obs.size()), num_slots - i);
            const Vec3 host_h(tr.m_obs[0].m_norm.x(), tr.m_obs[0].m_norm.y(), 1.0);
            const Vec3 P_c_i = host_h / tr.m_inv_depth;
            const Vec3 P_b_i = m_cfg.m_T_b_c0.R() * P_c_i + m_cfg.m_T_b_c0.t();
            const Vec3 P_w = m_pose[i].R() * P_b_i + m_pose[i].t();
            double pt_err_sum = 0.0;
            int pt_obs = 0;
            for (int k = 0; k < nobs; ++k)
            {
                const int j = i + k;
                const FeatureObs &ob = tr.m_obs[k];
                if (m_cfg.m_cam0)
                {
                    const Pose3D Twc = m_pose[j] * m_cfg.m_T_b_c0;
                    const Vec3 Pc = Twc.R().transpose() * (P_w - Twc.t());
                    Vec2 uv;
                    if (m_cfg.m_cam0->spaceToPlane(Pc, uv))
                    {
                        const double e = (uv - ob.m_uv).norm();
                        mean_err += e;
                        pt_err_sum += e;
                        ++pt_obs;
                        if (e > max_err) max_err = e;
                        ++n_obs;
                        if (e / m_cfg.m_sigma_px > huber) ++n_huber;
                    }
                }
                if (ob.m_has_right && m_cfg.m_cam1)
                {
                    const Pose3D Twc = m_pose[j] * m_cfg.m_T_b_c1;
                    const Vec3 Pc = Twc.R().transpose() * (P_w - Twc.t());
                    Vec2 uv;
                    if (m_cfg.m_cam1->spaceToPlane(Pc, uv))
                    {
                        const double e = (uv - ob.m_uv_right).norm();
                        mean_err += e;
                        pt_err_sum += e;
                        ++pt_obs;
                        if (e > max_err) max_err = e;
                        ++n_obs;
                        if (e / m_cfg.m_sigma_px > huber) ++n_huber;
                    }
                }
            }
            // 特征视图：只列出在当前帧（槽位 num_slots-1）仍有观测的特征
            const int curr_slot = num_slots - 1;
            if (i + nobs - 1 == curr_slot)
            {
                const FeatureObs &ob = tr.m_obs[nobs - 1];
                FeatureView fv;
                fv.m_id = tr.m_id;
                fv.m_slot = curr_slot;
                fv.m_uv = ob.m_uv;
                fv.m_has_right = ob.m_has_right;
                fv.m_uv_right = ob.m_uv_right;
                fv.m_has_depth = tr.m_inv_depth > 0.0;
                fv.m_inv_depth = tr.m_inv_depth;
                fv.m_track_len = nobs;
                fv.m_start_frame = tr.m_start_frame;
                fv.m_depth_m = tr.m_inv_depth > 0.0 ? 1.0 / tr.m_inv_depth : 0.0;
                fv.m_reproj_mean_px = pt_obs > 0 ? pt_err_sum / pt_obs : -1.0;
                fv.m_obs_used = tr.m_used_num;
                m_feat_views.push_back(fv);
            }
        }
    }
    d.m_n_obs_eval = n_obs;
    d.m_reproj_mean_px = n_obs > 0 ? mean_err / n_obs : 0.0;
    d.m_reproj_max_px = max_err;
    d.m_huber_frac = n_obs > 0 ? static_cast<double>(n_huber) / n_obs : 0.0;
    m_derived = d;

    // 滑窗状态（槽位 0..num_slots-1）
    for (int i = 0; i < num_slots && i <= MAX_WINDOW; ++i)
    {
        WindowState ws;
        ws.m_valid = true;
        ws.m_slot = i;
        ws.m_t = m_time[i];
        ws.m_pose = m_pose[i];
        ws.m_sb = m_sb[i];
        m_window_states.push_back(ws);
    }
}

void VioLogic::WriteDiagFrame(double t)
{
    if (!m_diag_csv.is_open())
    {
        return;
    }
    const int num_slots = m_has_frame ? (m_fc + 1) : 0;
    const DiagDerived &d = m_derived;
    const int active = d.m_active, depth = d.m_depth;
    const int obs1 = d.m_obs1, obs2 = d.m_obs2, obs3 = d.m_obs3, obs4p = d.m_obs4p;
    const int start0 = d.m_start0, start0_depth = d.m_start0_depth;
    const double obs_mean = d.m_obs_mean, start0_obs_mean = d.m_start0_obs_mean;
    const double reproj_mean = d.m_reproj_mean_px, max_err = d.m_reproj_max_px;
    const double huber_frac = d.m_huber_frac;
    const int n_obs = d.m_n_obs_eval;
    const SpeedBias &sb_latest = m_sb[m_has_frame ? (num_slots - 1) : 0];

    m_diag_csv << m_fc << "," << std::setprecision(9) << t << "," << m_diagf.m_dt << ","
               << m_diagf.m_input_pts << "," << m_diagf.m_tracked_ok << "," << m_diagf.m_left_reject << ","
               << m_diagf.m_new_pts << "," << m_diagf.m_out_feats << "," << m_diagf.m_right_ok << ","
               << m_diagf.m_right_reject << ","
               << active << "," << depth << "," << obs1 << "," << obs2 << "," << obs3 << "," << obs4p << ","
               << obs_mean << "," << start0 << "," << start0_depth << "," << start0_obs_mean << ","
               << m_diagf.m_proj_factors << "," << m_diagf.m_feats_used << "," << m_diagf.m_prior_rank << ","
               << m_diagf.m_init_cost << "," << m_diagf.m_final_cost << "," << m_diagf.m_opt_iter << ","
               << m_diagf.m_opt_conv << "," << m_diagf.m_t_eval << "," << m_diagf.m_t_linear << ","
               << m_diagf.m_t_solve << "," << m_diagf.m_outlier_removed << ","
               << m_diagf.m_marg_feats << "," << m_diagf.m_marg_nd << "," << m_diagf.m_marg_rank << ","
               << m_diagf.m_marg_obs_mean << "," << m_diagf.m_marg_eig_max << ","
               << m_diagf.m_marg_eig_min_keep << "," << m_diagf.m_marg_eig_max_drop << ","
               << m_diagf.m_marg_drop_energy_frac << "," << m_diagf.m_t_marg << ","
               << reproj_mean << "," << max_err << "," << huber_frac << "," << n_obs << ","
               << sb_latest.m_ba.x() << "," << sb_latest.m_ba.y() << "," << sb_latest.m_ba.z() << ","
               << sb_latest.m_bg.x() << "," << sb_latest.m_bg.y() << "," << sb_latest.m_bg.z() << ","
               << sb_latest.m_v.x() << "," << sb_latest.m_v.y() << "," << sb_latest.m_v.z() << ","
               << m_diagf.m_pred_err_pos << "," << m_diagf.m_pred_err_vel << ","
               << m_diagf.m_keyframe << "," << m_diagf.m_parallax_px << ","
               << m_diagf.m_last_track_num << "," << m_diagf.m_long_track_num << "," << m_diagf.m_new_feat_num << "\n";
    m_diag_csv.flush();
}

}  // namespace vins
