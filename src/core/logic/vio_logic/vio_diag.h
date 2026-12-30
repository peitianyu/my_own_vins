#ifndef __VINS_LOGIC_VIO_DIAG_H__
#define __VINS_LOGIC_VIO_DIAG_H__

// VioLogic 的逐帧只读诊断数据（供可视化/评测工具与 VINS_DIAG_CSV 使用）：
//   DiagFrame   —— 每帧诊断标量（跟踪统计 / 优化 / 边缘化 / 关键帧判据 / bias / 速度）
//   DiagDerived —— 从滑窗轨迹算出来的派生量（特征观测分布 / 重投影误差 / huber 比例）
//   FeatureView —— 当前帧可见特征（含窗口内轨迹长度、逆深度、平均重投影误差）
//   WindowState —— 滑窗内每个槽位的状态（位姿 / 速度偏置 / 时间）
//
// 约定：这些结构只由 VioLogic 在每帧处理结束时填充（FillDiagSnapshot），
//       对外只读；不参与任何算法计算。

#include <vector>

#include "types/feature.h"
#include "types/pose3d.h"
#include "types/speed_bias.h"

namespace vins {

// 每帧诊断标量
struct DiagFrame {
    double m_t = 0.0, m_dt = 0.0;
    int m_input_pts = 0, m_tracked_ok = 0, m_left_reject = 0, m_new_pts = 0;
    int m_out_feats = 0, m_right_ok = 0, m_right_reject = 0;
    int m_proj_factors = 0, m_feats_used = 0, m_prior_rank = 0;
    double m_init_cost = 0.0, m_final_cost = 0.0;
    int m_opt_iter = 0, m_opt_conv = 0;
    double m_t_eval = 0.0, m_t_linear = 0.0, m_t_solve = 0.0;
    int m_outlier_removed = 0;
    int m_marg_feats = 0, m_marg_nd = 0, m_marg_rank = 0;
    double m_marg_obs_mean = 0.0;
    double m_marg_eig_max = 0.0, m_marg_eig_min_keep = 0.0, m_marg_eig_max_drop = 0.0;
    double m_marg_drop_energy_frac = 0.0, m_t_marg = 0.0;
    double m_pred_err_pos = 0.0, m_pred_err_vel = 0.0;
    int m_keyframe = 0;
    double m_parallax_px = 0.0;
    int m_last_track_num = 0, m_long_track_num = 0, m_new_feat_num = 0;
    // 本帧附加：整帧耗时与前端跟踪耗时（毫秒），初始化是否完成
    double m_t_total_ms = 0.0, m_t_track_ms = 0.0;
    int m_initialized = 0;
    int m_ok_opt = 0;  // 本帧窗口优化是否成功
};

// 从滑窗轨迹派生的统计（FillDiagSnapshot 计算）
struct DiagDerived {
    int m_active = 0, m_depth = 0;
    int m_obs1 = 0, m_obs2 = 0, m_obs3 = 0, m_obs4p = 0;
    double m_obs_mean = 0.0;
    int m_start0 = 0, m_start0_depth = 0;
    double m_start0_obs_mean = 0.0;
    double m_reproj_mean_px = 0.0, m_reproj_max_px = 0.0;
    double m_huber_frac = 0.0;
    int m_n_obs_eval = 0;
};

// 当前帧可见特征（来自滑窗轨迹 + 当前帧观测）
struct FeatureView {
    int m_id = -1;
    int m_slot = -1;          // 当前帧在窗口中的槽位（左目观测所在槽位）
    Vec2 m_uv = Vec2::Zero();         // 左目像素
    bool m_has_right = false;
    Vec2 m_uv_right = Vec2::Zero();   // 右目像素
    bool m_has_depth = false;         // 逆深度是否已三角化
    double m_inv_depth = -1.0;
    int m_track_len = 0;              // 窗口内观测数
    int m_start_frame = 0;            // 首个观测槽位
    double m_depth_m = 0.0;           // 1/inv_depth（米，host 相机系 z）
    double m_reproj_mean_px = -1.0;   // 该特征所有窗口内观测的平均重投影误差（像素）
    int m_obs_used = 0;               // 进入因子的观测数（本帧）
};

// 滑窗内一个槽位的状态
struct WindowState {
    bool m_valid = false;
    int m_slot = -1;
    double m_t = 0.0;
    Pose3D m_pose;      // T_w_b
    SpeedBias m_sb;
};

}  // namespace vins

#endif  // __VINS_LOGIC_VIO_DIAG_H__
