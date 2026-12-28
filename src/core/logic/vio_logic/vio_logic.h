#ifndef __VINS_LOGIC_VIO_LOGIC_H__
#define __VINS_LOGIC_VIO_LOGIC_H__

// VIO 流程编排：
//   传感器输入（FeedImu/FeedImage）→ 特征跟踪（双目）→ 滑窗状态管理
//   → 双目+IMU 初始化（PnP 位姿 + 陀螺 bias + 窗口优化）→ 滑窗优化 → 输出 Odometry
//
// 约定：
//   - 窗口最多 window_size+1 个状态槽位（对应 VINS 的 WINDOW_SIZE+1）
//   - 初始化需要 init_frames 帧（默认 window_size+1）
//   - 位姿状态 T_w_b（body 在 world 系）；相机位姿 T_w_c = T_w_b * T_b_c
//   - 输出回调只在初始化完成后的帧触发

#include <deque>
#include <fstream>
#include <functional>
#include <memory>

#include "module/camera/camera_model.h"
#include "module/estimator/feature_manager.h"
#include "module/estimator/factor/imu_factor.h"
#include "module/estimator/factor/inverse_depth_factor.h"
#include "module/estimator/factor/prior_factor.h"
#include "module/optimizer/optimizer.h"
#include "module/feature_tracker/feature_tracker.h"
#include "module/preintegration/imu_preintegration.h"
#include "types/image.h"
#include "types/imu_sample.h"
#include "types/odometry.h"
#include "types/pose3d.h"
#include "types/speed_bias.h"

namespace vins {

struct VioConfig {
    int m_window_size = 10;                  // WINDOW_SIZE（窗口状态数 = window_size + 1）
    std::shared_ptr<CameraModel> m_cam0;     // 左目相机模型（必需）
    std::shared_ptr<CameraModel> m_cam1;     // 右目相机模型（可空 -> 单目）
    Pose3D m_T_b_c0;                         // cam0 -> body 外参
    Pose3D m_T_b_c1;                         // cam1 -> body 外参
    ImuNoiseParam m_noise;
    double m_gravity = 9.81007;
    double m_sigma_px = 1.5;                 // 重投影残差标准差（像素）
    int m_init_frames = 11;                  // 初始化所需帧数（<= window_size+1）
    int m_min_obs_for_factor = 2;            // 进入重投影因子的最少观测数（stereo 单观测例外）
    int m_max_solver_iter = 8;
    double m_outlier_thresh_px = 3.7;        // 单观测重投影误差剔除阈值（像素，>阈值删特征）
    FeatureTrackerConfig m_tracker_cfg;
};

class VioLogic {
  public:
    static constexpr int MAX_WINDOW = 16;    // 数组上限

    VioLogic();
    ~VioLogic();

    VioLogic(const VioLogic &) = delete;
    VioLogic &operator=(const VioLogic &) = delete;

    bool Init(const VioConfig &cfg);

    void SetResultCallback(std::function<void(const Odometry &)> cb) { m_cb = std::move(cb); }

    // 传感器输入（时间戳单位：秒；串行 FeedImage 内同步完成处理）
    void FeedImu(double t, const Vec3 &acc, const Vec3 &gyr);
    void FeedImage(double t, const Image &img0, const Image *img1 = nullptr);

    bool initialized() const { return m_initialized; }
    int frameIndex() const { return m_fc; }
    const FeatureManager &features() const { return m_fm; }
    void setVerbose(bool v) { m_verbose = v; }

  private:
    struct RhoVarInfo {
        int m_offset = -1;
        int m_start_frame = -1;
        int m_feature_id = -1;
    };
    // 窗口优化后的线性化信息（用于边缘化）
    struct WindowLinearization {
        Eigen::MatrixXd m_H;
        Eigen::VectorXd m_g;
        std::vector<int> m_pose_offsets;   // size = num_slots
        std::vector<int> m_sb_offsets;     // size = num_slots
        std::vector<RhoVarInfo> m_rho_vars;
    };

    // 每帧诊断统计（VINS_DIAG_CSV=path 时输出 CSV）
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
    };
    DiagFrame m_diagf;
    std::ofstream m_diag_csv;
    bool m_diag_init = false;
    void WriteDiagFrame(double t);

    // 窗口因子图（BuildWindow 构建，因子对象需存活到 solve/linearize 结束）
    struct WindowFactors {
        std::vector<int> m_pose_ids;
        std::vector<int> m_sb_ids;
        std::vector<ImuFactor> m_imu_factors;
        std::vector<Eigen::Matrix<double, 15, 15>> m_sqrts;
        std::unique_ptr<PriorFactor> m_prior_factor;
        std::vector<InverseDepthFactor> m_proj_factors;
        std::vector<int> m_rho_ids;
        std::vector<RhoVarInfo> m_rho_info;
        int m_added_proj = 0;
        int m_added_feats = 0;
    };

    void InitFirstFrame(double t, const FrameFeatures &feats);
    std::unique_ptr<ImuPreintegration> BuildPreint(double t_prev, double t_cur);
    bool InitFramePoseByPnp(int idx, int num_slots);
    void SolveGyroBiasAndRepropagate(int num_slots);
    void BuildWindow(Optimizer &opt, int num_slots, WindowFactors &wf);
    void FillLinearization(Optimizer &opt, const WindowFactors &wf, int num_slots, WindowLinearization *lin);
    bool OptimizeWindow(int num_slots, WindowLinearization *lin = nullptr);
    bool LinearizeWindow(int num_slots, WindowLinearization *lin);
    void MarginalizeOldest(int num_slots);
    bool DecideKeyframe(int num_slots);
    void MarginalizeSecondNew();
    void SlideWindowSecondNew();
    int RemoveOutliers(int num_slots);
    void SlideWindow();
    void PublishOdometry(double t);

    VioConfig m_cfg;
    std::unique_ptr<FeatureTracker> m_tracker;
    FeatureManager m_fm;

    std::deque<ImuSample> m_imu_buf;
    Vec3 m_last_acc = Vec3::Zero();
    Vec3 m_last_gyr = Vec3::Zero();

    Pose3D m_pose[MAX_WINDOW + 1];
    SpeedBias m_sb[MAX_WINDOW + 1];
    double m_time[MAX_WINDOW + 1] = {0.0};
    std::unique_ptr<ImuPreintegration> m_preint[MAX_WINDOW];  // edge k: 槽位 k -> k+1

    bool m_has_frame = false;
    bool m_initialized = false;
    bool m_verbose = false;
    int m_fc = -1;                 // 最新帧槽位索引
    double m_prev_frame_t = -1.0;
    std::function<void(const Odometry &)> m_cb;
    std::shared_ptr<PriorData> m_prior;  // 当前窗口的位姿/速度偏置边缘化先验（slots 0..W-1）

    // 统计（每帧各阶段耗时，毫秒）
    double m_stat_track = 0.0;
    double m_stat_opt = 0.0;
    double m_stat_total = 0.0;
    int m_stat_frames = 0;
};

}  // namespace vins

#endif  // __VINS_LOGIC_VIO_LOGIC_H__
