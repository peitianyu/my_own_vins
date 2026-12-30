#ifndef __VINS_LAB_SNAPSHOT_H__
#define __VINS_LAB_SNAPSHOT_H__

// VINS Lab 的纯数据快照（不依赖 imgui / OpenGL）：
//   FrameInfo     —— 帧级信息（history / trace / 曲线 / 时间轴）
//   FrameSnapshot —— GUI 当前显示的帧（图像 + 诊断 + 特征视图 + 滑窗状态）

#include <cstdint>
#include <memory>
#include <vector>

#include "logic/vio_logic/vio_diag.h"
#include "types/image.h"
#include "types/pose3d.h"
#include "types/speed_bias.h"

namespace vinslab {

using vins::DiagDerived;
using vins::DiagFrame;
using vins::FeatureView;
using vins::Image;
using vins::Pose3D;
using vins::Vec3;
using vins::WindowState;

// 逐帧标志位（时间轴标记 / 断点）
enum FrameFlag : unsigned {
    kFlagInitialized = 1u << 0,   // 初始化完成
    kFlagKeyframe = 1u << 1,      // 本帧判定为关键帧（MARGIN_OLD）
    kFlagOptFail = 1u << 2,       // 窗口优化失败
    kFlagOutlier = 1u << 3,       // 本帧剔除过离群特征
    kFlagHuberHigh = 1u << 4,     // huber 比例 > 20%
    kFlagMargDrop = 1u << 5,      // 边缘化先验发生秩截断（drop_energy_frac > 0）
    kFlagBigResidual = 1u << 6,   // 平均重投影 > 2px
};

// 断点条件位（Session::setBpConds 的 mask）
enum BpFlag : unsigned {
    kBpOptFail = 1u << 0,    // 窗口优化失败
    kBpLowTracks = 1u << 1,  // 特征数 < low_tracks 阈值
    kBpBigReproj = 1u << 2,  // 平均重投影 > reproj_px 阈值
    kBpOutlier = 1u << 3,    // 本帧剔除过离群特征
    kBpMargDrop = 1u << 4,   // 边缘化先验秩截断
    kBpKeyframe = 1u << 5,   // 判定为关键帧
    kBpNotValid = 1u << 6,   // 初始化未完成（输出位姿无效）
};

// 帧级信息（不含图像/特征）：history、trace、曲线、时间轴都用它
struct FrameInfo {
    int frame = -1;
    double time = 0.0;
    double dt = 0.0;
    bool valid = false;            // 输出位姿有效（初始化完成）
    Pose3D pose;                   // T_w_b
    Vec3 vel = Vec3::Zero();
    Vec3 ba = Vec3::Zero();
    Vec3 bg = Vec3::Zero();

    DiagFrame diag;
    DiagDerived derived;

    double process_ms = 0.0;
    unsigned flags = 0;

    bool has_gt = false;
    Vec3 gt_p = Vec3::Zero();      // GT 位置（对齐到首帧系）
    double gt_step = 0.0;          // GT 相邻帧位移（米）
    double gt_rot_deg = 0.0;       // GT 相邻帧旋转角（度）
    double err_pos = 0.0;          // |估计位置 - GT 位置|（米）
};

struct FrameSnapshot {
    uint64_t serial = 0;           // 每次 publish 自增（UI 判断是否要重传纹理）
    int frame = -1;
    double time = 0.0;
    std::shared_ptr<const Image> imgL, imgR;
    bool has_result = false;       // false = 只是 seek/open 时的图像预览
    FrameInfo info;
    std::vector<FeatureView> feats;
    std::vector<WindowState> window;
};

}  // namespace vinslab

#endif  // __VINS_LAB_SNAPSHOT_H__
