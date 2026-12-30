#ifndef __VINS_LAB_DATA_SOURCE_H__
#define __VINS_LAB_DATA_SOURCE_H__

// VINS Lab 数据源：EuRoC mav0 目录（cam0 / cam1 / imu0 / state_groundtruth_estimate0）
//   - 图像解码用 OpenCV（只出现在 app 层）
//   - 标定从 config/euroc/*.yaml 读（cam0_mei.yaml / cam1_mei.yaml / euroc_stereo_imu.yaml）
//   - GT 读 state_groundtruth_estimate0/data.csv（位置 + 四元数，按时间戳最近邻）

#include <memory>
#include <string>
#include <vector>

#include "module/camera/mei.h"
#include "types/image.h"
#include "types/imu_sample.h"
#include "types/pose3d.h"

namespace vinslab {

using vins::Image;
using vins::Mat3;
using vins::MeiParam;
using vins::Pose3D;
using vins::Vec3;

struct ImuRaw {
    double t = 0.0;
    Vec3 a = Vec3::Zero();
    Vec3 w = Vec3::Zero();
};

struct CamRaw {
    double t = 0.0;
    std::string file;
};

struct GtSample {
    double t = 0.0;
    Vec3 p = Vec3::Zero();
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
};

// EuRoC 标定（cam0/cam1 MEI + body_T_cam + IMU 噪声 + 前端/优化参数）
struct VinsCalib {
    MeiParam cam0, cam1;
    Pose3D T_b_c0, T_b_c1;
    int width = 752, height = 480;
    double acc_n = 0.1, gyr_n = 0.01, acc_w = 0.001, gyr_w = 0.0001;
    double gravity = 9.81007;
    int max_cnt = 150;
    double min_dist = 30.0;
    bool flow_back = true;
    double keyframe_parallax = 10.0;
    int max_solver_iter = 8;
    bool ok = false;
};

// 一帧双目样本
struct StereoFrame {
    int idx = 0;
    double t = 0.0;
    Image L, R;
    bool has_right = false;
};

class EurocSource {
  public:
    EurocSource() = default;

    // mav0_dir: .../MH_01_easy/mav0；cfg_dir: 标定 yaml 所在目录（默认自动探测）
    bool open(const std::string &mav0_dir, const std::string &cfg_dir, std::string *err);

    int numFrames() const { return static_cast<int>(m_cam0.size()); }
    double timeAt(int i) const { return (i >= 0 && i < numFrames()) ? m_cam0[i].t : 0.0; }
    bool load(int i, StereoFrame *out);
    const VinsCalib &calib() const { return m_calib; }
    const std::string &mav0Dir() const { return m_mav0; }

    int numImu() const { return static_cast<int>(m_imu.size()); }
    const std::vector<ImuRaw> &imu() const { return m_imu; }

    // GT（state_groundtruth_estimate0）；无则 hasGt()=false
    bool hasGt() const { return !m_gt.empty(); }
    bool gtAt(double t, Pose3D *out) const;

  private:
    std::string m_mav0;
    std::vector<CamRaw> m_cam0, m_cam1;
    std::vector<ImuRaw> m_imu;
    std::vector<GtSample> m_gt;
    VinsCalib m_calib;
};

// ---- 供 app 层复用的小工具 ----
bool LoadGrayImage(const std::string &path, Image &out);
// 解析 EuRoC 标定 yaml（成功返回 true）
bool LoadEuRoCConfig(const std::string &cfg_dir, VinsCalib *out, std::string *err);

}  // namespace vinslab

#endif  // __VINS_LAB_DATA_SOURCE_H__
