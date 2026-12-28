#ifndef __VINS_TEST_VIO_OFFLINE_EVAL_H__
#define __VINS_TEST_VIO_OFFLINE_EVAL_H__

#include <string>

namespace vins {

struct VioOfflineOptions {
    std::string mav0_dir;    // EuRoC mav0 目录（含 cam0/ cam1/ imu0/）
    std::string out_tum;     // 输出 TUM 轨迹（t px py pz qx qy qz qw）
    bool verbose = false;
    int max_frames = -1;     // >0 时只跑前 max_frames 帧（调试用）
};

// 用 MH_01 的内参/外参（EuRoC cam0/cam1 MEI + body_T_cam）离线跑 VIO，
// 图像解码用 OpenCV（仅存在于该 app 层文件，core 不使用 OpenCV）。
int RunVioOffline(const VioOfflineOptions &opt);

}  // namespace vins

#endif  // __VINS_TEST_VIO_OFFLINE_EVAL_H__
