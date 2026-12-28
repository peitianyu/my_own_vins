#include "app/test/tests/vio/vio_offline_eval.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <cstdlib>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/core.hpp>

#include "logic/vio_logic/vio_logic.h"
#include "module/camera/mei.h"

namespace vins {
namespace {

struct ImuRaw {
    double t = 0.0;
    Vec3 w = Vec3::Zero();
    Vec3 a = Vec3::Zero();
};

struct CamRaw {
    double t = 0.0;
    std::string filename;
};

bool LoadCamCsv(const std::string &csv_path, std::vector<CamRaw> &frames)
{
    std::ifstream ifs(csv_path);
    if (!ifs.is_open()) return false;
    std::string line;
    while (std::getline(ifs, line))
    {
        if (line.empty() || line[0] == '#') continue;
        const auto pos = line.find(',');
        if (pos == std::string::npos) continue;
        CamRaw f;
        f.t = std::stod(line.substr(0, pos)) / 1e9;
        f.filename = line.substr(pos + 1);
        if (!f.filename.empty() && f.filename.back() == '\r') f.filename.pop_back();
        frames.push_back(f);
    }
    return !frames.empty();
}

bool LoadImuCsv(const std::string &csv_path, std::vector<ImuRaw> &samples)
{
    std::ifstream ifs(csv_path);
    if (!ifs.is_open()) return false;
    std::string line;
    while (std::getline(ifs, line))
    {
        if (line.empty() || line[0] == '#') continue;
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream iss(line);
        ImuRaw s;
        double tns = 0;
        if (!(iss >> tns >> s.w.x() >> s.w.y() >> s.w.z() >> s.a.x() >> s.a.y() >> s.a.z()))
        {
            continue;
        }
        s.t = tns / 1e9;
        samples.push_back(s);
    }
    return !samples.empty();
}

std::string JoinPath(const std::string &a, const std::string &b)
{
    if (a.empty()) return b;
    if (a.back() == '/') return a + b;
    return a + "/" + b;
}

// 读取灰度图（OpenCV 仅用于解码；转成自有 Image）
bool LoadImageGray(const std::string &path, Image &out)
{
    cv::Mat m = cv::imread(path, cv::IMREAD_GRAYSCALE);
    if (m.empty()) return false;
    out.create(m.cols, m.rows);
    for (int y = 0; y < m.rows; ++y)
    {
        const uchar *src = m.ptr<uchar>(y);
        std::copy(src, src + m.cols, out.row(y));
    }
    return true;
}

Pose3D MakePose(double r00, double r01, double r02,
                double r10, double r11, double r12,
                double r20, double r21, double r22,
                double tx, double ty, double tz)
{
    Mat3 R;
    R << r00, r01, r02,
         r10, r11, r12,
         r20, r21, r22;
    return Pose3D(R, Point3D(tx, ty, tz));
}

}  // namespace

int RunVioOffline(const VioOfflineOptions &opt)
{
    std::vector<CamRaw> cam0, cam1;
    std::vector<ImuRaw> imu;
    if (!LoadCamCsv(JoinPath(opt.mav0_dir, "cam0/data.csv"), cam0))
    {
        std::fprintf(stderr, "load cam0/data.csv failed\n");
        return 1;
    }
    const bool has_cam1 = LoadCamCsv(JoinPath(opt.mav0_dir, "cam1/data.csv"), cam1);
    if (!LoadImuCsv(JoinPath(opt.mav0_dir, "imu0/data.csv"), imu))
    {
        std::fprintf(stderr, "load imu0/data.csv failed\n");
        return 1;
    }
    std::printf("[offline] cam0=%zu cam1=%zu imu=%zu\n", cam0.size(), has_cam1 ? cam1.size() : 0, imu.size());

    // ---- MH_01 标定（EuRoC cam0_mei.yaml / cam1_mei.yaml / body_T_cam） ----
    MeiParam mc0;
    mc0.m_xi = 3.6313355285286337;
    mc0.m_k1 = 1.1757726639872075;
    mc0.m_k2 = 15.491281051140213;
    mc0.m_p1 = -8.1237172954550494e-4;
    mc0.m_p2 = 6.7297684030310243e-4;
    mc0.m_fx = 2138.7619122017772;
    mc0.m_fy = 2131.5886210259278;
    mc0.m_cx = 361.19856633263799;
    mc0.m_cy = 248.27644773395667;

    MeiParam mc1;
    mc1.m_xi = 8.1261505894146113e-01;
    mc1.m_k1 = -3.4247886078397966e-01;
    mc1.m_k2 = 1.7108792755973357e-01;
    mc1.m_p1 = -6.6653144364906686e-04;
    mc1.m_p2 = 7.2311255846767091e-04;
    mc1.m_fx = 8.3406249735437791e+02;
    mc1.m_fy = 8.3140606765916948e+02;
    mc1.m_cx = 3.7432007355249738e+02;
    mc1.m_cy = 2.5422391621480082e+02;

    VioConfig cfg;
    cfg.m_window_size = 10;
    cfg.m_init_frames = 11;
    cfg.m_cam0 = std::make_shared<Mei>(mc0, 752, 480);
    cfg.m_cam1 = std::make_shared<Mei>(mc1, 752, 480);
    cfg.m_T_b_c0 = MakePose(0.0148655429818, -0.999880929698, 0.00414029679422,
                            0.999557249008, 0.0149672133247, 0.025715529948,
                            -0.0257744366974, 0.00375618835797, 0.999660727178,
                            -0.0216401454975, -0.064676986768, 0.00981073058949);
    cfg.m_T_b_c1 = MakePose(0.0125552670891, -0.999755099723, 0.0182237714554,
                            0.999598781151, 0.0130119051815, 0.0251588363115,
                            -0.0253898008918, 0.0179005838253, 0.999517347078,
                            -0.0198435579556, 0.0453689425024, 0.00786212447038);
    cfg.m_noise.m_acc_n = 0.1;
    cfg.m_noise.m_gyr_n = 0.01;
    cfg.m_noise.m_acc_w = 0.001;
    cfg.m_noise.m_gyr_w = 0.0001;
    cfg.m_gravity = 9.81007;
    cfg.m_sigma_px = 1.5;
    cfg.m_min_obs_for_factor = 4;  // VINS 式 used_num>=4（prune 固定 2，只过滤因子）
    if (const char *mo = std::getenv("VINS_MIN_OBS")) cfg.m_min_obs_for_factor = std::atoi(mo);
    if (const char *sg = std::getenv("VINS_SIGMA_PX")) cfg.m_sigma_px = std::atof(sg);
    if (const char *ol = std::getenv("VINS_OUTLIER_PX")) cfg.m_outlier_thresh_px = std::atof(ol);
    cfg.m_max_solver_iter = 8;
    if (const char *it = std::getenv("VINS_MAX_ITER")) cfg.m_max_solver_iter = std::atoi(it);
    cfg.m_tracker_cfg.m_max_cnt = 150;
    cfg.m_tracker_cfg.m_min_dist = 30.0;
    cfg.m_tracker_cfg.m_quality = 0.01;
    cfg.m_tracker_cfg.m_lk_levels = 3;
    cfg.m_tracker_cfg.m_lk_win = 21;
    cfg.m_tracker_cfg.m_lk_max_iter = 30;
    cfg.m_tracker_cfg.m_flow_back = true;
    cfg.m_tracker_cfg.m_fb_thresh = 0.5;

    VioLogic logic;
    if (!logic.Init(cfg))
    {
        std::fprintf(stderr, "VioLogic init failed\n");
        return 1;
    }
    logic.setVerbose(opt.verbose);

    std::ofstream fout;
    if (!opt.out_tum.empty())
    {
        fout.open(opt.out_tum);
        if (!fout.is_open())
        {
            std::fprintf(stderr, "cannot open out: %s\n", opt.out_tum.c_str());
            return 1;
        }
    }

    size_t valid_cnt = 0;
    logic.SetResultCallback([&](const Odometry &odom) {
        if (!odom.m_valid) return;
        ++valid_cnt;
        if (!fout.is_open()) return;
        const Eigen::Quaterniond q(odom.m_pose.R());
        fout << std::fixed << std::setprecision(9) << odom.m_time_stamp << " "
             << std::setprecision(6) << odom.m_pose.t().x() << " " << odom.m_pose.t().y() << " "
             << odom.m_pose.t().z() << " "
             << std::setprecision(7) << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << "\n";
    });

    const std::string cam0_dir = JoinPath(opt.mav0_dir, "cam0/data");
    const std::string cam1_dir = JoinPath(opt.mav0_dir, "cam1/data");
    size_t imu_idx = 0;
    size_t skipped = 0;

    const auto t_start = std::chrono::steady_clock::now();
    const size_t n_frames = (opt.max_frames > 0)
                                ? std::min<size_t>(cam0.size(), static_cast<size_t>(opt.max_frames))
                                : cam0.size();
    for (size_t i = 0; i < n_frames; ++i)
    {
        const double t = cam0[i].t;
        // 锁步喂 IMU：喂到覆盖当前帧时刻，再额外喂一条 > t
        while (imu_idx < imu.size() && imu[imu_idx].t <= t)
        {
            logic.FeedImu(imu[imu_idx].t, imu[imu_idx].a, imu[imu_idx].w);
            ++imu_idx;
        }
        if (imu_idx < imu.size())
        {
            logic.FeedImu(imu[imu_idx].t, imu[imu_idx].a, imu[imu_idx].w);
            ++imu_idx;
        }

        Image img0;
        if (!LoadImageGray(JoinPath(cam0_dir, cam0[i].filename), img0))
        {
            ++skipped;
            continue;
        }
        Image img1;
        bool has_right = false;
        if (has_cam1 && i < cam1.size())
        {
            has_right = LoadImageGray(JoinPath(cam1_dir, cam1[i].filename), img1);
        }
        logic.FeedImage(t, img0, has_right ? &img1 : nullptr);
    }

    const auto t_end = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(t_end - t_start).count();
    std::printf("[offline] done frames=%zu skipped=%zu valid=%zu wall=%.2fs (%.2f ms/frame)\n",
                cam0.size(), skipped, valid_cnt, elapsed, elapsed * 1000.0 / std::max<size_t>(1, cam0.size()));
    return 0;
}

}  // namespace vins
