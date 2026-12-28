#include "module/feature_tracker/feature_tracker.h"

#include <cmath>
#include <chrono>
#include <cstdlib>
#include <iostream>

namespace vins {
namespace {

// 像素 -> 归一化平面坐标（x/z, y/z）
Vec2 LiftToNormalized(const CameraModel *cam, const Vec2 &uv)
{
    if (cam == nullptr)
    {
        return uv;
    }
    Vec3 ray;
    if (!cam->liftProjective(uv, ray))
    {
        return Vec2::Zero();
    }
    if (std::abs(ray.z()) < 1e-12)
    {
        return Vec2::Zero();
    }
    return Vec2(ray.x() / ray.z(), ray.y() / ray.z());
}

}  // namespace

FeatureTracker::FeatureTracker(const CameraModel *camera0, const FeatureTrackerConfig &cfg)
    : m_camera(camera0), m_camera1(nullptr), m_cfg(cfg)
{
}

FeatureTracker::FeatureTracker(const CameraModel *camera0, const CameraModel *camera1,
                               const FeatureTrackerConfig &cfg)
    : m_camera(camera0), m_camera1(camera1), m_cfg(cfg)
{
}

void FeatureTracker::reset()
{
    m_prev_img.release();
    m_prev_pyr = ImagePyramid();
    m_prev_time = -1.0;
    m_prev_pts.clear();
    m_prev_ids.clear();
    m_prev_track_cnt.clear();
    m_prev_norm.clear();
    m_prev_norm_right.clear();
    m_prev_disp.clear();
    m_next_id = 0;
}

FrameFeatures FeatureTracker::track(const Image &img0, double time_stamp)
{
    return trackImpl(img0, nullptr, time_stamp);
}

FrameFeatures FeatureTracker::trackStereo(const Image &img0, const Image &img1, double time_stamp)
{
    return trackImpl(img0, &img1, time_stamp);
}

FrameFeatures FeatureTracker::trackImpl(const Image &img0, const Image *img1, double time_stamp)
{
    FrameFeatures out;
    if (img0.empty())
    {
        return out;
    }

    const bool prof = (std::getenv("VINS_TRACK_PROF") != nullptr);
    static double s_t_pyr = 0, s_t_left = 0, s_t_fb = 0, s_t_corner = 0, s_t_right = 0, s_t_right_fb = 0;
    static int s_n = 0;
    auto now = []() { return std::chrono::steady_clock::now(); };
    auto ms = [](std::chrono::steady_clock::time_point a, std::chrono::steady_clock::time_point b) {
        return std::chrono::duration<double, std::milli>(b - a).count();
    };
    const auto tp0 = now();

    const double dt = (m_prev_time >= 0.0) ? (time_stamp - m_prev_time) : 0.0;

    m_stats = TrackerStats();
    m_stats.m_input_pts = static_cast<int>(m_prev_pts.size());

    std::vector<Vec2> cur_pts;
    std::vector<int> cur_ids;
    std::vector<int> cur_track_cnt;

    // 1) 跟踪上一帧左目特征
    const bool same_size = !m_prev_img.empty() &&
                           m_prev_img.m_width == img0.m_width &&
                           m_prev_img.m_height == img0.m_height;
    LkParam lk;
    lk.m_levels = m_cfg.m_lk_levels;
    lk.m_win = m_cfg.m_lk_win;
    lk.m_max_iter = m_cfg.m_lk_max_iter;

    // 当前帧左目金字塔（成员双缓冲复用）
    m_cur_pyr.build(img0, m_cfg.m_lk_levels);
    const auto tp1 = now();

    if (same_size && !m_prev_pts.empty() && !m_prev_pyr.empty())
    {
        std::vector<Vec2> tracked;
        std::vector<uchar> status;
        trackPoints(m_prev_pyr, m_cur_pyr, m_prev_pts, tracked, status, lk);
        const auto tp2 = now();

        std::vector<Vec2> back;
        std::vector<uchar> status_back;
        if (m_cfg.m_flow_back)
        {
            trackPoints(m_cur_pyr, m_prev_pyr, tracked, back, status_back, lk, &m_prev_pts);
        }
        const auto tp3 = now();
        if (prof) { s_t_left += ms(tp1, tp2); s_t_fb += ms(tp2, tp3); }

        const double border = 2.0;
        for (size_t i = 0; i < m_prev_pts.size(); ++i)
        {
            if (!status[i]) continue;
            const Vec2 &pt = tracked[i];
            if (pt.x() < border || pt.y() < border ||
                pt.x() > img0.m_width - 1 - border || pt.y() > img0.m_height - 1 - border)
            {
                continue;
            }
            if (m_cfg.m_flow_back)
            {
                if (!status_back[i]) continue;
                if ((back[i] - m_prev_pts[i]).norm() > m_cfg.m_fb_thresh) continue;
            }
            cur_pts.push_back(pt);
            cur_ids.push_back(m_prev_ids[i]);
            cur_track_cnt.push_back(m_prev_track_cnt[i] + 1);
        }
    }
    m_stats.m_tracked_ok = static_cast<int>(cur_pts.size());
    m_stats.m_left_reject = std::max(0, m_stats.m_input_pts - m_stats.m_tracked_ok);

    // 2) 补充新特征
    const auto tp4 = now();
    if (static_cast<int>(cur_pts.size()) < m_cfg.m_max_cnt)
    {
        if (!m_detector)
        {
            CornerDetectorParam cp;
            cp.m_quality = m_cfg.m_quality;
            cp.m_min_dist = m_cfg.m_min_dist;
            cp.m_block_size = m_cfg.m_block_size;
            cp.m_border = m_cfg.m_border;
            m_detector.reset(new CornerDetector(cp));
        }
        m_detector->setMaxCorners(m_cfg.m_max_cnt - static_cast<int>(cur_pts.size()));
        const std::vector<Vec2> new_pts = m_detector->detect(img0, cur_pts);
        m_stats.m_new_pts = static_cast<int>(new_pts.size());
        for (const auto &pt : new_pts)
        {
            cur_pts.push_back(pt);
            cur_ids.push_back(m_next_id++);
            cur_track_cnt.push_back(1);
        }
    }

    const auto tp5 = now();
    if (prof) s_t_corner += ms(tp4, tp5);
    // 3) 左目：归一化坐标与速度，输出
    std::map<int, Vec2> cur_norm;
    out.reserve(cur_pts.size());
    for (size_t i = 0; i < cur_pts.size(); ++i)
    {
        const int id = cur_ids[i];
        const Vec2 uv = cur_pts[i];
        const Vec2 norm = LiftToNormalized(m_camera, uv);

        Vec2 vel = Vec2::Zero();
        if (dt > 1e-6)
        {
            auto it = m_prev_norm.find(id);
            if (it != m_prev_norm.end())
            {
                vel = (norm - it->second) / dt;
            }
        }

        FeatureObs obs;
        obs.m_uv = uv;
        obs.m_norm = norm;
        obs.m_vel = vel;
        obs.m_has_right = false;
        obs.m_td = 0.0;

        FrameFeature ff;
        ff.m_id = id;
        ff.m_obs = obs;
        out.push_back(ff);

        cur_norm[id] = norm;
    }
    m_stats.m_out = static_cast<int>(out.size());

    // 4) 双目右目匹配：左目特征 -> 右目图 LK + 反向校验
    if (img1 != nullptr && !img1->empty() && m_camera1 != nullptr &&
        img1->m_width == img0.m_width && img1->m_height == img0.m_height)
    {
        const auto tp6 = now();
        m_right_pyr.build(*img1, m_cfg.m_lk_levels);
        const auto tp7 = now();
        if (prof) s_t_pyr += ms(tp6, tp7);

        std::vector<Vec2> left_pts;
        left_pts.reserve(out.size());
        for (const auto &ff : out) left_pts.push_back(ff.m_obs.m_uv);

        std::vector<Vec2> init_right(out.size());
        for (size_t i = 0; i < out.size(); ++i)
        {
            init_right[i] = left_pts[i];
            auto it = m_prev_disp.find(out[i].m_id);
            if (it != m_prev_disp.end())
            {
                init_right[i] += it->second;
            }
        }
        std::vector<Vec2> right_pts;
        std::vector<uchar> status;
        trackPoints(m_cur_pyr, m_right_pyr, left_pts, right_pts, status, lk, &init_right);
        const auto tp8 = now();
        std::vector<Vec2> back;
        std::vector<uchar> status_back;
        if (m_cfg.m_flow_back)
        {
            trackPoints(m_right_pyr, m_cur_pyr, right_pts, back, status_back, lk, &left_pts);
        }
        const auto tp9 = now();
        if (prof) { s_t_right += ms(tp7, tp8); s_t_right_fb += ms(tp8, tp9); }

        std::map<int, Vec2> cur_norm_right;
        std::map<int, Vec2> cur_disp;
        const double border = 2.0;
        for (size_t i = 0; i < out.size(); ++i)
        {
            if (!status[i]) continue;
            const Vec2 &pt = right_pts[i];
            if (pt.x() < border || pt.y() < border ||
                pt.x() > img1->m_width - 1 - border || pt.y() > img1->m_height - 1 - border)
            {
                continue;
            }
            if (m_cfg.m_flow_back)
            {
                if (!status_back[i]) continue;
                if ((back[i] - left_pts[i]).norm() > m_cfg.m_fb_thresh) continue;
            }
            FeatureObs &obs = out[i].m_obs;
            const Vec2 norm_r = LiftToNormalized(m_camera1, pt);
            obs.m_has_right = true;
            obs.m_uv_right = pt;
            ++m_stats.m_right_ok;
            obs.m_norm_right = norm_r;
            if (dt > 1e-6)
            {
                auto it = m_prev_norm_right.find(out[i].m_id);
                if (it != m_prev_norm_right.end())
                {
                    obs.m_vel_right = (norm_r - it->second) / dt;
                }
            }
            cur_norm_right[out[i].m_id] = norm_r;
            cur_disp[out[i].m_id] = pt - left_pts[i];
        }
        m_prev_norm_right = cur_norm_right;
        m_prev_disp = cur_disp;
        m_stats.m_right_reject = std::max(0, m_stats.m_out - m_stats.m_right_ok);
    }
    else
    {
        m_prev_norm_right.clear();
    }

    if (prof)
    {
        if (prof) s_t_pyr += ms(tp0, tp1);
        ++s_n;
        if (s_n % 50 == 0)
        {
            std::cout << "[track prof] avg ms/frame: left_pyr=" << s_t_pyr / s_n
                      << " left=" << s_t_left / s_n << " left_fb=" << s_t_fb / s_n
                      << " corner=" << s_t_corner / s_n << " right=" << s_t_right / s_n
                      << " right_fb=" << s_t_right_fb / s_n << std::endl;
        }
    }
    // 5) 更新状态
    m_prev_img = img0;
    std::swap(m_prev_pyr, m_cur_pyr);
    m_prev_time = time_stamp;
    m_prev_pts = cur_pts;
    m_prev_ids = cur_ids;
    m_prev_track_cnt = cur_track_cnt;
    m_prev_norm = cur_norm;

    return out;
}

}  // namespace vins
