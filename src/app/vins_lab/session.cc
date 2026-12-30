#include "session.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

#include "logic/vio_logic/vio_logic.h"
#include "module/camera/mei.h"

namespace vinslab {

namespace {

vins::VioConfig MakeVioConfig(const Session::Options &opt, const VinsCalib &cal)
{
    vins::VioConfig cfg;
    cfg.m_window_size = opt.window_size;
    cfg.m_init_frames = opt.init_frames;
    cfg.m_cam0 = std::make_shared<vins::Mei>(cal.cam0, cal.width, cal.height);
    cfg.m_cam1 = std::make_shared<vins::Mei>(cal.cam1, cal.width, cal.height);
    cfg.m_T_b_c0 = cal.T_b_c0;
    cfg.m_T_b_c1 = cal.T_b_c1;
    cfg.m_noise.m_acc_n = cal.acc_n;
    cfg.m_noise.m_gyr_n = cal.gyr_n;
    cfg.m_noise.m_acc_w = cal.acc_w;
    cfg.m_noise.m_gyr_w = cal.gyr_w;
    cfg.m_gravity = cal.gravity;
    cfg.m_sigma_px = opt.sigma_px;
    cfg.m_min_obs_for_factor = opt.min_obs_for_factor;
    cfg.m_max_solver_iter = opt.max_solver_iter;
    cfg.m_outlier_thresh_px = opt.outlier_thresh_px;
    cfg.m_tracker_cfg.m_max_cnt = opt.tracker_max_cnt;
    cfg.m_tracker_cfg.m_min_dist = opt.tracker_min_dist;
    cfg.m_tracker_cfg.m_quality = opt.tracker_quality;
    cfg.m_tracker_cfg.m_lk_levels = opt.tracker_lk_levels;
    cfg.m_tracker_cfg.m_lk_win = opt.tracker_lk_win;
    cfg.m_tracker_cfg.m_lk_max_iter = opt.tracker_lk_max_iter;
    cfg.m_tracker_cfg.m_flow_back = opt.tracker_flow_back;
    cfg.m_tracker_cfg.m_fb_thresh = opt.tracker_fb_thresh;
    return cfg;
}

double RotAngleDeg(const Eigen::Quaterniond &a, const Eigen::Quaterniond &b)
{
    double d = std::abs(a.dot(b));
    d = std::min(1.0, std::max(-1.0, d));
    return 2.0 * std::acos(d) * 180.0 / M_PI;
}

}  // namespace

Session::Session() = default;

Session::Session(const Options &opt) : opt_(opt) {}

Session::~Session()
{
    close();
}

double Session::WallNow()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool Session::open(const std::string &mav0_dir, const std::string &cfg_dir, std::string *err)
{
    close();
    src_.reset(new EurocSource());
    std::string e;
    if (!src_->open(mav0_dir, cfg_dir, &e))
    {
        if (err) *err = e;
        return false;
    }
    m_calib = src_->calib();
    m_has_gt = src_->hasGt();
    m_seq_dir = mav0_dir;
    run_end_ = src_->numFrames() - 1;
    if (opt_.max_frames > 0) run_end_ = std::min(run_end_, opt_.max_frames - 1);
    cursor_ = -1;
    last_processed_ = -2;
    state_ = State::Opened;
    m_open = true;

    // 起点预览快照
    publish(makePreview(0));

    // 先同步建好 VioLogic（cursor=-1，停在起点），再起 worker：之后 play/step/seek 直接可用
    {
        std::lock_guard<std::mutex> lk(mu_);
        history_.clear();
        events_.clear();
        cursor_ = -1;
        ref_frame_ = 0;
    }
    resetLogic(0);
    quit_ = false;
    worker_ = std::thread(&Session::workerMain, this);
    return true;
}

void Session::close()
{
    if (worker_.joinable())
    {
        {
            std::lock_guard<std::mutex> lk(mu_);
            quit_ = true;
            want_work_ = false;
        }
        cv_.notify_all();
        worker_.join();
    }
    if (trace_open_)
    {
        trace_.close();
        trace_open_ = false;
    }
    logic_.reset();
    src_.reset();
    m_open = false;
    state_ = State::Idle;
}

bool Session::isOpen() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return m_open;
}

void Session::addEventLocked(const std::string &msg)
{
    events_.push_back(msg);
    if (events_.size() > 4000) events_.erase(events_.begin(), events_.begin() + 1000);
}

void Session::requestRestart(int begin, int stop_after, bool autoplay)
{
    {
        std::lock_guard<std::mutex> lk(mu_);
        ++gen_;
        restart_pending_ = true;
        restart_begin_ = std::max(0, begin);
        restart_stop_after_ = stop_after;
        restart_autoplay_ = autoplay;
        want_work_ = false;
        playing_ = false;
        step_pending_ = false;
        pause_at_ = stop_after;
    }
    cv_.notify_all();
}

void Session::play()
{
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!m_open) return;
        if (cursor_ >= run_end_ && !restart_pending_)
        {
            // 已经跑到结尾：从头重跑
            ++gen_;
            restart_pending_ = true;
            restart_begin_ = 0;
            restart_stop_after_ = -1;
            restart_autoplay_ = true;
            want_work_ = false;
            playing_ = false;
            step_pending_ = false;
            pause_at_ = -1;
        }
        else
        {
            want_work_ = true;
            playing_ = true;
            step_pending_ = false;
            pause_at_ = -1;
            state_ = State::Playing;
        }
    }
    cv_.notify_all();
}

void Session::pause()
{
    {
        std::lock_guard<std::mutex> lk(mu_);
        playing_ = false;
        want_work_ = false;
        step_pending_ = false;
        if (state_ == State::Playing) state_ = State::Paused;
    }
    cv_.notify_all();
}

void Session::togglePlay()
{
    if (state() == State::Playing) pause();
    else play();
}

void Session::step()
{
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!m_open) return;
        if (restart_pending_) return;
        want_work_ = true;
        playing_ = false;
        step_pending_ = true;
        pause_at_ = -1;
        state_ = State::Paused;
    }
    cv_.notify_all();
}

void Session::stop()
{
    {
        std::lock_guard<std::mutex> lk(mu_);
        ++gen_;
        want_work_ = false;
        playing_ = false;
        step_pending_ = false;
        restart_pending_ = false;
        state_ = State::Paused;
    }
    cv_.notify_all();
}

void Session::seek(int frame)
{
    if (!isOpen()) return;
    frame = std::max(0, std::min(frame, run_end_));
    int warmup = opt_.warmup;
    if (const char *w = std::getenv("VINS_LAB_WARMUP")) warmup = std::atoi(w);
    const int begin = std::max(0, frame - std::max(0, warmup));
    requestRestart(begin, frame, false);
    publish(makePreview(frame));
}

void Session::simFromCursor(bool autoplay)
{
    if (!isOpen()) return;
    int cur = cursor();
    if (cur < 0) cur = 0;
    int warmup = opt_.warmup;
    const int begin = std::max(0, cur - std::max(0, warmup));
    requestRestart(begin, -1, autoplay);
}

void Session::setBpFrame(int frame)
{
    std::lock_guard<std::mutex> lk(mu_);
    bp_frame_ = frame;
    if (frame >= 0) bp_hit_ = false;
}

void Session::setBpConds(unsigned flag_mask, int every_n, double reproj_px, int low_tracks)
{
    std::lock_guard<std::mutex> lk(mu_);
    bp_mask_ = flag_mask;
    bp_every_ = every_n;
    bp_reproj_px_ = reproj_px;
    bp_low_tracks_ = low_tracks;
}

int Session::bpFrame() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return bp_frame_;
}

unsigned Session::bpConds() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return bp_mask_;
}

int Session::bpEveryN() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return bp_every_;
}

double Session::bpReprojPx() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return bp_reproj_px_;
}

int Session::bpLowTracks() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return bp_low_tracks_;
}

bool Session::bpHit(std::string *reason, int *frame) const
{
    std::lock_guard<std::mutex> lk(mu_);
    if (reason) *reason = bp_msg_;
    if (frame) *frame = bp_hit_frame_;
    return bp_hit_;
}

void Session::clearBpHit()
{
    std::lock_guard<std::mutex> lk(mu_);
    bp_hit_ = false;
    bp_msg_.clear();
    bp_hit_frame_ = -1;
}

void Session::setSpeed(double speed)
{
    std::lock_guard<std::mutex> lk(mu_);
    opt_.speed = speed;
}

void Session::setMaxFrames(int n)
{
    std::lock_guard<std::mutex> lk(mu_);
    opt_.max_frames = n;
    if (src_)
    {
        run_end_ = src_->numFrames() - 1;
        if (n > 0) run_end_ = std::min(run_end_, n - 1);
    }
}

void Session::setWarmup(int w)
{
    std::lock_guard<std::mutex> lk(mu_);
    opt_.warmup = w;
}

void Session::setTracePath(const std::string &path)
{
    std::lock_guard<std::mutex> lk(mu_);
    opt_.trace_path = path;
}

void Session::applyConfig(const Options &opt)
{
    {
        std::lock_guard<std::mutex> lk(mu_);
        const double speed = opt_.speed;
        const int warmup = opt_.warmup;
        const int max_frames = opt_.max_frames;
        const std::string trace_path = opt_.trace_path;
        opt_ = opt;
        opt_.speed = speed;
        opt_.warmup = warmup;
        opt_.max_frames = max_frames;
        opt_.trace_path = trace_path;
        if (src_)
        {
            run_end_ = src_->numFrames() - 1;
            if (opt_.max_frames > 0) run_end_ = std::min(run_end_, opt_.max_frames - 1);
        }
    }
    const int cur = cursor();
    seek(cur < 0 ? 0 : cur);
}

Session::State Session::state() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return state_;
}

int Session::cursor() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return cursor_;
}

int Session::numFrames() const
{
    return src_ ? src_->numFrames() : 0;
}

int Session::runEnd() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return run_end_;
}

double Session::speed() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return opt_.speed;
}

std::shared_ptr<const FrameSnapshot> Session::snapshot() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return latest_;
}

std::vector<FrameInfo> Session::history() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return history_;
}

std::vector<std::string> Session::events() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return events_;
}

void Session::clearEvents()
{
    std::lock_guard<std::mutex> lk(mu_);
    events_.clear();
}

std::string Session::lastError() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return err_;
}

Session::Options Session::options() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return opt_;
}

int Session::refFrame() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return ref_frame_;
}

std::string Session::seqDir() const
{
    return m_seq_dir;
}

double Session::lastProcessMs() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return last_process_ms_;
}

double Session::warmupProgress() const
{
    std::lock_guard<std::mutex> lk(mu_);
    if (warmup_total_ <= 0) return 1.0;
    return static_cast<double>(warmup_done_) / warmup_total_;
}

int Session::warmupDone() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return warmup_done_;
}

int Session::warmupTotal() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return warmup_total_;
}

void Session::publish(std::shared_ptr<FrameSnapshot> snap)
{
    {
        std::lock_guard<std::mutex> lk(mu_);
        snap->serial = ++snap_serial_;
        latest_ = snap;
    }
    cv_.notify_all();
}

std::shared_ptr<FrameSnapshot> Session::makePreview(int frame)
{
    auto snap = std::make_shared<FrameSnapshot>();
    snap->frame = frame;
    if (!src_ || frame < 0 || frame >= src_->numFrames()) return snap;
    StereoFrame sf;
    {
        std::lock_guard<std::mutex> lk(source_mu_);
        if (!src_->load(frame, &sf)) return snap;
    }
    snap->time = sf.t;
    snap->imgL = std::make_shared<Image>(sf.L);
    if (sf.has_right) snap->imgR = std::make_shared<Image>(sf.R);
    snap->has_result = false;
    snap->info.frame = frame;
    snap->info.time = sf.t;
    return snap;
}

// 重建 worker 独占状态（VioLogic / IMU 游标 / GT 参考帧 / trace）
void Session::resetLogic(int begin)
{
    logic_.reset(new vins::VioLogic());
    if (!logic_->Init(MakeVioConfig(opt_, m_calib)))
    {
        std::lock_guard<std::mutex> lk(mu_);
        err_ = "VioLogic init failed";
        state_ = State::Paused;
        return;
    }
    logic_->setVerbose(false);

    // IMU 游标：从 begin 帧时间戳附近开始（往前留一条）
    imu_idx_ = 0;
    has_prev_gt_ = false;
    last_processed_ = begin - 1;
    last_frame_t_ = -1.0;
    has_gt_align_ = false;
    if (m_has_gt && src_)
    {
        Pose3D gt;
        if (src_->gtAt(src_->timeAt(begin), &gt)) gt_ref_pose_ = gt;
    }
    if (src_)
    {
        const auto &imu = src_->imu();
        const double t0 = src_->timeAt(begin);
        size_t lo = 0, hi = imu.size();
        while (lo < hi)
        {
            const size_t mid = (lo + hi) / 2;
            if (imu[mid].t < t0) lo = mid + 1;
            else hi = mid;
        }
        imu_idx_ = lo > 0 ? lo - 1 : 0;
    }

    // trace
    if (trace_open_)
    {
        trace_.close();
        trace_open_ = false;
    }
    if (!opt_.trace_path.empty())
    {
        trace_path_tried_ = opt_.trace_path;
        trace_open_ = trace_.open(opt_.trace_path, m_seq_dir, "vins_lab");
    }

}

// 重建 VioLogic 并从 begin 重喂；stop_after>=0 时跑到该帧后暂停
void Session::doRestart(int begin, int stop_after, bool autoplay)
{
    uint64_t my_gen = 0;
    {
        std::lock_guard<std::mutex> lk(mu_);
        my_gen = gen_;
        history_.clear();
        events_.clear();
        cursor_ = begin - 1;
        ref_frame_ = begin;
        pause_at_ = stop_after;
        warmup_done_ = 0;
        warmup_total_ = std::max(0, stop_after - begin);
    }
    resetLogic(begin);
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (my_gen != gen_) return;
        state_ = autoplay ? State::Playing : State::Paused;
        want_work_ = autoplay || stop_after >= 0;
        playing_ = autoplay;
        step_pending_ = !autoplay && stop_after >= 0;
    }
    cv_.notify_all();
}

bool Session::processFrame(int frame, uint64_t gen)
{
    if (!src_ || !logic_) return false;
    StereoFrame sf;
    {
        std::lock_guard<std::mutex> lk(source_mu_);
        if (!src_->load(frame, &sf))
        {
            std::lock_guard<std::mutex> lk2(mu_);
            err_ = "load frame failed: " + std::to_string(frame);
            want_work_ = false;
            playing_ = false;
            return false;
        }
    }

    // 喂 IMU：喂到覆盖当前帧时刻，再额外喂一条 > t（与 offline runner 一致）
    {
        const auto &imu = src_->imu();
        while (imu_idx_ < imu.size() && imu[imu_idx_].t <= sf.t)
        {
            logic_->FeedImu(imu[imu_idx_].t, imu[imu_idx_].a, imu[imu_idx_].w);
            ++imu_idx_;
        }
        if (imu_idx_ < imu.size())
        {
            logic_->FeedImu(imu[imu_idx_].t, imu[imu_idx_].a, imu[imu_idx_].w);
            ++imu_idx_;
        }
    }

    const auto t0 = std::chrono::steady_clock::now();
    logic_->FeedImage(sf.t, sf.L, sf.has_right ? &sf.R : nullptr);
    const double proc_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    // ---- 组 FrameInfo ----
    FrameInfo fi;
    fi.frame = frame;
    fi.time = sf.t;
    fi.dt = (last_frame_t_ >= 0.0) ? (sf.t - last_frame_t_) : 0.0;
    last_frame_t_ = sf.t;
    fi.diag = logic_->lastDiag();
    fi.derived = logic_->lastDerived();
    const vins::Odometry &odom = logic_->lastOdometry();
    fi.valid = odom.m_valid;
    fi.pose = odom.m_pose;
    fi.vel = odom.m_velocity;
    fi.ba = logic_->lastWindow().empty() ? Vec3::Zero() : logic_->lastWindow().back().m_sb.m_ba;
    fi.bg = logic_->lastWindow().empty() ? Vec3::Zero() : logic_->lastWindow().back().m_sb.m_bg;
    fi.process_ms = proc_ms;

    unsigned flags = 0;
    if (fi.valid) flags |= kFlagInitialized;
    if (fi.diag.m_keyframe) flags |= kFlagKeyframe;
    if (!fi.diag.m_ok_opt) flags |= kFlagOptFail;
    if (fi.diag.m_outlier_removed > 0) flags |= kFlagOutlier;
    if (fi.derived.m_huber_frac > 0.2) flags |= kFlagHuberHigh;
    if (fi.diag.m_marg_drop_energy_frac > 1e-6) flags |= kFlagMargDrop;
    if (fi.derived.m_reproj_mean_px > 2.0) flags |= kFlagBigResidual;
    fi.flags = flags;

    // GT 对齐：等 VIO 给出参考帧位姿（首帧重力对齐的结果），再建 world <- GT 变换
    if (m_has_gt && !has_gt_align_ && !logic_->lastWindow().empty())
    {
        const Pose3D &T_w_b_ref = logic_->lastWindow()[0].m_pose;
        T_w_gt_ = T_w_b_ref * gt_ref_pose_.inverse();
        has_gt_align_ = true;
    }
    // GT（变换到 VIO world 系）
    if (m_has_gt && has_gt_align_)
    {
        Pose3D gt_w;
        if (src_->gtAt(sf.t, &gt_w))
        {
            const Pose3D gt_rel = T_w_gt_ * gt_w;
            fi.has_gt = true;
            fi.gt_p = gt_rel.t();
            if (has_prev_gt_)
            {
                fi.gt_step = (gt_rel.t() - prev_gt_.t()).norm();
                fi.gt_rot_deg = RotAngleDeg(gt_rel.q(), prev_gt_.q());
            }
            prev_gt_ = gt_rel;
            has_prev_gt_ = true;
            if (fi.valid) fi.err_pos = (fi.pose.t() - gt_rel.t()).norm();
        }
    }

    // ---- 快照 ----
    auto snap = std::make_shared<FrameSnapshot>();
    snap->frame = frame;
    snap->time = sf.t;
    snap->imgL = std::make_shared<Image>(sf.L);
    if (sf.has_right) snap->imgR = std::make_shared<Image>(sf.R);
    snap->has_result = true;
    snap->info = fi;
    snap->feats = logic_->lastFeatures();
    snap->window = logic_->lastWindow();

    {
        std::lock_guard<std::mutex> lk(mu_);
        if (gen != gen_) return false;
        history_.push_back(fi);
        last_process_ms_ = proc_ms;
        last_processed_ = frame;
        ++warmup_done_;
        // 事件
        if (!fi.valid && fi.diag.m_opt_iter == 0 && frame == ref_frame_)
        {
            addEventLocked("f" + std::to_string(frame) + ": waiting for initialization");
        }
        if (fi.flags & kFlagOptFail)
        {
            addEventLocked("f" + std::to_string(frame) + ": window optimization FAILED");
        }
        if (fi.flags & kFlagMargDrop)
        {
            char buf[160];
            std::snprintf(buf, sizeof(buf), "f%d: margin prior rank drop (eig_max_drop=%.3g, frac=%.3g)",
                          frame, fi.diag.m_marg_eig_max_drop, fi.diag.m_marg_drop_energy_frac);
            addEventLocked(buf);
        }
        if (fi.valid && fi.has_gt && fi.err_pos > 0.5)
        {
            char buf[128];
            std::snprintf(buf, sizeof(buf), "f%d: pos error vs GT %.2f m", frame, fi.err_pos);
            addEventLocked(buf);
        }

        // ---- 断点判定（命中即暂停）----
        auto hit = [&](const std::string &why) {
            bp_hit_ = true;
            bp_msg_ = why;
            bp_hit_frame_ = frame;
            want_work_ = false;
            playing_ = false;
            step_pending_ = false;
            pause_at_ = -1;
            state_ = State::Paused;
            addEventLocked("breakpoint @f" + std::to_string(frame) + ": " + why);
        };
        if (bp_frame_ >= 0 && frame == bp_frame_)
        {
            bp_frame_ = -1;  // 帧断点命中后自动失效
            hit("frame breakpoint");
        }
        else if (bp_every_ > 0 && frame > 0 && frame % bp_every_ == 0)
        {
            hit("every " + std::to_string(bp_every_) + " frames");
        }
        else if (bp_mask_ != 0)
        {
            char b[160];
            if ((bp_mask_ & kBpOptFail) && (fi.flags & kFlagOptFail)) hit("window optimization failed");
            else if ((bp_mask_ & kBpNotValid) && !fi.valid) hit("not initialized yet");
            else if ((bp_mask_ & kBpMargDrop) && (fi.flags & kFlagMargDrop))
            {
                std::snprintf(b, sizeof(b), "margin prior rank drop (eig_max_drop=%.3g frac=%.3g)",
                              fi.diag.m_marg_eig_max_drop, fi.diag.m_marg_drop_energy_frac);
                hit(b);
            }
            else if ((bp_mask_ & kBpOutlier) && fi.diag.m_outlier_removed > 0)
            {
                std::snprintf(b, sizeof(b), "outliers removed: %d", fi.diag.m_outlier_removed);
                hit(b);
            }
            else if ((bp_mask_ & kBpBigReproj) && fi.derived.m_reproj_mean_px > bp_reproj_px_)
            {
                std::snprintf(b, sizeof(b), "mean reproj %.2f px > %.2f px", fi.derived.m_reproj_mean_px,
                              bp_reproj_px_);
                hit(b);
            }
            else if ((bp_mask_ & kBpLowTracks) && fi.derived.m_active < bp_low_tracks_)
            {
                std::snprintf(b, sizeof(b), "tracks %d < %d", fi.derived.m_active, bp_low_tracks_);
                hit(b);
            }
            else if ((bp_mask_ & kBpKeyframe) && fi.diag.m_keyframe)
            {
                hit("keyframe decision");
            }
        }
    }
    publish(snap);
    if (trace_open_) trace_.writeFrame(fi);
    return true;
}

void Session::workerMain()
{
    for (;;)
    {
        bool do_restart = false;
        int restart_begin = 0, restart_stop = -1;
        bool restart_autoplay = false;
        int frame = -1;
        uint64_t gen = 0;
        double pace_dt = 0.0;
        {
            std::unique_lock<std::mutex> lk(mu_);
            cv_.wait(lk, [&] { return quit_ || restart_pending_ || want_work_; });
            if (quit_) return;
            if (restart_pending_)
            {
                restart_pending_ = false;
                do_restart = true;
                restart_begin = restart_begin_;
                restart_stop = restart_stop_after_;
                restart_autoplay = restart_autoplay_;
                gen = gen_;
            }
            else
            {
                if (cursor_ >= run_end_ || !want_work_)
                {
                    if (want_work_ && cursor_ >= run_end_)
                    {
                        want_work_ = false;
                        playing_ = false;
                        state_ = State::Finished;
                    }
                    continue;
                }
                frame = cursor_ + 1;
                gen = gen_;
                if (playing_ && opt_.speed > 0.0)
                {
                    pace_dt = (src_ && frame > 0) ? (src_->timeAt(frame) - src_->timeAt(frame - 1)) : 0.0;
                    pace_dt /= opt_.speed;
                }
            }
        }

        if (do_restart)
        {
            doRestart(restart_begin, restart_stop, restart_autoplay);
            continue;
        }

        const bool ok = processFrame(frame, gen);
        if (!ok)
        {
            std::lock_guard<std::mutex> lk(mu_);
            if (gen == gen_)
            {
                want_work_ = false;
                playing_ = false;
                state_ = State::Paused;
            }
            continue;
        }

        {
            std::lock_guard<std::mutex> lk(mu_);
            if (gen != gen_) continue;
            cursor_ = frame;
            if (pause_at_ >= 0 && cursor_ >= pause_at_)
            {
                want_work_ = false;
                playing_ = false;
                step_pending_ = false;
                state_ = State::Paused;
                pause_at_ = -1;
            }
            else if (step_pending_)
            {
                step_pending_ = false;
                playing_ = false;
                want_work_ = false;
                state_ = State::Paused;
            }
            else if (cursor_ >= run_end_)
            {
                want_work_ = false;
                playing_ = false;
                state_ = State::Finished;
            }
        }

        // 按数据时间戳节流
        if (pace_dt > 0.0)
        {
            const double t_end = WallNow() + pace_dt;
            std::unique_lock<std::mutex> lk(mu_);
            cv_.wait_until(lk, std::chrono::steady_clock::now() +
                                   std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                       std::chrono::duration<double>(std::max(0.0, t_end - WallNow()))),
                           [&] { return quit_ || restart_pending_ || gen != gen_ || !playing_; });
        }
    }
}

}  // namespace vinslab
