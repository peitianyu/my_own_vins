#ifndef __VINS_LAB_SESSION_H__
#define __VINS_LAB_SESSION_H__

// VINS Lab 的 Session（GUI 无关；可无头运行）。
//
// 职责：
//   - 持有 EuRoC 数据源与 VioLogic（worker 线程独占）
//   - 播放时钟：按数据时间戳 × speed 推进（speed<=0 不限速），不追帧不丢帧
//   - 状态机：Idle -> Opened -> Playing <-> Paused -> Finished
//   - seek / 从游标重跑（带 warmup，重建 VioLogic 从 warmup 起点重新初始化）
//   - 每帧构建 FrameSnapshot（GUI 只读最新）与 FrameInfo（history / trace）
//   - 可选写帧级 trace
//
// 线程模型：GUI 线程只调公开方法并读 snapshot()/history()/events()（内部加锁）；
//           一个后台 worker 线程负责 load -> FeedImu/FeedImage -> build -> publish -> pace。

#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "logic/vio_logic/vio_logic.h"
#include "data_source.h"
#include "snapshot.h"
#include "trace.h"

namespace vinslab {

class Session {
  public:
    enum class State { Idle, Opened, Playing, Paused, Finished };

    struct Options {
        // VioConfig 相关
        int window_size = 10;
        int init_frames = 11;
        int max_solver_iter = 8;
        double sigma_px = 1.5;
        int min_obs_for_factor = 4;
        double outlier_thresh_px = 3.7;
        double keyframe_parallax_px = 10.0;
        int tracker_max_cnt = 150;
        double tracker_min_dist = 30.0;
        double tracker_quality = 0.01;
        int tracker_lk_levels = 3;
        int tracker_lk_win = 21;
        int tracker_lk_max_iter = 30;
        bool tracker_flow_back = true;
        double tracker_fb_thresh = 0.5;
        // 播放/运行
        double speed = 1.0;      // <=0 不限速
        int warmup = 0;          // seek/重跑时向前多喂多少帧（重建 VioLogic 并重新初始化）
        int max_frames = -1;     // >0 只用到前 max_frames 帧
        std::string trace_path;  // 非空则写 trace CSV
    };

    Session();
    explicit Session(const Options &opt);
    ~Session();
    Session(const Session &) = delete;
    Session &operator=(const Session &) = delete;

    // ---- 打开 / 关闭 ----
    bool open(const std::string &mav0_dir, const std::string &cfg_dir = std::string(),
              std::string *err = nullptr);
    void close();
    bool isOpen() const;

    // ---- 控制（GUI 线程调用）----
    void play();
    void pause();
    void togglePlay();
    void step();
    void stop();
    void seek(int frame);          // 重建 VioLogic，从 frame-warmup 重跑到 frame 后暂停
    void simFromCursor(bool autoplay = true);  // 从游标（含 warmup）重跑，可自动播放

    // ---- 断点（worker 每帧判定，命中后暂停并记录原因）----
    void setBpFrame(int frame);              // <0 清除；命中后自动失效
    void setBpConds(unsigned flag_mask, int every_n, double reproj_px, int low_tracks);
    int bpFrame() const;
    unsigned bpConds() const;
    int bpEveryN() const;
    double bpReprojPx() const;
    int bpLowTracks() const;
    bool bpHit(std::string *reason, int *frame) const;  // 仅查询（不清除）
    void clearBpHit();
    void setSpeed(double speed);
    void setMaxFrames(int n);
    void setWarmup(int w);
    void setTracePath(const std::string &path);
    void applyConfig(const Options &opt);  // 改参数：从游标重跑

    // ---- 状态（线程安全）----
    State state() const;
    int cursor() const;
    int numFrames() const;
    int runEnd() const;
    double speed() const;
    std::shared_ptr<const FrameSnapshot> snapshot() const;
    std::vector<FrameInfo> history() const;
    std::vector<std::string> events() const;
    void clearEvents();
    std::string lastError() const;
    Options options() const;
    int refFrame() const;      // 轨迹/GT 参考帧（重喂起点）
    const VinsCalib &calib() const { return m_calib; }
    bool hasGt() const { return m_has_gt; }
    std::string seqDir() const;
    double lastProcessMs() const;
    double warmupProgress() const;  // 0..1（重跑进度）
    int warmupDone() const;
    int warmupTotal() const;

  private:
    void workerMain();
    void doRestart(int begin, int stop_after, bool autoplay);
    void resetLogic(int begin);
    bool processFrame(int frame, uint64_t gen);
    std::shared_ptr<FrameSnapshot> makePreview(int frame);
    void publish(std::shared_ptr<FrameSnapshot> snap);
    void addEventLocked(const std::string &msg);
    void requestRestart(int begin, int stop_after, bool autoplay);

    mutable std::mutex mu_;
    mutable std::mutex source_mu_;
    std::condition_variable cv_;
    Options opt_;

    std::unique_ptr<EurocSource> src_;
    VinsCalib m_calib;
    bool m_has_gt = false;
    bool m_open = false;
    std::string m_seq_dir;

    // 线程
    std::thread worker_;
    bool quit_ = false;

    // 状态（mu_ 保护）
    uint64_t gen_ = 1;
    State state_ = State::Idle;
    int cursor_ = -1;
    int run_end_ = -1;
    int pause_at_ = -1;
    bool want_work_ = false;
    bool playing_ = false;
    bool step_pending_ = false;
    bool restart_pending_ = false;
    int restart_begin_ = 0;
    int restart_stop_after_ = -1;
    bool restart_autoplay_ = false;
    std::shared_ptr<const FrameSnapshot> latest_;
    std::vector<FrameInfo> history_;
    std::vector<std::string> events_;
    std::string err_;
    double last_process_ms_ = 0.0;
    // 断点
    int bp_frame_ = -1;
    unsigned bp_mask_ = 0;
    int bp_every_ = 0;
    double bp_reproj_px_ = 2.0;
    int bp_low_tracks_ = 40;
    bool bp_hit_ = false;
    std::string bp_msg_;
    int bp_hit_frame_ = -1;
    int ref_frame_ = 0;
    int warmup_done_ = 0, warmup_total_ = 0;
    uint64_t snap_serial_ = 0;

    // worker 独占
    std::unique_ptr<vins::VioLogic> logic_;
    size_t imu_idx_ = 0;
    TraceWriter trace_;
    bool trace_open_ = false;
    std::string trace_path_tried_;
    bool has_prev_gt_ = false;
    Pose3D prev_gt_;
    double prev_gt_t_ = 0.0;
    // GT 对齐：VIO 世界系由首帧加速度重力对齐决定（非首帧 body 系），
    // 所以 world <- GT 变换 = T_w_b(ref) * T_RS(ref)^-1
    Pose3D gt_ref_pose_;      // ref 帧的 GT 位姿 T_RS(ref)
    Pose3D T_w_gt_;           // world <- GT 参考系
    bool has_gt_align_ = false;
    int last_processed_ = -2;
    double last_frame_t_ = -1.0;

    static double WallNow();
};

}  // namespace vinslab

#endif  // __VINS_LAB_SESSION_H__
