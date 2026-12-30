#ifndef __VINS_LAB_LAB_UI_H__
#define __VINS_LAB_LAB_UI_H__

// VINS Lab 的 imgui 界面：
//   - 顶栏：数据集、播放/暂停/单步/停止、速度、时间轴（事件标记）、状态行
//   - 图像画布：左/右目、缩放/平移、特征 overlay（深度/无深度/右目匹配/离群/轨迹长度）、hover/选中
//   - 右侧：帧统计、曲线、事件日志、参数面板
//   - 底部：2D 俯视地图（轨迹/GT/滑窗状态/当前位姿 FOV）
//   - 回放（--replay）与 baseline 对照（--baseline）

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "session.h"

namespace vinslab {

class LabApp {
  public:
    LabApp();
    ~LabApp();

    bool openSeq(const std::string &mav0_dir, const std::string &cfg_dir = std::string(),
                 std::string *err = nullptr);
    Session &session() { return m_session; }

    void loadReplay(const std::string &trace_path);
    void loadBaseline(const std::string &trace_path);
    void exitReplay();
    bool replayMode() const { return m_replay_mode; }

    // 截图（GUI 模式下用于验证/回归）
    void setShot(const std::string &path, int at_frame) { m_shot_path = path; m_shot_at = at_frame; }
    bool shotDone() const { return m_shot_done; }
    void clearShot() { m_shot_done = false; m_shot_path.clear(); }
    const std::string &shotPath() const { return m_shot_path; }
    bool quitRequested() const { return m_quit; }

    void destroy();
    void draw();

  private:
    void drawTopBar(const std::shared_ptr<const FrameSnapshot> &snap,
                    const std::vector<FrameInfo> &hist);
    void drawReplayTopBar(const std::shared_ptr<const FrameSnapshot> &snap);
    void drawImageCanvas(const std::shared_ptr<const FrameSnapshot> &snap);
    void drawRightPanel(const std::shared_ptr<const FrameSnapshot> &snap,
                        const std::vector<FrameInfo> &hist);
    void drawMapPanel(const std::shared_ptr<const FrameSnapshot> &snap,
                      const std::vector<FrameInfo> &hist);
    void uploadTextures(const FrameSnapshot &snap);
    void uploadOne(uint32_t &tex, const Image &img);
    void drawCurves(const std::vector<FrameInfo> &hist);
    void drawStats(const std::shared_ptr<const FrameSnapshot> &snap);
    void drawEvents();
    void drawParamsTab();
    void drawSimTab();

    Session m_session;

    // 顶栏输入
    char m_mav0_buf[512] = {};
    char m_trace_buf[512] = {};
    bool m_trace_apply = false;
    int m_speed_idx = 2;  // 1x

    // overlay 开关
    bool m_show_right = false;
    bool m_show_feats = true;
    bool m_show_undepth = true;
    bool m_show_reproj_color = true;
    bool m_show_map_gt = true;
    bool m_show_map_window = true;
    bool m_show_map_points = true;
    bool m_show_map_frustum = true;

    // 图像画布状态
    float m_img_scale = 1.0f;
    float m_img_pan_x = 0.0f, m_img_pan_y = 0.0f;
    bool m_img_fit = true;
    float m_last_panel_w = -1.0f, m_last_panel_h = -1.0f;

    // 地图画布状态
    float m_map_scale = 1.0f;
    float m_map_pan_x = 0.0f, m_map_pan_y = 0.0f;
    bool m_map_fit = true;
    bool m_map_follow = true;
    float m_last_map_w = -1.0f, m_last_map_h = -1.0f;

    // 选中/悬停
    int m_hover_feat = -1;
    int m_selected_feat = -1;

    int m_init_tab = 0;          // 初始选中的右侧 tab（VINS_LAB_TAB 环境变量，便于截图/验证）
    bool m_init_tab_done = false;

    // 断点面板输入
    int m_bp_frame_ui = -1;
    unsigned m_bp_mask_ui = 0;
    int m_bp_every_ui = 0;
    float m_bp_reproj_ui = 2.0f;
    int m_bp_tracks_ui = 40;
    bool m_bp_init = false;

    // 参数面板
    Session::Options m_params;
    bool m_params_init = false;
    bool m_params_dirty = false;

    // 回放 / baseline
    bool m_replay_mode = false;
    TraceData m_replay;
    int m_replay_idx = 0;
    bool m_replay_playing = false;
    double m_replay_speed = 1.0;
    int m_replay_speed_idx = 2;
    double m_replay_acc = 0.0;
    std::shared_ptr<FrameSnapshot> m_replay_snap;
    std::unique_ptr<EurocSource> m_replay_src;   // 回放时按 trace 头的 seq 路径加载图像（可选）
    int m_replay_img_frame = -1;
    std::shared_ptr<Image> m_replay_imgL, m_replay_imgR;
    TraceData m_baseline;
    bool m_has_baseline = false;
    bool m_show_map_baseline = true;

    std::vector<std::string> m_ui_log;

    // 纹理
    uint32_t m_tex_l = 0, m_tex_r = 0;
    uint64_t m_tex_serial = 0;
    std::vector<unsigned char> m_rgba_buf;

    // 截图
    std::string m_shot_path;
    int m_shot_at = 30;
    bool m_shot_done = false;
    bool m_quit = false;
    int m_shot_wait = 0;
};

}  // namespace vinslab

#endif  // __VINS_LAB_LAB_UI_H__
