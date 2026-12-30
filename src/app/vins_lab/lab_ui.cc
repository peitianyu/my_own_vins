#include "lab_ui.h"

#include <GLFW/glfw3.h>

#define IMGUI_DEFINE_MATH_OPERATORS
#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace vinslab {

namespace {

using Vec2 = Eigen::Vector2d;

const ImU32 kColFeat = IM_COL32(60, 230, 110, 255);      // 有逆深度
const ImU32 kColNoDepth = IM_COL32(250, 210, 60, 220);   // 无逆深度
const ImU32 kColRight = IM_COL32(80, 200, 255, 200);     // 有右目观测
const ImU32 kColBad = IM_COL32(240, 70, 70, 240);        // 重投影误差大
const ImU32 kColHover = IM_COL32(255, 255, 255, 230);
const ImU32 kColSel = IM_COL32(255, 235, 70, 255);
const ImU32 kColPose = IM_COL32(80, 255, 120, 255);
const ImU32 kColGt = IM_COL32(160, 160, 165, 220);
const ImU32 kColWin = IM_COL32(90, 170, 255, 230);
const ImU32 kColBase = IM_COL32(230, 120, 255, 230);
const ImU32 kColFrustum = IM_COL32(80, 255, 120, 150);
const ImU32 kColFlag = IM_COL32(255, 160, 60, 255);

ImVec2 WorldToMap(const Vec3 &p, const ImVec2 &origin, float scale, float pan_x, float pan_y)
{
    return ImVec2(origin.x + pan_x + static_cast<float>(p.x()) * scale,
                  origin.y + pan_y - static_cast<float>(p.y()) * scale);
}

void DrawArrow(ImDrawList *dl, const ImVec2 &a, const ImVec2 &b, ImU32 col, float thick)
{
    dl->AddLine(a, b, col, thick);
    const ImVec2 d(b.x - a.x, b.y - a.y);
    const float l = std::sqrt(d.x * d.x + d.y * d.y);
    if (l < 1e-3f) return;
    const ImVec2 u(d.x / l, d.y / l);
    const ImVec2 n(-u.y, u.x);
    const float hl = std::min(8.0f, l * 0.5f);
    dl->AddTriangleFilled(b, ImVec2(b.x - u.x * hl + n.x * hl * 0.5f, b.y - u.y * hl + n.y * hl * 0.5f),
                          ImVec2(b.x - u.x * hl - n.x * hl * 0.5f, b.y - u.y * hl - n.y * hl * 0.5f), col);
}

}  // namespace

LabApp::LabApp() = default;
LabApp::~LabApp() = default;

bool LabApp::openSeq(const std::string &mav0_dir, const std::string &cfg_dir, std::string *err)
{
    std::snprintf(m_mav0_buf, sizeof(m_mav0_buf), "%s", mav0_dir.c_str());
    return m_session.open(mav0_dir, cfg_dir, err);
}

void LabApp::loadReplay(const std::string &trace_path)
{
    TraceData td;
    std::string err;
    if (!ReadTrace(trace_path, &td, &err))
    {
        std::fprintf(stderr, "[vins_lab] replay load failed: %s\n", err.c_str());
        return;
    }
    m_replay = std::move(td);
    m_replay_mode = true;
    m_replay_idx = 0;
    m_replay_playing = false;
    m_replay_snap.reset();
    m_replay_img_frame = -1;
    m_replay_imgL.reset();
    m_replay_imgR.reset();
    m_replay_src.reset();
    if (!m_replay.seq_dir.empty())
    {
        std::unique_ptr<EurocSource> src(new EurocSource());
        std::string e;
        if (src->open(m_replay.seq_dir, "", &e))
        {
            m_replay_src = std::move(src);
            std::fprintf(stderr, "[vins_lab] replay image source: %s (%d frames)\n",
                         m_replay.seq_dir.c_str(), m_replay_src->numFrames());
        }
        else
        {
            std::fprintf(stderr, "[vins_lab] replay image source unavailable: %s\n", e.c_str());
        }
    }
    if (const char *ri = std::getenv("VINS_LAB_REPLAY_IDX"))
    {
        m_replay_idx = std::max(0, std::min(std::atoi(ri), static_cast<int>(m_replay.frames.size()) - 1));
    }
    m_ui_log.push_back("replay: " + trace_path + " (" + std::to_string(m_replay.frames.size()) + " frames)");
}

void LabApp::loadBaseline(const std::string &trace_path)
{
    TraceData td;
    std::string err;
    if (!ReadTrace(trace_path, &td, &err))
    {
        std::fprintf(stderr, "[vins_lab] baseline load failed: %s\n", err.c_str());
        return;
    }
    m_baseline = std::move(td);
    m_has_baseline = true;
    m_ui_log.push_back("baseline: " + trace_path);
}

void LabApp::exitReplay()
{
    m_replay_mode = false;
    m_replay_snap.reset();
    m_replay_playing = false;
}

void LabApp::destroy()
{
    if (m_tex_l) glDeleteTextures(1, &m_tex_l);
    if (m_tex_r) glDeleteTextures(1, &m_tex_r);
    m_tex_l = m_tex_r = 0;
    m_session.close();
}

void LabApp::uploadOne(uint32_t &tex, const Image &img)
{
    const int w = img.cols(), h = img.rows();
    if (w <= 0 || h <= 0) return;
    m_rgba_buf.resize(static_cast<size_t>(w) * h * 4);
    for (int y = 0; y < h; ++y)
    {
        const vins::uchar *src = img.row(y);
        unsigned char *dst = m_rgba_buf.data() + static_cast<size_t>(y) * w * 4;
        for (int x = 0; x < w; ++x)
        {
            dst[x * 4 + 0] = src[x];
            dst[x * 4 + 1] = src[x];
            dst[x * 4 + 2] = src[x];
            dst[x * 4 + 3] = 255;
        }
    }
    GLuint t = tex;
    if (t == 0)
    {
        glGenTextures(1, &t);
        tex = t;
        glBindTexture(GL_TEXTURE_2D, t);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    }
    glBindTexture(GL_TEXTURE_2D, t);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, m_rgba_buf.data());
}

void LabApp::uploadTextures(const FrameSnapshot &snap)
{
    if (snap.imgL && !snap.imgL->empty()) uploadOne(m_tex_l, *snap.imgL);
    if (snap.imgR && !snap.imgR->empty()) uploadOne(m_tex_r, *snap.imgR);
}

// ============================== 顶栏 ==============================

void LabApp::drawTopBar(const std::shared_ptr<const FrameSnapshot> &snap,
                        const std::vector<FrameInfo> &hist)
{
    const ImGuiViewport *vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->WorkPos);
    ImGui::SetNextWindowSize(ImVec2(vp->WorkSize.x, 96.0f));
    ImGui::Begin("##topbar", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                     ImGuiWindowFlags_NoBringToFrontOnFocus);

    // 第一行：数据集 + 播放控制 + 速度 + 状态
    ImGui::SetNextItemWidth(360.0f);
    ImGui::InputText("##mav0", m_mav0_buf, sizeof(m_mav0_buf));
    ImGui::SameLine();
    if (ImGui::Button("Open"))
    {
        std::string err;
        if (!openSeq(m_mav0_buf, "", &err))
            m_ui_log.push_back("open failed: " + err);
    }
    ImGui::SameLine();
    const auto st = m_session.state();
    if (st == Session::State::Playing)
    {
        if (ImGui::Button("Pause")) m_session.pause();
    }
    else
    {
        if (ImGui::Button("Play")) m_session.play();
    }
    ImGui::SameLine();
    if (ImGui::Button("Step")) m_session.step();
    ImGui::SameLine();
    if (ImGui::Button("Stop")) m_session.stop();
    ImGui::SameLine();
    static const char *kSpeeds[] = {"0.25x", "0.5x", "1x", "2x", "4x", "full"};
    static const double kSpeedVals[] = {0.25, 0.5, 1.0, 2.0, 4.0, 0.0};
    ImGui::SetNextItemWidth(90.0f);
    if (ImGui::Combo("##speed", &m_speed_idx, kSpeeds, IM_ARRAYSIZE(kSpeeds)))
    {
        m_session.setSpeed(kSpeedVals[m_speed_idx]);
    }
    ImGui::SameLine();
    ImGui::SetNextItemWidth(120.0f);
    if (m_session.isOpen())
    {
        int cur = m_session.cursor();
        const int run_end = m_session.runEnd();
        if (ImGui::SliderInt("##cursor", &cur, 0, std::max(0, run_end), "frame %d"))
        {
            m_session.seek(cur);
        }
    }
    ImGui::SameLine();
    ImGui::SetNextItemWidth(280.0f);
    ImGui::InputText("##trace", m_trace_buf, sizeof(m_trace_buf));
    ImGui::SameLine();
    if (ImGui::Button("Set trace"))
    {
        m_session.setTracePath(m_trace_buf);
        m_ui_log.push_back(std::string("trace path: ") + m_trace_buf);
    }

    // 第二行：状态行
    char buf[512];
    const FrameInfo *fi = snap ? &snap->info : nullptr;
    if (fi)
    {
        std::snprintf(buf, sizeof(buf),
                      "f%d t=%.3f dt=%.3f | %s | %s | kf=%d opt=%d/%.3g->%.3g iter=%d | "
                      "tracks=%d depth=%d reproj=%.2fpx huber=%.0f%% | %s | %.1f ms",
                      fi->frame, fi->time, fi->dt, fi->valid ? "OK" : "INIT",
                      (st == Session::State::Playing)   ? "playing"
                      : (st == Session::State::Paused)  ? "paused"
                      : (st == Session::State::Finished) ? "finished"
                                                        : "opened",
                      fi->diag.m_keyframe, fi->diag.m_ok_opt ? 1 : 0, fi->diag.m_init_cost,
                      fi->diag.m_final_cost, fi->diag.m_opt_iter, fi->derived.m_active,
                      fi->derived.m_depth, fi->derived.m_reproj_mean_px, 100.0 * fi->derived.m_huber_frac,
                      fi->has_gt ? (std::to_string(fi->err_pos) + " m err").c_str() : "no gt",
                      fi->process_ms);
    }
    else
    {
        std::snprintf(buf, sizeof(buf), "(no frame)");
    }
    ImGui::TextUnformatted(buf);

    // 第三行：时间轴（事件标记 + 当前游标）
    const ImVec2 tl0 = ImGui::GetCursorScreenPos();
    const float tl_w = ImGui::GetContentRegionAvail().x;
    const float tl_h = 14.0f;
    ImDrawList *dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(tl0, ImVec2(tl0.x + tl_w, tl0.y + tl_h), IM_COL32(30, 30, 34, 255));
    const int n_frames = std::max(1, m_session.numFrames());
    auto frameToX = [&](int f) { return tl0.x + tl_w * (static_cast<float>(f) / std::max(1, n_frames - 1)); };
    if (!hist.empty())
    {
        // 逐帧事件标记：取 history 中最小/最大 frame
        const int f0 = hist.front().frame;
        const int f1 = hist.back().frame;
        const float x0 = frameToX(f0);
        const float x1 = frameToX(f1);
        dl->AddRectFilled(ImVec2(x0, tl0.y), ImVec2(x1, tl0.y + tl_h), IM_COL32(40, 70, 50, 255));
        for (const auto &h : hist)
        {
            const float x = frameToX(h.frame);
            if (h.flags & kFlagOptFail) dl->AddLine(ImVec2(x, tl0.y), ImVec2(x, tl0.y + tl_h), IM_COL32(240, 60, 60, 255));
            else if (h.flags & kFlagMargDrop) dl->AddLine(ImVec2(x, tl0.y), ImVec2(x, tl0.y + tl_h), IM_COL32(255, 160, 60, 255));
            else if (h.flags & kFlagKeyframe) dl->AddLine(ImVec2(x, tl0.y + tl_h * 0.5f), ImVec2(x, tl0.y + tl_h), IM_COL32(120, 200, 255, 200));
        }
    }
    const int cur = m_session.cursor();
    if (cur >= 0)
    {
        const float x = frameToX(cur);
        dl->AddLine(ImVec2(x, tl0.y - 2), ImVec2(x, tl0.y + tl_h + 2), IM_COL32(255, 255, 255, 255), 2.0f);
    }
    ImGui::Dummy(ImVec2(tl_w, tl_h));

    ImGui::End();
}

// ============================== 图像画布 ==============================

void LabApp::drawImageCanvas(const std::shared_ptr<const FrameSnapshot> &snap)
{
    ImGui::BeginChild("##canvas", ImVec2(0, 0), false, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImVec2 avail = ImGui::GetContentRegionAvail();
    avail.x = std::max(64.0f, avail.x);
    avail.y = std::max(64.0f, avail.y);
    ImGui::InvisibleButton("##canvas_btn", avail);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    dl->PushClipRect(p0, ImVec2(p0.x + avail.x, p0.y + avail.y), true);

    if (!snap || (!snap->imgL && !snap->imgR))
    {
        dl->AddText(ImVec2(p0.x + 16, p0.y + 16), IM_COL32(200, 200, 200, 255), "no image (open a EuRoC mav0 dir)");
        dl->PopClipRect();
        ImGui::EndChild();
        return;
    }

    const bool use_right = m_show_right && snap->imgR;
    const Image *img = use_right ? snap->imgR.get() : snap->imgL.get();
    if (!img || img->empty())
    {
        dl->PopClipRect();
        ImGui::EndChild();
        return;
    }
    const float iw = static_cast<float>(img->cols());
    const float ih = static_cast<float>(img->rows());

    if (m_img_fit || m_last_panel_w != avail.x || m_last_panel_h != avail.y)
    {
        m_img_scale = std::min(avail.x / iw, avail.y / ih);
        m_img_pan_x = (avail.x - iw * m_img_scale) * 0.5f;
        m_img_pan_y = (avail.y - ih * m_img_scale) * 0.5f;
        m_img_fit = true;
        m_last_panel_w = avail.x;
        m_last_panel_h = avail.y;
    }

    // 交互：滚轮缩放（以鼠标为中心）、拖拽平移
    const ImGuiIO &io = ImGui::GetIO();
    const bool hovered = ImGui::IsItemHovered();
    if (hovered && io.MouseWheel != 0.0f)
    {
        const float mx = io.MousePos.x - p0.x - m_img_pan_x;
        const float my = io.MousePos.y - p0.y - m_img_pan_y;
        const float old = m_img_scale;
        m_img_scale = std::max(0.1f, m_img_scale * (io.MouseWheel > 0 ? 1.1f : 0.9f));
        m_img_pan_x -= mx * (m_img_scale / old - 1.0f);
        m_img_pan_y -= my * (m_img_scale / old - 1.0f);
        m_img_fit = false;
    }
    if (hovered && ImGui::IsMouseDragging(ImGuiMouseButton_Middle))
    {
        m_img_pan_x += io.MouseDelta.x;
        m_img_pan_y += io.MouseDelta.y;
        m_img_fit = false;
    }

    const ImVec2 tl(p0.x + m_img_pan_x, p0.y + m_img_pan_y);
    const ImVec2 br(tl.x + iw * m_img_scale, tl.y + ih * m_img_scale);
    const uint32_t tex = use_right ? m_tex_r : m_tex_l;
    if (tex) dl->AddImage(static_cast<ImTextureID>(static_cast<uintptr_t>(tex)), tl, br);

    auto toScreen = [&](const Vec2 &uv) {
        return ImVec2(tl.x + static_cast<float>(uv.x()) * m_img_scale, tl.y + static_cast<float>(uv.y()) * m_img_scale);
    };

    // 特征 overlay
    m_hover_feat = -1;
    float best_d = 12.0f;
    if (snap->has_result && m_show_feats && !use_right)
    {
        for (size_t i = 0; i < snap->feats.size(); ++i)
        {
            const FeatureView &f = snap->feats[i];
            const ImVec2 s = toScreen(f.m_uv);
            const bool bad = f.m_reproj_mean_px > 2.0;
            const ImU32 col = bad ? kColBad : (f.m_has_depth ? kColFeat : kColNoDepth);
            if (!m_show_undepth && !f.m_has_depth) continue;
            const float r = f.m_track_len >= 4 ? 3.5f : 2.5f;
            if (f.m_has_depth)
            {
                dl->AddCircleFilled(s, r, col);
            }
            else
            {
                dl->AddCircle(s, r + 1.0f, col, 8, 1.5f);
            }
            if (f.m_has_right) dl->AddCircle(s, r + 3.0f, kColRight, 10, 1.0f);
            if (static_cast<int>(i) == m_selected_feat)
            {
                dl->AddCircle(s, 9.0f, kColSel, 16, 2.0f);
                dl->AddLine(ImVec2(s.x - 12, s.y), ImVec2(s.x + 12, s.y), kColSel, 1.0f);
                dl->AddLine(ImVec2(s.x, s.y - 12), ImVec2(s.x, s.y + 12), kColSel, 1.0f);
            }
            if (hovered)
            {
                const float d = std::sqrt((io.MousePos.x - s.x) * (io.MousePos.x - s.x) +
                                          (io.MousePos.y - s.y) * (io.MousePos.y - s.y));
                if (d < best_d)
                {
                    best_d = d;
                    m_hover_feat = static_cast<int>(i);
                }
            }
        }
    }

    if (hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
    {
        m_selected_feat = m_hover_feat;
    }

    // 画布左上角信息
    {
        char buf[256];
        std::snprintf(buf, sizeof(buf), "%s  %.0fx%.0f  zoom %.2f  feats %d",
                      use_right ? "cam1" : "cam0", iw, ih, m_img_scale,
                      static_cast<int>(snap->feats.size()));
        dl->AddText(ImVec2(p0.x + 8, p0.y + 6), IM_COL32(220, 220, 220, 255), buf);
        // 图例放画布左下角（带半透明底，避免盖住图像内容）
        const float ly = p0.y + avail.y - 24.0f;
        dl->AddRectFilled(ImVec2(p0.x + 4, ly - 4), ImVec2(p0.x + 640, ly + 18),
                          IM_COL32(0, 0, 0, 140));
        dl->AddText(ImVec2(p0.x + 8, ly), kColFeat, "green: has depth");
        dl->AddText(ImVec2(p0.x + 168, ly), kColNoDepth, "yellow: no depth");
        dl->AddText(ImVec2(p0.x + 348, ly), kColRight, "cyan ring: right match");
        dl->AddText(ImVec2(p0.x + 546, ly), kColBad, "red: >2px");
    }

    dl->PopClipRect();
    ImGui::EndChild();
}

// ============================== 右侧面板 ==============================

void LabApp::drawStats(const std::shared_ptr<const FrameSnapshot> &snap)
{
    if (!snap) return;
    const FrameInfo &fi = snap->info;
    const DiagFrame &d = fi.diag;
    const DiagDerived &dv = fi.derived;
    if (ImGui::BeginTable("##stats", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp))
    {
        auto row = [&](const char *k, const std::string &v) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(k);
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(v.c_str());
        };
        char b[128];
        row("frame / t", std::to_string(fi.frame) + " / " + std::to_string(fi.time));
        row("state", fi.valid ? "initialized" : "INITIALIZING");
        std::snprintf(b, sizeof(b), "%.3f %.3f %.3f", fi.pose.t().x(), fi.pose.t().y(), fi.pose.t().z());
        row("pos (m)", b);
        std::snprintf(b, sizeof(b), "%.3f %.3f %.3f", fi.vel.x(), fi.vel.y(), fi.vel.z());
        row("vel (m/s)", b);
        std::snprintf(b, sizeof(b), "%.4f %.4f %.4f", fi.ba.x(), fi.ba.y(), fi.ba.z());
        row("ba", b);
        std::snprintf(b, sizeof(b), "%.5f %.5f %.5f", fi.bg.x(), fi.bg.y(), fi.bg.z());
        row("bg", b);
        row("tracker", "in=" + std::to_string(d.m_input_pts) + " ok=" + std::to_string(d.m_tracked_ok) +
                           " new=" + std::to_string(d.m_new_pts) + " out=" + std::to_string(d.m_out_feats) +
                           " R_ok=" + std::to_string(d.m_right_ok));
        row("tracks/depth", std::to_string(dv.m_active) + " / " + std::to_string(dv.m_depth));
        row("obs hist", "1:" + std::to_string(dv.m_obs1) + " 2:" + std::to_string(dv.m_obs2) + " 3:" +
                            std::to_string(dv.m_obs3) + " 4+:" + std::to_string(dv.m_obs4p));
        row("start0 (marg)", std::to_string(dv.m_start0) + " depth=" + std::to_string(dv.m_start0_depth));
        std::snprintf(b, sizeof(b), "mean=%.2f max=%.2f huber=%.1f%% n=%d", dv.m_reproj_mean_px,
                      dv.m_reproj_max_px, 100.0 * dv.m_huber_frac, dv.m_n_obs_eval);
        row("reproj px", b);
        row("factors/feats", std::to_string(d.m_proj_factors) + " / " + std::to_string(d.m_feats_used));
        row("prior rank", std::to_string(d.m_prior_rank));
        std::snprintf(b, sizeof(b), "%.4g -> %.4g (iter %d, conv %d)", d.m_init_cost, d.m_final_cost,
                      d.m_opt_iter, d.m_opt_conv);
        row("opt cost", b);
        std::snprintf(b, sizeof(b), "eval=%.2f lin=%.2f solve=%.2f", d.m_t_eval, d.m_t_linear, d.m_t_solve);
        row("opt ms", b);
        row("outliers", std::to_string(d.m_outlier_removed));
        row("marg", "feats=" + std::to_string(d.m_marg_feats) + " nd=" + std::to_string(d.m_marg_nd) +
                         " rank=" + std::to_string(d.m_marg_rank) + " ms=" + std::to_string(d.m_t_marg));
        std::snprintf(b, sizeof(b), "eig max=%.3g keep=%.3g drop=%.3g frac=%.3g", d.m_marg_eig_max,
                      d.m_marg_eig_min_keep, d.m_marg_eig_max_drop, d.m_marg_drop_energy_frac);
        row("marg eig", b);
        row("keyframe", (d.m_keyframe ? "YES" : "no") + std::string(" parallax=") + std::to_string(d.m_parallax_px));
        row("kf counts", "last=" + std::to_string(d.m_last_track_num) + " long=" +
                              std::to_string(d.m_long_track_num) + " new=" + std::to_string(d.m_new_feat_num));
        row("pred err", "pos=" + std::to_string(d.m_pred_err_pos) + " vel=" + std::to_string(d.m_pred_err_vel));
        row("process ms", std::to_string(fi.process_ms));
        if (fi.has_gt)
        {
            std::snprintf(b, sizeof(b), "%.3f m (gt step %.3f m, %.2f deg)", fi.err_pos, fi.gt_step, fi.gt_rot_deg);
            row("err vs GT", b);
        }
        ImGui::EndTable();
    }

    // 选中特征详情
    if (m_selected_feat >= 0 && m_selected_feat < static_cast<int>(snap->feats.size()))
    {
        const FeatureView &f = snap->feats[m_selected_feat];
        ImGui::SeparatorText("selected feature");
        ImGui::Text("id=%d  uv=(%.1f, %.1f)  right=%s (%.1f, %.1f)", f.m_id, f.m_uv.x(), f.m_uv.y(),
                    f.m_has_right ? "yes" : "no", f.m_uv_right.x(), f.m_uv_right.y());
        ImGui::Text("depth=%s  inv_depth=%.5f  z=%.2f m", f.m_has_depth ? "yes" : "no", f.m_inv_depth,
                    f.m_depth_m);
        ImGui::Text("track_len=%d  start_slot=%d  reproj_mean=%.2f px", f.m_track_len, f.m_start_frame,
                    f.m_reproj_mean_px);
    }
}

void LabApp::drawCurves(const std::vector<FrameInfo> &hist)
{
    if (hist.empty())
    {
        ImGui::TextUnformatted("(no data yet)");
        return;
    }
    const int n = static_cast<int>(hist.size());
    auto makeSeries = [&](const std::function<double(const FrameInfo &)> &fn) {
        std::vector<float> v(n);
        for (int i = 0; i < n; ++i) v[i] = static_cast<float>(fn(hist[i]));
        return v;
    };
    auto plot = [&](const char *label, const std::vector<float> &v, const char *overlay = nullptr) {
        if (v.empty()) return;
        ImGui::PlotLines(label, v.data(), static_cast<int>(v.size()), 0, overlay,
                         FLT_MAX, FLT_MAX, ImVec2(0, 46));
    };

    plot("tracks", makeSeries([](const FrameInfo &f) { return f.derived.m_active; }));
    plot("depth tracks", makeSeries([](const FrameInfo &f) { return f.derived.m_depth; }));
    plot("reproj mean px", makeSeries([](const FrameInfo &f) { return f.derived.m_reproj_mean_px; }));
    plot("huber frac", makeSeries([](const FrameInfo &f) { return f.derived.m_huber_frac; }));
    plot("opt final cost", makeSeries([](const FrameInfo &f) { return f.diag.m_final_cost; }));
    plot("opt iter", makeSeries([](const FrameInfo &f) { return f.diag.m_opt_iter; }));
    plot("prior rank", makeSeries([](const FrameInfo &f) { return f.diag.m_prior_rank; }));
    plot("marg eig max", makeSeries([](const FrameInfo &f) { return f.diag.m_marg_eig_max; }));
    plot("process ms", makeSeries([](const FrameInfo &f) { return f.process_ms; }));
    plot("t_eval ms", makeSeries([](const FrameInfo &f) { return f.diag.m_t_eval; }));
    plot("t_linear ms", makeSeries([](const FrameInfo &f) { return f.diag.m_t_linear; }));
    plot("parallax px", makeSeries([](const FrameInfo &f) { return f.diag.m_parallax_px; }));
    plot("err vs GT (m)", makeSeries([](const FrameInfo &f) { return f.err_pos; }));
    plot("vel norm", makeSeries([](const FrameInfo &f) { return f.vel.norm(); }));
    plot("ba norm", makeSeries([](const FrameInfo &f) { return f.ba.norm(); }));
    plot("bg norm", makeSeries([](const FrameInfo &f) { return f.bg.norm(); }));
}

void LabApp::drawEvents()
{
    const auto events = m_session.events();
    if (ImGui::SmallButton("clear")) m_session.clearEvents();
    ImGui::SameLine();
    ImGui::Text("events: %d", static_cast<int>(events.size()));
    ImGui::BeginChild("##events", ImVec2(0, 0), true);
    for (const auto &e : events)
    {
        ImGui::TextUnformatted(e.c_str());
    }
    for (const auto &e : m_ui_log)
    {
        ImGui::TextUnformatted(("[ui] " + e).c_str());
    }
    ImGui::EndChild();
}

void LabApp::drawParamsTab()
{
    if (!m_params_init)
    {
        m_params = m_session.options();
        m_params_init = true;
    }
    ImGui::TextUnformatted("VioConfig 参数（改完点 Apply：重建 VioLogic 从游标重跑）");
    ImGui::Separator();
    bool changed = false;
    changed |= ImGui::SliderInt("window_size", &m_params.window_size, 2, 16);
    changed |= ImGui::SliderInt("init_frames", &m_params.init_frames, 3, 16);
    changed |= ImGui::SliderInt("max_iter", &m_params.max_solver_iter, 1, 20);
    changed |= ImGui::SliderFloat("sigma_px", reinterpret_cast<float *>(&m_params.sigma_px), 0.5f, 5.0f, "%.2f");
    changed |= ImGui::SliderInt("min_obs_for_factor", &m_params.min_obs_for_factor, 2, 6);
    changed |= ImGui::SliderFloat("outlier_thresh_px", reinterpret_cast<float *>(&m_params.outlier_thresh_px), 1.0f, 8.0f, "%.2f");
    changed |= ImGui::SliderFloat("keyframe_parallax_px", reinterpret_cast<float *>(&m_params.keyframe_parallax_px), 2.0f, 40.0f, "%.1f");
    changed |= ImGui::SliderInt("tracker max_cnt", &m_params.tracker_max_cnt, 40, 400);
    changed |= ImGui::SliderFloat("tracker min_dist", reinterpret_cast<float *>(&m_params.tracker_min_dist), 5.0f, 80.0f, "%.1f");
    changed |= ImGui::SliderInt("lk_levels", &m_params.tracker_lk_levels, 1, 5);
    changed |= ImGui::SliderInt("lk_win", &m_params.tracker_lk_win, 9, 41);
    changed |= ImGui::Checkbox("flow_back", &m_params.tracker_flow_back);
    changed |= ImGui::SliderInt("warmup (seek)", &m_params.warmup, 0, 300);
    if (changed) m_params_dirty = true;
    if (ImGui::Button("Apply & re-sim from cursor"))
    {
        m_session.applyConfig(m_params);
        m_params_dirty = false;
    }
    ImGui::SameLine();
    if (ImGui::Button("Reset"))
    {
        m_params = m_session.options();
        m_params_dirty = false;
    }
    if (m_params_dirty) ImGui::TextColored(ImVec4(1, 0.7f, 0.2f, 1), "dirty - press Apply");
}

void LabApp::drawSimTab()
{
    // ---- 仿真控制（从游标重跑 + warmup）----
    ImGui::SeparatorText("simulation");
    ImGui::TextUnformatted("从游标重跑：重建 VioLogic，先喂 warmup 帧重新初始化，再跑到结尾/断点");
    static int warmup_ui = 0;
    if (ImGui::IsWindowAppearing()) warmup_ui = m_session.options().warmup;
    ImGui::SliderInt("warmup", &warmup_ui, 0, 300);
    if (ImGui::Button("Sim from cursor (play)"))
    {
        m_session.setWarmup(warmup_ui);
        m_session.simFromCursor(true);
        m_ui_log.push_back("sim from cursor (warmup=" + std::to_string(warmup_ui) + ")");
    }
    ImGui::SameLine();
    if (ImGui::Button("Sim & pause"))
    {
        m_session.setWarmup(warmup_ui);
        m_session.seek(std::max(0, m_session.cursor()));
    }
    ImGui::SameLine();
    if (ImGui::Button("Clear events")) m_session.clearEvents();

    // ---- 断点 ----
    ImGui::SeparatorText("breakpoints");
    if (!m_bp_init)
    {
        m_bp_frame_ui = m_session.bpFrame();
        m_bp_mask_ui = m_session.bpConds();
        m_bp_every_ui = m_session.bpEveryN();
        m_bp_reproj_ui = static_cast<float>(m_session.bpReprojPx());
        m_bp_tracks_ui = m_session.bpLowTracks();
        m_bp_init = true;
    }
    ImGui::InputInt("frame", &m_bp_frame_ui);
    ImGui::SameLine();
    if (ImGui::Button("set")) m_session.setBpFrame(m_bp_frame_ui);
    ImGui::SameLine();
    if (ImGui::Button("clear"))
    {
        m_bp_frame_ui = -1;
        m_session.setBpFrame(-1);
    }
    ImGui::InputInt("every N frames", &m_bp_every_ui);
    auto bit = [&](const char *label, unsigned flag) {
        bool on = (m_bp_mask_ui & flag) != 0;
        if (ImGui::Checkbox(label, &on))
        {
            m_bp_mask_ui = on ? (m_bp_mask_ui | flag) : (m_bp_mask_ui & ~flag);
        }
    };
    bit("window optimization failed", kBpOptFail);
    bit("not initialized yet", kBpNotValid);
    bit("outliers removed", kBpOutlier);
    bit("margin prior rank drop", kBpMargDrop);
    bit("keyframe decision", kBpKeyframe);
    bit("mean reproj >", kBpBigReproj);
    ImGui::SameLine();
    ImGui::SetNextItemWidth(80.0f);
    ImGui::InputFloat("px", &m_bp_reproj_ui);
    bit("tracks <", kBpLowTracks);
    ImGui::SameLine();
    ImGui::SetNextItemWidth(80.0f);
    ImGui::InputInt("##bp_tracks", &m_bp_tracks_ui);
    if (ImGui::Button("Apply breakpoints"))
    {
        m_session.setBpFrame(m_bp_frame_ui);
        m_session.setBpConds(m_bp_mask_ui, m_bp_every_ui, m_bp_reproj_ui, m_bp_tracks_ui);
        m_ui_log.push_back("breakpoints applied");
    }
    ImGui::SameLine();
    if (ImGui::Button("Clear hit")) m_session.clearBpHit();

    std::string reason;
    int bf = -1;
    if (m_session.bpHit(&reason, &bf))
    {
        ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.2f, 1.0f), "BREAKPOINT HIT @f%d: %s", bf, reason.c_str());
    }
    else
    {
        ImGui::TextDisabled("no breakpoint hit");
    }
}

void LabApp::drawRightPanel(const std::shared_ptr<const FrameSnapshot> &snap,
                            const std::vector<FrameInfo> &hist)
{
    if (!m_init_tab_done)
    {
        if (const char *t = std::getenv("VINS_LAB_TAB")) m_init_tab = std::atoi(t);
        m_init_tab_done = true;
    }
    auto tab_flags = [&](int idx) -> ImGuiTabItemFlags {
        return (idx == m_init_tab) ? ImGuiTabItemFlags_SetSelected : 0;
    };
    ImGui::BeginChild("##right", ImVec2(0, 0), false);
    if (ImGui::BeginTabBar("##right_tabs"))
    {
        if (ImGui::BeginTabItem("Frame", nullptr, tab_flags(0)))
        {
            drawStats(snap);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Curves", nullptr, tab_flags(1)))
        {
            drawCurves(hist);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Events", nullptr, tab_flags(2)))
        {
            drawEvents();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Sim", nullptr, tab_flags(3)))
        {
            drawSimTab();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("View", nullptr, tab_flags(4)))
        {
            ImGui::SeparatorText("image overlay");
            ImGui::Checkbox("show right image (cam1)", &m_show_right);
            ImGui::Checkbox("show features", &m_show_feats);
            ImGui::Checkbox("show features without depth", &m_show_undepth);
            ImGui::SeparatorText("map");
            ImGui::Checkbox("show GT", &m_show_map_gt);
            ImGui::Checkbox("show window states", &m_show_map_window);
            ImGui::Checkbox("show feature 3D points", &m_show_map_points);
            if (m_has_baseline) ImGui::Checkbox("show baseline", &m_show_map_baseline);
            ImGui::SeparatorText("replay / baseline");
            ImGui::Text("baseline loaded: %s", m_has_baseline ? "yes" : "no");
            ImGui::Text("replay loaded: %s (%d frames)", m_replay_mode ? "yes" : "no",
                        static_cast<int>(m_replay.frames.size()));
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Params", nullptr, tab_flags(5)))
        {
            drawParamsTab();
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    ImGui::EndChild();
}

// ============================== 2D 地图 ==============================

void LabApp::drawMapPanel(const std::shared_ptr<const FrameSnapshot> &snap,
                          const std::vector<FrameInfo> &hist)
{
    ImGui::BeginChild("##map", ImVec2(0, 0), false, ImGuiWindowFlags_NoScrollbar);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImVec2 avail = ImGui::GetContentRegionAvail();
    avail.x = std::max(64.0f, avail.x);
    avail.y = std::max(64.0f, avail.y);
    ImGui::InvisibleButton("##map_btn", avail);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    dl->PushClipRect(p0, ImVec2(p0.x + avail.x, p0.y + avail.y), true);
    dl->AddRectFilled(p0, ImVec2(p0.x + avail.x, p0.y + avail.y), IM_COL32(18, 18, 22, 255));

    // 自动 fit：按轨迹 + GT + baseline 包围盒
    if (m_map_fit || m_map_follow || m_last_map_w != avail.x || m_last_map_h != avail.y)
    {
        double minx = 1e9, maxx = -1e9, miny = 1e9, maxy = -1e9;
        int cnt = 0;
        auto addPt = [&](const Vec3 &p) {
            minx = std::min<double>(minx, p.x());
            maxx = std::max<double>(maxx, p.x());
            miny = std::min<double>(miny, p.y());
            maxy = std::max<double>(maxy, p.y());
            ++cnt;
        };
        for (const auto &h : hist)
        {
            if (h.valid) addPt(h.pose.t());
            if (h.has_gt) addPt(h.gt_p);
        }
        if (m_has_baseline)
            for (const auto &f : m_baseline.frames)
                if (f.valid) addPt(f.pose.t());
        if (cnt > 0)
        {
            const double cx = 0.5 * (minx + maxx), cy = 0.5 * (miny + maxy);
            const double spanx = std::max(0.5, maxx - minx), spany = std::max(0.5, maxy - miny);
            const float s = static_cast<float>(std::min(avail.x * 0.8 / spanx, avail.y * 0.8 / spany));
            m_map_scale = std::max(1.0f, s);
            m_map_pan_x = avail.x * 0.5f - static_cast<float>(cx) * m_map_scale;
            m_map_pan_y = avail.y * 0.5f + static_cast<float>(cy) * m_map_scale;
        }
        m_map_fit = false;
        m_last_map_w = avail.x;
        m_last_map_h = avail.y;
    }

    const ImGuiIO &io = ImGui::GetIO();
    const bool hovered = ImGui::IsItemHovered();
    if (hovered && io.MouseWheel != 0.0f)
    {
        m_map_scale = std::max(1.0f, m_map_scale * (io.MouseWheel > 0 ? 1.15f : 0.87f));
        m_map_follow = false;
    }
    if (hovered && ImGui::IsMouseDragging(ImGuiMouseButton_Middle))
    {
        m_map_pan_x += io.MouseDelta.x;
        m_map_pan_y += io.MouseDelta.y;
        m_map_follow = false;
    }

    auto W2M = [&](const Vec3 &p) { return WorldToMap(p, p0, m_map_scale, m_map_pan_x, m_map_pan_y); };

    // GT 轨迹
    if (m_show_map_gt)
    {
        bool have_prev = false;
        ImVec2 prev;
        for (const auto &h : hist)
        {
            if (!h.has_gt) continue;
            const ImVec2 cur = W2M(h.gt_p);
            if (have_prev) dl->AddLine(prev, cur, kColGt, 1.5f);
            prev = cur;
            have_prev = true;
        }
    }
    // baseline 轨迹
    if (m_has_baseline && m_show_map_baseline)
    {
        bool have_prev = false;
        ImVec2 prev;
        for (const auto &f : m_baseline.frames)
        {
            if (!f.valid) continue;
            const ImVec2 cur = W2M(f.pose.t());
            if (have_prev) dl->AddLine(prev, cur, kColBase, 1.2f);
            prev = cur;
            have_prev = true;
        }
    }
    // 估计轨迹
    {
        bool have_prev = false;
        ImVec2 prev;
        for (const auto &h : hist)
        {
            if (!h.valid) continue;
            const ImVec2 cur = W2M(h.pose.t());
            if (have_prev) dl->AddLine(prev, cur, kColPose, 2.0f);
            prev = cur;
            have_prev = true;
        }
    }

    // 当前帧：位姿箭头 + 滑窗状态 + 特征点
    if (snap && snap->has_result && snap->info.valid)
    {
        const Pose3D &T = snap->info.pose;
        const ImVec2 c = W2M(T.t());
        // 朝向：body x 轴投影
        const Vec3 xw = T.R() * Vec3(1, 0, 0);
        const ImVec2 tip = W2M(T.t() + xw * 0.5);
        DrawArrow(dl, c, tip, kColPose, 2.5f);

        if (m_show_map_window)
        {
            for (const auto &ws : snap->window)
            {
                if (!ws.m_valid) continue;
                const ImVec2 w = W2M(ws.m_pose.t());
                dl->AddCircle(w, 4.0f, kColWin, 12, 1.5f);
                const Vec3 xw2 = ws.m_pose.R() * Vec3(1, 0, 0);
                DrawArrow(dl, w, W2M(ws.m_pose.t() + xw2 * 0.25), kColWin, 1.2f);
            }
        }

        // 特征 3D 点（有逆深度）：像素 -> MEI 反投影 -> host 相机系 -> body -> world
        if (m_show_map_points)
        {
            const VinsCalib &cal = m_session.calib();
            vins::Mei cam0(cal.cam0, cal.width, cal.height);
            for (const auto &f : snap->feats)
            {
                if (!f.m_has_depth) continue;
                const int slot = f.m_start_frame;
                if (slot < 0 || slot >= static_cast<int>(snap->window.size())) continue;
                Vec3 ray;
                if (!cam0.liftProjective(f.m_uv, ray)) continue;
                if (std::abs(ray.z()) < 1e-6) continue;
                const Vec3 P_cam = (ray / ray.z()) / f.m_inv_depth;
                const Pose3D &Twb = snap->window[slot].m_pose;
                const Vec3 P_w = Twb.R() * (cal.T_b_c0.R() * P_cam + cal.T_b_c0.t()) + Twb.t();
                const ImVec2 sp = W2M(P_w);
                dl->AddCircleFilled(sp, 2.0f, IM_COL32(90, 180, 255, 200));
            }
        }
    }

    // 图例
    {
        const float lx = p0.x + 10.0f, ly = p0.y + 8.0f;
        dl->AddText(ImVec2(lx, ly), kColPose, "green: estimate");
        dl->AddText(ImVec2(lx, ly + 16), kColGt, "gray: GT");
        if (m_has_baseline) dl->AddText(ImVec2(lx, ly + 32), kColBase, "magenta: baseline");
        dl->AddText(ImVec2(lx, ly + 48), kColWin, "blue: window states");
        char buf[128];
        std::snprintf(buf, sizeof(buf), "scale %.1f px/m  (wheel zoom, middle-drag pan)", m_map_scale);
        dl->AddText(ImVec2(p0.x + 10, p0.y + avail.y - 20), IM_COL32(180, 180, 180, 255), buf);
    }

    dl->PopClipRect();
    ImGui::EndChild();
}

// ============================== 回放顶栏 ==============================

void LabApp::drawReplayTopBar(const std::shared_ptr<const FrameSnapshot> &snap)
{
    const ImGuiViewport *vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->WorkPos);
    ImGui::SetNextWindowSize(ImVec2(vp->WorkSize.x, 80.0f));
    ImGui::Begin("##replay_topbar", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                     ImGuiWindowFlags_NoBringToFrontOnFocus);
    const int n = static_cast<int>(m_replay.frames.size());
    if (ImGui::Button(m_replay_playing ? "Pause" : "Play")) m_replay_playing = !m_replay_playing;
    ImGui::SameLine();
    if (ImGui::Button("Exit replay")) exitReplay();
    ImGui::SameLine();
    ImGui::SetNextItemWidth(400.0f);
    ImGui::SliderInt("##rframe", &m_replay_idx, 0, std::max(0, n - 1), "frame %d");
    ImGui::SameLine();
    static const char *kSpeeds[] = {"0.25x", "0.5x", "1x", "2x", "4x", "full"};
    static const double kSpeedVals[] = {0.25, 0.5, 1.0, 2.0, 4.0, 0.0};
    ImGui::SetNextItemWidth(90.0f);
    if (ImGui::Combo("##rspeed", &m_replay_speed_idx, kSpeeds, IM_ARRAYSIZE(kSpeeds)))
        m_replay_speed = kSpeedVals[m_replay_speed_idx];
    ImGui::SameLine();
    ImGui::Text("replay %d/%d  seq=%s", m_replay_idx + 1, n, m_replay.seq_dir.c_str());
    if (snap)
    {
        const FrameInfo &fi = snap->info;
        ImGui::Text("f%d t=%.3f | %s | kf=%d opt=%d iter=%d | tracks=%d depth=%d reproj=%.2fpx | %.1f ms",
                    fi.frame, fi.time, fi.valid ? "OK" : "INIT", fi.diag.m_keyframe,
                    fi.diag.m_ok_opt ? 1 : 0, fi.diag.m_opt_iter, fi.derived.m_active, fi.derived.m_depth,
                    fi.derived.m_reproj_mean_px, fi.process_ms);
    }
    ImGui::End();
}

// ============================== 主 draw ==============================

void LabApp::draw()
{
    // 截图：等若干帧让 UI 稳定
    if (!m_shot_path.empty() && !m_shot_done)
    {
        ++m_shot_wait;
        if (m_shot_wait >= m_shot_at) m_shot_done = true;
    }

    std::shared_ptr<const FrameSnapshot> snap;
    std::vector<FrameInfo> hist;
    if (m_replay_mode)
    {
        // 回放时钟
        if (m_replay_playing)
        {
            const double now = ImGui::GetTime();
            static double last = 0.0;
            const double dt = now - last;
            last = now;
            const int n = static_cast<int>(m_replay.frames.size());
            if (n > 0 && m_replay_idx < n - 1)
            {
                const double t0 = m_replay.frames[m_replay_idx].time;
                const double t1 = m_replay.frames[m_replay_idx + 1].time;
                const double data_dt = std::max(0.0, t1 - t0);
                m_replay_acc += dt * (m_replay_speed > 0 ? m_replay_speed : 1e9);
                if (m_replay_acc >= data_dt)
                {
                    m_replay_acc = 0.0;
                    ++m_replay_idx;
                }
            }
        }
        m_replay_idx = std::max(0, std::min(m_replay_idx, static_cast<int>(m_replay.frames.size()) - 1));
        hist = m_replay.frames;
        auto s = std::make_shared<FrameSnapshot>();
        if (!hist.empty())
        {
            s->frame = hist[m_replay_idx].frame;
            s->time = hist[m_replay_idx].time;
            s->info = hist[m_replay_idx];
            s->has_result = true;
            s->serial = static_cast<uint64_t>(m_replay_idx) + 1;
            // 回放也能看图像（trace 头 seq 路径可读时）
            if (m_replay_src && s->frame != m_replay_img_frame)
            {
                StereoFrame sf;
                if (m_replay_src->load(s->frame, &sf))
                {
                    m_replay_imgL = std::make_shared<Image>(sf.L);
                    m_replay_imgR = sf.has_right ? std::make_shared<Image>(sf.R) : nullptr;
                    m_replay_img_frame = s->frame;
                }
            }
            s->imgL = m_replay_imgL;
            s->imgR = m_replay_imgR;
        }
        m_replay_snap = s;
        snap = s;
        if (snap && snap->serial != m_tex_serial && (snap->imgL || snap->imgR))
        {
            uploadTextures(*snap);
            m_tex_serial = snap->serial;
        }
        drawReplayTopBar(snap);
    }
    else
    {
        snap = m_session.snapshot();
        hist = m_session.history();
        if (snap && snap->serial != m_tex_serial)
        {
            uploadTextures(*snap);
            m_tex_serial = snap->serial;
        }
        drawTopBar(snap, hist);
    }

    // 布局：顶栏 96（回放 80） + 地图 260 + 主体
    const ImGuiViewport *vp = ImGui::GetMainViewport();
    const float top_h = m_replay_mode ? 80.0f : 96.0f;
    const float map_h = 260.0f;
    const float body_y = vp->WorkPos.y + top_h;
    const float body_h = std::max(100.0f, vp->WorkSize.y - top_h - map_h);

    ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x, body_y));
    ImGui::SetNextWindowSize(ImVec2(vp->WorkSize.x * 0.66f, body_h));
    ImGui::Begin("##canvas_win", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                     ImGuiWindowFlags_NoBringToFrontOnFocus);
    drawImageCanvas(snap);
    ImGui::End();

    ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + vp->WorkSize.x * 0.66f, body_y));
    ImGui::SetNextWindowSize(ImVec2(vp->WorkSize.x * 0.34f, body_h));
    ImGui::Begin("##right_win", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                     ImGuiWindowFlags_NoBringToFrontOnFocus);
    drawRightPanel(snap, hist);
    ImGui::End();

    ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x, body_y + body_h));
    ImGui::SetNextWindowSize(ImVec2(vp->WorkSize.x, map_h));
    ImGui::Begin("##map_win", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                     ImGuiWindowFlags_NoBringToFrontOnFocus);
    drawMapPanel(snap, hist);
    ImGui::End();
}

}  // namespace vinslab
