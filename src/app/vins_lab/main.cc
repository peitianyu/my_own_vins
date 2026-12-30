// VINS Lab：VIO 回放 / 仿真 / 可视化评测工具（imgui + GLFW + OpenGL3）
//
// 用法：
//   vins_lab [--mav0=<EuRoC mav0 目录>] [--cfg=<config/euroc>] [--trace=<trace.csv>]
//            [--speed=1.0] [--warmup=N] [--start=N] [--max_frames=N] [--autoplay]
//            [--window=WxH] [--headless] [--replay=<trace.csv>] [--baseline=<trace.csv>]
//            [--shot=<png>] [--shot_frames=N] [VIO 参数 flag...]
//   --headless：不开窗口，从 --start 跑到结束（默认不限速），可配 --trace= 写 trace
//   --replay  ：只加载 trace（帧级）回放，不重算
//   --shot    ：GUI 模式下在第 N 帧（--shot_frames，默认 30）保存一张截图（用于验证/回归）

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <thread>

#include <GLFW/glfw3.h>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include "lab_ui.h"
#include "session.h"

namespace {

struct Args {
    std::string mav0;
    std::string cfg;
    std::string trace;
    std::string replay;
    std::string baseline;
    std::string shot;
    int shot_frames = 30;
    double speed = 1.0;
    bool speed_given = false;
    int warmup = 0;
    int start = 0;
    int max_frames = -1;
    bool autoplay = false;
    bool headless = false;
    int bp_frame = -1;
    unsigned bp_mask = 0;
    int bp_every = 0;
    double bp_reproj = 2.0;
    int bp_tracks = 40;
    int win_w = 1600, win_h = 940;
    vinslab::Session::Options opt;
};

void PrintUsage(const char *argv0)
{
    std::printf(
        "Usage: %s [--mav0=<EuRoC mav0 dir>] [--cfg=<config/euroc dir>] [--trace=<trace.csv>]\n"
        "          [--speed=F] [--warmup=N] [--start=N] [--max_frames=N] [--autoplay]\n"
        "          [--window=WxH] [--headless] [--replay=<trace.csv>] [--baseline=<trace.csv>]\n"
        "          [--shot=<png>] [--shot_frames=N] [--help] [VIO flags...]\n"
        "  VIO flags: --window=N --init_frames=N --max_iter=N --sigma_px=F --min_obs=N\n"
        "             --outlier_px=F --parallax_px=F --max_cnt=N --min_dist=F\n"
        "             --lk_levels=N --lk_win=N --no_flow_back\n",
        argv0);
}

bool ParseArgs(int argc, char **argv, Args *a, bool *ok)
{
    *ok = true;
    for (int i = 1; i < argc; ++i)
    {
        const std::string s = argv[i];
        auto starts = [&](const char *p) { return s.rfind(p, 0) == 0; };
        if (s == "--help" || s == "-h")
        {
            PrintUsage(argv[0]);
            *ok = false;
            return true;
        }
        else if (starts("--mav0=")) a->mav0 = s.substr(7);
        else if (starts("--cfg=")) a->cfg = s.substr(6);
        else if (starts("--trace=")) a->trace = s.substr(8);
        else if (starts("--replay=")) a->replay = s.substr(9);
        else if (starts("--baseline=")) a->baseline = s.substr(11);
        else if (starts("--shot=")) a->shot = s.substr(7);
        else if (starts("--shot_frames=")) a->shot_frames = std::stoi(s.substr(14));
        else if (starts("--speed="))
        {
            a->speed = std::stod(s.substr(8));
            a->speed_given = true;
        }
        else if (starts("--warmup=")) a->warmup = std::stoi(s.substr(9));
        else if (starts("--start=")) a->start = std::stoi(s.substr(8));
        else if (starts("--max_frames=")) a->max_frames = std::stoi(s.substr(13));
        else if (s == "--autoplay") a->autoplay = true;
        else if (s == "--headless") a->headless = true;
        else if (starts("--window="))
        {
            const std::string v = s.substr(9);
            const size_t x = v.find('x');
            if (x != std::string::npos)
            {
                a->win_w = std::stoi(v.substr(0, x));
                a->win_h = std::stoi(v.substr(x + 1));
            }
        }
        else if (starts("--window_size=")) a->opt.window_size = std::stoi(s.substr(14));
        else if (starts("--init_frames=")) a->opt.init_frames = std::stoi(s.substr(14));
        else if (starts("--max_iter=")) a->opt.max_solver_iter = std::stoi(s.substr(11));
        else if (starts("--sigma_px=")) a->opt.sigma_px = std::stod(s.substr(11));
        else if (starts("--min_obs=")) a->opt.min_obs_for_factor = std::stoi(s.substr(10));
        else if (starts("--outlier_px=")) a->opt.outlier_thresh_px = std::stod(s.substr(13));
        else if (starts("--parallax_px=")) a->opt.keyframe_parallax_px = std::stod(s.substr(14));
        else if (starts("--max_cnt=")) a->opt.tracker_max_cnt = std::stoi(s.substr(10));
        else if (starts("--min_dist=")) a->opt.tracker_min_dist = std::stod(s.substr(11));
        else if (starts("--lk_levels=")) a->opt.tracker_lk_levels = std::stoi(s.substr(12));
        else if (starts("--lk_win=")) a->opt.tracker_lk_win = std::stoi(s.substr(9));
        else if (s == "--no_flow_back") a->opt.tracker_flow_back = false;
        else if (starts("--bp_frame=")) a->bp_frame = std::stoi(s.substr(11));
        else if (starts("--bp_mask=")) a->bp_mask = static_cast<unsigned>(std::stoul(s.substr(10)));
        else if (starts("--bp_every=")) a->bp_every = std::stoi(s.substr(11));
        else if (starts("--bp_reproj=")) a->bp_reproj = std::stod(s.substr(12));
        else if (starts("--bp_tracks=")) a->bp_tracks = std::stoi(s.substr(12));
        else
        {
            std::fprintf(stderr, "unknown arg: %s\n", s.c_str());
            PrintUsage(argv[0]);
            *ok = false;
            return false;
        }
    }
    return true;
}

// ============================== headless ==============================

int RunHeadless(const Args &a)
{
    vinslab::Session::Options opt = a.opt;
    opt.speed = a.speed_given ? a.speed : 0.0;
    opt.warmup = a.warmup;
    opt.max_frames = a.max_frames;
    opt.trace_path = a.trace;
    vinslab::Session sess(opt);
    std::string err;
    if (!sess.open(a.mav0, a.cfg, &err))
    {
        std::fprintf(stderr, "[vins_lab] open failed: %s\n", err.c_str());
        return 1;
    }
    if (a.start > 0) sess.seek(a.start);
    sess.setBpFrame(a.bp_frame);
    sess.setBpConds(a.bp_mask, a.bp_every, a.bp_reproj, a.bp_tracks);
    const auto t0 = std::chrono::steady_clock::now();
    sess.play();
    for (;;)
    {
        const auto st = sess.state();
        if (st == vinslab::Session::State::Finished || st == vinslab::Session::State::Idle ||
            st == vinslab::Session::State::Opened || st == vinslab::Session::State::Paused)
            break;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    {
        std::string reason;
        int bf = -1;
        if (sess.bpHit(&reason, &bf))
            std::printf("[vins_lab] breakpoint hit at frame %d: %s\n", bf, reason.c_str());
    }
    const double total_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const auto hist = sess.history();
    double sum_ms = 0.0, sum_reproj = 0.0, sum_err = 0.0;
    int n_opt = 0, n_kf = 0, n_valid = 0, n_gt = 0, n_marg_drop = 0, n_outlier = 0;
    for (const auto &fi : hist)
    {
        sum_ms += fi.process_ms;
        sum_reproj += fi.derived.m_reproj_mean_px;
        if (fi.valid) ++n_valid;
        if (fi.has_gt && fi.valid)
        {
            sum_err += fi.err_pos;
            ++n_gt;
        }
        if (fi.diag.m_keyframe) ++n_kf;
        if (fi.diag.m_opt_iter > 0) ++n_opt;
        if (fi.flags & vinslab::kFlagMargDrop) ++n_marg_drop;
        if (fi.flags & vinslab::kFlagOutlier) ++n_outlier;
    }
    const int n = static_cast<int>(hist.size());
    std::printf("[vins_lab] headless frames=%d wall=%.2fs avg_ms=%.2f valid=%d kf=%d opt=%d "
                "reproj_mean=%.3fpx outlier_frames=%d marg_drop=%d",
                n, total_s, n > 0 ? sum_ms / n : 0.0, n_valid, n_kf, n_opt,
                n > 0 ? sum_reproj / n : 0.0, n_outlier, n_marg_drop);
    if (n_gt > 0) std::printf(" mean_err=%.3fm", sum_err / n_gt);
    if (!a.trace.empty()) std::printf(" trace=%s", a.trace.c_str());
    std::printf("\n");
    const std::string e = sess.lastError();
    if (!e.empty()) std::fprintf(stderr, "[vins_lab] error: %s\n", e.c_str());
    return n > 0 ? 0 : 1;
}

// ============================== GUI ==============================

const char *LoadCjkFont()
{
    static const char *paths[] = {"/mnt/c/Windows/Fonts/msyh.ttc",
                                  "C:/Windows/Fonts/msyh.ttc",
                                  "C:/Windows/Fonts/simhei.ttf",
                                  "/mnt/c/Windows/Fonts/simhei.ttf"};
    ImGuiIO &io = ImGui::GetIO();
    for (const char *p : paths)
    {
        std::ifstream ifs(p);
        if (!ifs.is_open()) continue;
        ImFont *f = io.Fonts->AddFontFromFileTTF(p, 16.0f, nullptr,
                                                 io.Fonts->GetGlyphRangesChineseFull());
        if (f) return p;
    }
    io.Fonts->AddFontDefault();
    return nullptr;
}

int RunGui(const Args &a)
{
    glfwSetErrorCallback([](int code, const char *desc) {
        std::fprintf(stderr, "[glfw] error %d: %s\n", code, desc ? desc : "");
    });
    if (!glfwInit())
    {
        std::fprintf(stderr,
                     "[vins_lab] glfwInit failed（无显示器？可用 xvfb-run / 设置 DISPLAY 后重试，"
                     "或 --headless）\n");
        return 1;
    }

    struct CtxTry {
        int major, minor;
        bool core;
        const char *glsl;
    };
    const CtxTry tries[] = {{3, 3, true, "#version 330"}, {3, 0, false, "#version 130"}};
    GLFWwindow *window = nullptr;
    const char *glsl_version = "#version 130";
    for (const auto &t : tries)
    {
        glfwDefaultWindowHints();
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, t.major);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, t.minor);
        if (t.core)
        {
            glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
            glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
        }
        window = glfwCreateWindow(a.win_w, a.win_h, "VINS Lab", nullptr, nullptr);
        if (window)
        {
            glsl_version = t.glsl;
            break;
        }
    }
    if (!window)
    {
        std::fprintf(stderr, "[vins_lab] 创建 OpenGL 窗口失败（需要 GL 3.0+；可用 xvfb-run 或 VcXsrv/WSLg）\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    ImGui::StyleColorsDark();
    ImGui::GetStyle().WindowRounding = 0.0f;
    ImGui::GetStyle().FrameRounding = 2.0f;
    const char *font = LoadCjkFont();
    if (!font)
        std::fprintf(stderr, "[vins_lab] 未找到中文字体（msyh.ttc/simhei.ttf），界面中文可能显示为方块\n");

    if (!ImGui_ImplGlfw_InitForOpenGL(window, true))
    {
        std::fprintf(stderr, "[vins_lab] ImGui_ImplGlfw_InitForOpenGL failed\n");
        glfwTerminate();
        return 1;
    }
    if (!ImGui_ImplOpenGL3_Init(glsl_version))
    {
        std::fprintf(stderr, "[vins_lab] ImGui_ImplOpenGL3_Init failed (glsl=%s)\n", glsl_version);
        ImGui_ImplGlfw_Shutdown();
        glfwTerminate();
        return 1;
    }

    vinslab::LabApp app;
    app.session().setWarmup(a.warmup);
    app.session().setSpeed(a.speed);
    app.session().setMaxFrames(a.max_frames);
    app.session().setTracePath(a.trace);
    app.session().setBpFrame(a.bp_frame);
    app.session().setBpConds(a.bp_mask, a.bp_every, a.bp_reproj, a.bp_tracks);
    if (!a.mav0.empty())
    {
        std::string err;
        if (!app.openSeq(a.mav0, a.cfg, &err))
            std::fprintf(stderr, "[vins_lab] open failed: %s\n", err.c_str());
        else
        {
            if (a.start > 0) app.session().seek(a.start);
            if (a.autoplay) app.session().play();
        }
    }
    if (!a.baseline.empty()) app.loadBaseline(a.baseline);
    if (!a.replay.empty()) app.loadReplay(a.replay);
    app.setShot(a.shot, a.shot_frames);

    while (!glfwWindowShouldClose(window))
    {
        glfwPollEvents();
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        app.draw();

        if (!io.WantTextInput)
        {
            if (ImGui::IsKeyPressed(ImGuiKey_Space)) app.session().togglePlay();
            if (ImGui::IsKeyPressed(ImGuiKey_RightArrow)) app.session().step();
            if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow))
                app.session().seek(app.session().cursor() - 1);
        }

        ImGui::Render();
        int dw = 0, dh = 0;
        glfwGetFramebufferSize(window, &dw, &dh);
        glViewport(0, 0, dw, dh);
        glClearColor(0.07f, 0.07f, 0.08f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        if (app.shotDone())
        {
            // 截图：抓 framebuffer 存 PNG（OpenCV）
            const int w = dw, h = dh;
            std::vector<unsigned char> px(static_cast<size_t>(w) * h * 3);
            glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, px.data());
            cv::Mat img(h, w, CV_8UC3);
            for (int y = 0; y < h; ++y)
            {
                std::memcpy(img.ptr(y), px.data() + static_cast<size_t>(h - 1 - y) * w * 3, static_cast<size_t>(w) * 3);
            }
            cv::cvtColor(img, img, cv::COLOR_RGB2BGR);
            cv::imwrite(app.shotPath(), img);
            std::printf("[vins_lab] screenshot saved: %s\n", app.shotPath().c_str());
            app.clearShot();
        }

        glfwSwapBuffers(window);
        if (app.quitRequested()) break;
    }

    app.destroy();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}

}  // namespace

int main(int argc, char **argv)
{
    Args a;
    bool ok = false;
    ParseArgs(argc, argv, &a, &ok);
    if (!ok) return 0;
    if (a.headless)
    {
        if (a.mav0.empty())
        {
            std::fprintf(stderr, "--headless 需要 --mav0=<EuRoC mav0 目录>\n");
            return 1;
        }
        return RunHeadless(a);
    }
    return RunGui(a);
}
