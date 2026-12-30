#include "trace.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <sstream>

namespace vinslab {

namespace {

const char *kColumns[] = {
    "frame", "t", "dt", "valid", "flags",
    "px", "py", "pz", "qx", "qy", "qz", "qw", "vx", "vy", "vz",
    "bax", "bay", "baz", "bgx", "bgy", "bgz",
    "input_pts", "tracked_ok", "left_reject", "new_pts", "out_feats", "right_ok", "right_reject",
    "tracks", "depth_tracks", "obs1", "obs2", "obs3", "obs4p", "obs_mean",
    "start0", "start0_depth", "start0_obs_mean",
    "proj_factors", "feats_used", "prior_rank",
    "opt_init_cost", "opt_final_cost", "opt_iter", "opt_conv",
    "t_eval_ms", "t_linear_ms", "t_solve_ms", "outlier_removed",
    "marg_feats", "marg_nd", "marg_rank", "marg_obs_mean",
    "marg_eig_max", "marg_eig_min_keep", "marg_eig_max_drop", "marg_drop_energy_frac", "t_marg_ms",
    "reproj_mean_px", "reproj_max_px", "huber_frac", "n_obs_eval",
    "pred_err_pos", "pred_err_vel", "keyframe", "parallax_px",
    "last_track_num", "long_track_num", "new_feat_num",
    "process_ms", "gt_x", "gt_y", "gt_z", "err_pos", "gt_step", "gt_rot_deg",
};
const int kNumColumns = static_cast<int>(sizeof(kColumns) / sizeof(kColumns[0]));

}  // namespace

bool TraceWriter::open(const std::string &path, const std::string &seq_dir, const std::string &note)
{
    m_ofs.open(path);
    if (!m_ofs.is_open()) return false;
    m_ofs << "# vins_lab trace v1\n";
    m_ofs << "# seq=" << seq_dir << "\n";
    if (!note.empty()) m_ofs << "# note=" << note << "\n";
    for (int i = 0; i < kNumColumns; ++i)
    {
        m_ofs << (i ? "," : "") << kColumns[i];
    }
    m_ofs << "\n";
    m_ofs.flush();
    return true;
}

void TraceWriter::close()
{
    if (m_ofs.is_open()) m_ofs.close();
}

void TraceWriter::flush()
{
    if (m_ofs.is_open()) m_ofs.flush();
}

void TraceWriter::writeFrame(const FrameInfo &fi)
{
    if (!m_ofs.is_open()) return;
    const DiagFrame &d = fi.diag;
    const DiagDerived &dv = fi.derived;
    m_ofs << fi.frame << "," << std::setprecision(15) << fi.time << "," << fi.dt << ","
          << (fi.valid ? 1 : 0) << "," << fi.flags << ","
          << std::setprecision(7)
          << fi.pose.t().x() << "," << fi.pose.t().y() << "," << fi.pose.t().z() << ","
          << fi.pose.q().x() << "," << fi.pose.q().y() << "," << fi.pose.q().z() << "," << fi.pose.q().w() << ","
          << fi.vel.x() << "," << fi.vel.y() << "," << fi.vel.z() << ","
          << fi.ba.x() << "," << fi.ba.y() << "," << fi.ba.z() << ","
          << fi.bg.x() << "," << fi.bg.y() << "," << fi.bg.z() << ","
          << d.m_input_pts << "," << d.m_tracked_ok << "," << d.m_left_reject << "," << d.m_new_pts << ","
          << d.m_out_feats << "," << d.m_right_ok << "," << d.m_right_reject << ","
          << dv.m_active << "," << dv.m_depth << "," << dv.m_obs1 << "," << dv.m_obs2 << ","
          << dv.m_obs3 << "," << dv.m_obs4p << "," << dv.m_obs_mean << ","
          << dv.m_start0 << "," << dv.m_start0_depth << "," << dv.m_start0_obs_mean << ","
          << d.m_proj_factors << "," << d.m_feats_used << "," << d.m_prior_rank << ","
          << d.m_init_cost << "," << d.m_final_cost << "," << d.m_opt_iter << "," << d.m_opt_conv << ","
          << d.m_t_eval << "," << d.m_t_linear << "," << d.m_t_solve << "," << d.m_outlier_removed << ","
          << d.m_marg_feats << "," << d.m_marg_nd << "," << d.m_marg_rank << "," << d.m_marg_obs_mean << ","
          << d.m_marg_eig_max << "," << d.m_marg_eig_min_keep << "," << d.m_marg_eig_max_drop << ","
          << d.m_marg_drop_energy_frac << "," << d.m_t_marg << ","
          << dv.m_reproj_mean_px << "," << dv.m_reproj_max_px << "," << dv.m_huber_frac << ","
          << dv.m_n_obs_eval << ","
          << d.m_pred_err_pos << "," << d.m_pred_err_vel << ","
          << d.m_keyframe << "," << d.m_parallax_px << ","
          << d.m_last_track_num << "," << d.m_long_track_num << "," << d.m_new_feat_num << ","
          << fi.process_ms << ","
          << fi.gt_p.x() << "," << fi.gt_p.y() << "," << fi.gt_p.z() << ","
          << fi.err_pos << "," << fi.gt_step << "," << fi.gt_rot_deg << "\n";
}

namespace {

std::vector<std::string> SplitCsv(const std::string &line)
{
    std::vector<std::string> out;
    std::string cur;
    for (char c : line)
    {
        if (c == ',')
        {
            out.push_back(cur);
            cur.clear();
        }
        else if (c != '\r')
        {
            cur.push_back(c);
        }
    }
    out.push_back(cur);
    return out;
}

double ToD(const std::string &s, double def = 0.0)
{
    if (s.empty()) return def;
    char *end = nullptr;
    const double v = std::strtod(s.c_str(), &end);
    return (end == s.c_str()) ? def : v;
}

int ToI(const std::string &s, int def = 0)
{
    if (s.empty()) return def;
    return static_cast<int>(std::strtol(s.c_str(), nullptr, 10));
}

}  // namespace

bool ReadTrace(const std::string &path, TraceData *out, std::string *err)
{
    std::ifstream ifs(path);
    if (!ifs.is_open())
    {
        if (err) *err = "cannot open trace " + path;
        return false;
    }
    out->frames.clear();
    std::vector<int> col;  // 列名 -> 索引
    col.assign(kNumColumns, -1);
    std::string line;
    bool header_seen = false;
    while (std::getline(ifs, line))
    {
        if (line.empty()) continue;
        if (line[0] == '#')
        {
            const std::string key = "seq=";
            const size_t p = line.find(key);
            if (p != std::string::npos) out->seq_dir = line.substr(p + key.size());
            continue;
        }
        if (!header_seen)
        {
            const auto names = SplitCsv(line);
            for (size_t i = 0; i < names.size(); ++i)
            {
                for (int c = 0; c < kNumColumns; ++c)
                {
                    if (names[i] == kColumns[c])
                    {
                        col[c] = static_cast<int>(i);
                        break;
                    }
                }
            }
            header_seen = true;
            continue;
        }
        const auto f = SplitCsv(line);
        if (static_cast<int>(f.size()) < kNumColumns) continue;
        auto get = [&](const char *name) -> std::string {
            for (int c = 0; c < kNumColumns; ++c)
            {
                if (std::strcmp(kColumns[c], name) == 0)
                {
                    const int idx = col[c];
                    if (idx >= 0 && idx < static_cast<int>(f.size())) return f[idx];
                    return "";
                }
            }
            return "";
        };
        FrameInfo fi;
        fi.frame = ToI(get("frame"));
        fi.time = ToD(get("t"));
        fi.dt = ToD(get("dt"));
        fi.valid = ToI(get("valid")) != 0;
        fi.flags = static_cast<unsigned>(ToI(get("flags")));
        const Vec3 p(ToD(get("px")), ToD(get("py")), ToD(get("pz")));
        Eigen::Quaterniond q(ToD(get("qw"), 1.0), ToD(get("qx")), ToD(get("qy")), ToD(get("qz")));
        q.normalize();
        fi.pose = Pose3D(q, vins::Point3D(p.x(), p.y(), p.z()));
        fi.vel = Vec3(ToD(get("vx")), ToD(get("vy")), ToD(get("vz")));
        fi.ba = Vec3(ToD(get("bax")), ToD(get("bay")), ToD(get("baz")));
        fi.bg = Vec3(ToD(get("bgx")), ToD(get("bgy")), ToD(get("bgz")));

        DiagFrame &d = fi.diag;
        d.m_t = fi.time;
        d.m_dt = fi.dt;
        d.m_input_pts = ToI(get("input_pts"));
        d.m_tracked_ok = ToI(get("tracked_ok"));
        d.m_left_reject = ToI(get("left_reject"));
        d.m_new_pts = ToI(get("new_pts"));
        d.m_out_feats = ToI(get("out_feats"));
        d.m_right_ok = ToI(get("right_ok"));
        d.m_right_reject = ToI(get("right_reject"));
        d.m_proj_factors = ToI(get("proj_factors"));
        d.m_feats_used = ToI(get("feats_used"));
        d.m_prior_rank = ToI(get("prior_rank"));
        d.m_init_cost = ToD(get("opt_init_cost"));
        d.m_final_cost = ToD(get("opt_final_cost"));
        d.m_opt_iter = ToI(get("opt_iter"));
        d.m_opt_conv = ToI(get("opt_conv"));
        d.m_t_eval = ToD(get("t_eval_ms"));
        d.m_t_linear = ToD(get("t_linear_ms"));
        d.m_t_solve = ToD(get("t_solve_ms"));
        d.m_outlier_removed = ToI(get("outlier_removed"));
        d.m_marg_feats = ToI(get("marg_feats"));
        d.m_marg_nd = ToI(get("marg_nd"));
        d.m_marg_rank = ToI(get("marg_rank"));
        d.m_marg_obs_mean = ToD(get("marg_obs_mean"));
        d.m_marg_eig_max = ToD(get("marg_eig_max"));
        d.m_marg_eig_min_keep = ToD(get("marg_eig_min_keep"));
        d.m_marg_eig_max_drop = ToD(get("marg_eig_max_drop"));
        d.m_marg_drop_energy_frac = ToD(get("marg_drop_energy_frac"));
        d.m_t_marg = ToD(get("t_marg_ms"));
        d.m_pred_err_pos = ToD(get("pred_err_pos"));
        d.m_pred_err_vel = ToD(get("pred_err_vel"));
        d.m_keyframe = ToI(get("keyframe"));
        d.m_parallax_px = ToD(get("parallax_px"));
        d.m_last_track_num = ToI(get("last_track_num"));
        d.m_long_track_num = ToI(get("long_track_num"));
        d.m_new_feat_num = ToI(get("new_feat_num"));

        DiagDerived &dv = fi.derived;
        dv.m_active = ToI(get("tracks"));
        dv.m_depth = ToI(get("depth_tracks"));
        dv.m_obs1 = ToI(get("obs1"));
        dv.m_obs2 = ToI(get("obs2"));
        dv.m_obs3 = ToI(get("obs3"));
        dv.m_obs4p = ToI(get("obs4p"));
        dv.m_obs_mean = ToD(get("obs_mean"));
        dv.m_start0 = ToI(get("start0"));
        dv.m_start0_depth = ToI(get("start0_depth"));
        dv.m_start0_obs_mean = ToD(get("start0_obs_mean"));
        dv.m_reproj_mean_px = ToD(get("reproj_mean_px"));
        dv.m_reproj_max_px = ToD(get("reproj_max_px"));
        dv.m_huber_frac = ToD(get("huber_frac"));
        dv.m_n_obs_eval = ToI(get("n_obs_eval"));

        fi.process_ms = ToD(get("process_ms"));
        fi.gt_p = Vec3(ToD(get("gt_x")), ToD(get("gt_y")), ToD(get("gt_z")));
        fi.err_pos = ToD(get("err_pos"));
        fi.gt_step = ToD(get("gt_step"));
        fi.gt_rot_deg = ToD(get("gt_rot_deg"));
        fi.has_gt = fi.gt_p.norm() > 1e-9;
        out->frames.push_back(fi);
    }
    if (out->frames.empty())
    {
        if (err) *err = "trace has no frames: " + path;
        return false;
    }
    return true;
}

}  // namespace vinslab
