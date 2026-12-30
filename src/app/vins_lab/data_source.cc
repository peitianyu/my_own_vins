#include "data_source.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

namespace vinslab {

namespace {

std::string JoinPath(const std::string &a, const std::string &b)
{
    if (a.empty()) return b;
    if (a.back() == '/') return a + b;
    return a + "/" + b;
}

std::string Trim(const std::string &s)
{
    size_t b = 0, e = s.size();
    while (b < e && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
    return s.substr(b, e - b);
}

// 读取整个 yaml 文本
bool ReadTextFile(const std::string &path, std::string *out)
{
    std::ifstream ifs(path);
    if (!ifs.is_open()) return false;
    std::ostringstream oss;
    oss << ifs.rdbuf();
    *out = oss.str();
    return true;
}

// 在 yaml 文本里找 "key:" 后面的标量值（同行），找不到返回 def
std::string YamlScalar(const std::string &text, const std::string &key, const std::string &def = "")
{
    const std::string needle = key + ":";
    size_t pos = 0;
    while ((pos = text.find(needle, pos)) != std::string::npos)
    {
        // 确保是行首（或前面是空白）
        const bool line_start = (pos == 0) || (text[pos - 1] == '\n') || (text[pos - 1] == ' ') ||
                                (text[pos - 1] == '\t');
        const size_t after = pos + needle.size();
        const bool key_end = (after >= text.size()) || (text[after] == ' ') || (text[after] == '\t') ||
                             (text[after] == '\n') || (text[after] == '\r');
        if (line_start && key_end)
        {
            size_t eol = text.find('\n', after);
            if (eol == std::string::npos) eol = text.size();
            std::string val = Trim(text.substr(after, eol - after));
            // 去掉行尾注释
            const size_t hash = val.find('#');
            if (hash != std::string::npos) val = Trim(val.substr(0, hash));
            if (val.size() >= 2 && ((val.front() == '"' && val.back() == '"') ||
                                    (val.front() == '\'' && val.back() == '\'')))
            {
                val = val.substr(1, val.size() - 2);
            }
            if (!val.empty()) return val;
        }
        pos = after;
    }
    return def;
}

double YamlDouble(const std::string &text, const std::string &key, double def)
{
    const std::string v = YamlScalar(text, key);
    if (v.empty()) return def;
    try
    {
        return std::stod(v);
    }
    catch (...)
    {
        return def;
    }
}

int YamlInt(const std::string &text, const std::string &key, int def)
{
    const std::string v = YamlScalar(text, key);
    if (v.empty()) return def;
    try
    {
        return std::stoi(v);
    }
    catch (...)
    {
        return def;
    }
}

// 解析 opencv-matrix 的 data: [ ... ]（可能跨多行），输出 n 个 double
bool YamlDataArray(const std::string &text, const std::string &key, int n, std::vector<double> *out)
{
    const std::string needle = key + ":";
    size_t pos = text.find(needle);
    if (pos == std::string::npos) return false;
    const size_t data_pos = text.find("data:", pos);
    if (data_pos == std::string::npos) return false;
    const size_t lb = text.find('[', data_pos);
    if (lb == std::string::npos) return false;
    const size_t rb = text.find(']', lb);
    if (rb == std::string::npos) return false;
    std::string body = text.substr(lb + 1, rb - lb - 1);
    std::replace(body.begin(), body.end(), ',', ' ');
    std::istringstream iss(body);
    out->clear();
    double v = 0.0;
    while (iss >> v) out->push_back(v);
    return static_cast<int>(out->size()) >= n;
}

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
        try
        {
            f.t = std::stod(line.substr(0, pos)) / 1e9;
        }
        catch (...)
        {
            continue;
        }
        f.file = Trim(line.substr(pos + 1));
        if (f.file.empty()) continue;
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
        double tns = 0.0;
        if (!(iss >> tns >> s.w.x() >> s.w.y() >> s.w.z() >> s.a.x() >> s.a.y() >> s.a.z())) continue;
        s.t = tns / 1e9;
        samples.push_back(s);
    }
    return !samples.empty();
}

bool LoadGtCsv(const std::string &csv_path, std::vector<GtSample> &out)
{
    std::ifstream ifs(csv_path);
    if (!ifs.is_open()) return false;
    std::string line;
    while (std::getline(ifs, line))
    {
        if (line.empty() || line[0] == '#') continue;
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream iss(line);
        double tns = 0.0;
        GtSample g;
        double qw = 1, qx = 0, qy = 0, qz = 0;
        if (!(iss >> tns >> g.p.x() >> g.p.y() >> g.p.z() >> qw >> qx >> qy >> qz)) continue;
        g.t = tns / 1e9;
        g.q = Eigen::Quaterniond(qw, qx, qy, qz).normalized();
        out.push_back(g);
    }
    return !out.empty();
}

bool LoadMeiYaml(const std::string &path, MeiParam *p, int *w, int *h)
{
    std::string text;
    if (!ReadTextFile(path, &text)) return false;
    p->m_xi = YamlDouble(text, "xi", 0.0);
    p->m_k1 = YamlDouble(text, "k1", 0.0);
    p->m_k2 = YamlDouble(text, "k2", 0.0);
    p->m_p1 = YamlDouble(text, "p1", 0.0);
    p->m_p2 = YamlDouble(text, "p2", 0.0);
    p->m_fx = YamlDouble(text, "gamma1", 1.0);
    p->m_fy = YamlDouble(text, "gamma2", 1.0);
    p->m_cx = YamlDouble(text, "u0", 0.0);
    p->m_cy = YamlDouble(text, "v0", 0.0);
    if (w) *w = YamlInt(text, "image_width", *w);
    if (h) *h = YamlInt(text, "image_height", *h);
    return true;
}

}  // namespace

bool LoadGrayImage(const std::string &path, Image &out)
{
    cv::Mat m = cv::imread(path, cv::IMREAD_GRAYSCALE);
    if (m.empty()) return false;
    out.create(m.cols, m.rows);
    for (int y = 0; y < m.rows; ++y)
    {
        const unsigned char *src = m.ptr<unsigned char>(y);
        std::copy(src, src + m.cols, out.row(y));
    }
    return true;
}

bool LoadEuRoCConfig(const std::string &cfg_dir, VinsCalib *out, std::string *err)
{
    VinsCalib c;
    const std::string main_yaml = JoinPath(cfg_dir, "euroc_stereo_imu.yaml");
    std::string text;
    if (!ReadTextFile(main_yaml, &text))
    {
        if (err) *err = "cannot read " + main_yaml;
        return false;
    }
    c.width = YamlInt(text, "image_width", 752);
    c.height = YamlInt(text, "image_height", 480);
    c.acc_n = YamlDouble(text, "acc_n", 0.1);
    c.gyr_n = YamlDouble(text, "gyr_n", 0.01);
    c.acc_w = YamlDouble(text, "acc_w", 0.001);
    c.gyr_w = YamlDouble(text, "gyr_w", 0.0001);
    c.gravity = YamlDouble(text, "g_norm", 9.81007);
    c.max_cnt = YamlInt(text, "max_cnt", 150);
    c.min_dist = YamlDouble(text, "min_dist", 30.0);
    c.flow_back = YamlInt(text, "flow_back", 1) != 0;
    c.keyframe_parallax = YamlDouble(text, "keyframe_parallax", 10.0);
    c.max_solver_iter = YamlInt(text, "max_num_iterations", 8);

    // body_T_cam0 / body_T_cam1（4x4 行主序）
    auto loadExtrinsic = [&](const std::string &key, Pose3D *pose) -> bool {
        std::vector<double> d;
        if (!YamlDataArray(text, key, 16, &d)) return false;
        Mat3 R;
        R << d[0], d[1], d[2],
             d[4], d[5], d[6],
             d[8], d[9], d[10];
        *pose = Pose3D(R, vins::Point3D(d[3], d[7], d[11]));
        return true;
    };
    if (!loadExtrinsic("body_T_cam0", &c.T_b_c0) || !loadExtrinsic("body_T_cam1", &c.T_b_c1))
    {
        if (err) *err = "cannot parse body_T_cam0/body_T_cam1 in " + main_yaml;
        return false;
    }

    // 相机内参：cam0_calib / cam1_calib 指向的 mei yaml
    const std::string cam0_yaml = JoinPath(cfg_dir, YamlScalar(text, "cam0_calib", "cam0_mei.yaml"));
    const std::string cam1_yaml = JoinPath(cfg_dir, YamlScalar(text, "cam1_calib", "cam1_mei.yaml"));
    if (!LoadMeiYaml(cam0_yaml, &c.cam0, &c.width, &c.height))
    {
        if (err) *err = "cannot read " + cam0_yaml;
        return false;
    }
    if (!LoadMeiYaml(cam1_yaml, &c.cam1, &c.width, &c.height))
    {
        if (err) *err = "cannot read " + cam1_yaml;
        return false;
    }
    c.ok = true;
    *out = c;
    return true;
}

bool EurocSource::open(const std::string &mav0_dir, const std::string &cfg_dir, std::string *err)
{
    m_mav0 = mav0_dir;
    if (!LoadCamCsv(JoinPath(m_mav0, "cam0/data.csv"), m_cam0))
    {
        if (err) *err = "cannot read cam0/data.csv under " + m_mav0;
        return false;
    }
    if (!LoadCamCsv(JoinPath(m_mav0, "cam1/data.csv"), m_cam1))
    {
        if (err) *err = "cannot read cam1/data.csv under " + m_mav0;
        return false;
    }
    if (!LoadImuCsv(JoinPath(m_mav0, "imu0/data.csv"), m_imu))
    {
        if (err) *err = "cannot read imu0/data.csv under " + m_mav0;
        return false;
    }
    LoadGtCsv(JoinPath(m_mav0, "state_groundtruth_estimate0/data.csv"), m_gt);

    // 标定：优先用传入 cfg_dir，其次自动探测（mav0/../config/euroc、./config/euroc、./my_own_vins/config/euroc）
    std::vector<std::string> cands;
    if (!cfg_dir.empty()) cands.push_back(cfg_dir);
    cands.push_back(JoinPath(m_mav0, "../config/euroc"));
    cands.push_back(JoinPath(m_mav0, "../../config/euroc"));
    cands.push_back("config/euroc");
    cands.push_back("my_own_vins/config/euroc");
    cands.push_back("../config/euroc");
    std::string last_err;
    for (const auto &d : cands)
    {
        if (LoadEuRoCConfig(d, &m_calib, &last_err))
        {
            return true;
        }
    }
    if (err) *err = "load config failed: " + last_err;
    return false;
}

bool EurocSource::load(int i, StereoFrame *out)
{
    if (i < 0 || i >= numFrames()) return false;
    out->idx = i;
    out->t = m_cam0[i].t;
    out->has_right = false;
    if (!LoadGrayImage(JoinPath(m_mav0, "cam0/data/" + m_cam0[i].file), out->L)) return false;
    if (i < static_cast<int>(m_cam1.size()) &&
        LoadGrayImage(JoinPath(m_mav0, "cam1/data/" + m_cam1[i].file), out->R))
    {
        out->has_right = true;
    }
    return true;
}

bool EurocSource::gtAt(double t, Pose3D *out) const
{
    if (m_gt.empty()) return false;
    // 二分找最近的 GT 样本
    size_t lo = 0, hi = m_gt.size() - 1;
    while (lo < hi)
    {
        const size_t mid = (lo + hi) / 2;
        if (m_gt[mid].t < t) lo = mid + 1;
        else hi = mid;
    }
    size_t idx = lo;
    if (idx > 0)
    {
        const double d0 = std::abs(m_gt[idx - 1].t - t);
        const double d1 = std::abs(m_gt[idx].t - t);
        if (d0 < d1) idx = idx - 1;
    }
    *out = Pose3D(m_gt[idx].q, vins::Point3D(m_gt[idx].p.x(), m_gt[idx].p.y(), m_gt[idx].p.z()));
    return true;
}

}  // namespace vinslab
