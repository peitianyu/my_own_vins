#include "micro_cv.h"

namespace micro_cv { 
int Contour::area() {
    const auto& pts = points;
    if (pts.size() < 3) return 0;
    __int128 sum = 0;
    for (size_t i = 0, j = pts.size() - 1; i < pts.size(); j = i++) {
        sum += __int128(pts[j].x) * pts[i].y -
            __int128(pts[i].x) * pts[j].y;
    }
    return int(std::llabs((long long)sum) / 2);
}

Rect Contour::rect() {
    if(points.empty()) return {0, 0, 0, 0};

    int min_x = points[0].x, max_x = points[0].x;
    for (size_t i = 1; i < points.size(); ++i) {
        min_x = std::min(min_x, points[i].x);
        max_x = std::max(max_x, points[i].x);
    }

    int min_y = points[0].y, max_y = points[0].y;
    for (size_t i = 1; i < points.size(); ++i) {
        min_y = std::min(min_y, points[i].y);
        max_y = std::max(max_y, points[i].y);
    }

    return {min_x, min_y, max_x - min_x, max_y - min_y};
}

bool Contour::in_contour(const Pos& p) {
    bool inside = false;
    for (size_t i = 0, j = points.size() - 1; i < points.size(); j = i++) {
        const Pos& a = points[i];
        const Pos& b = points[j];
        if (((a.y > p.y) != (b.y > p.y)) &&
            (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x))
            inside = !inside;
    }
    return inside;
}

Mat::Mat(uint8_t* data, uint rows, uint cols)
    : m_rows(rows), m_cols(cols), m_data(data, data + rows * cols) {}
Mat::Mat(uint rows, uint cols, uint8_t val)
    : m_rows(rows), m_cols(cols), m_data(rows * cols, val) {}
Mat::Mat(const std::string& str) {
    std::istringstream is(str);
    is >> m_rows >> m_cols;
    m_data.resize(m_rows * m_cols);
    for (uint i = 0; i < m_rows; ++i) {
    for (uint j = 0; j < m_cols; ++j) {
        int v;
        is >> v;
        m_data[i * m_cols + j] = v;
    }
    }
}

Mat Mat::operator+(const Mat& b) const { return binary_op(b, [](uint8_t a, uint8_t b){ return a + b; }); }
Mat Mat::operator-(const Mat& b) const { return binary_op(b, [](uint8_t a, uint8_t b){ return a - b; }); }
Mat Mat::operator*(const Mat& b) const { return binary_op(b, [](uint8_t a, uint8_t b){ return a * b; }); }
Mat Mat::operator/(const Mat& b) const { return binary_op(b, [](uint8_t a, uint8_t b){ return a / b; }); }
Mat Mat::operator%(const Mat& b) const { return binary_op(b, [](uint8_t a, uint8_t b){ return a % b; }); }
Mat Mat::operator&(const Mat& b) const { return binary_op(b, [](uint8_t a, uint8_t b){ return a & b; }); }
Mat Mat::operator|(const Mat& b) const { return binary_op(b, [](uint8_t a, uint8_t b){ return a | b; }); }
Mat Mat::operator==(uint8_t v) const { return unary_op([&](uint8_t x){ return x == v; }); }
Mat Mat::operator!=(uint8_t v) const { return unary_op([&](uint8_t x){ return x != v; }); }
Mat Mat::operator> (uint8_t v) const { return unary_op([&](uint8_t x){ return x >  v; }); }
Mat Mat::operator< (uint8_t v) const { return unary_op([&](uint8_t x){ return x <  v; }); }
Mat Mat::operator>=(uint8_t v) const { return unary_op([&](uint8_t x){ return x >= v; }); }
Mat Mat::operator<=(uint8_t v) const { return unary_op([&](uint8_t x){ return x <= v; }); }
Mat Mat::operator+(uint8_t v) const { return unary_op([&](uint8_t x){ return x + v; }); }
Mat Mat::operator-(uint8_t v) const { return unary_op([&](uint8_t x){ return x - v; }); }
Mat Mat::operator*(uint8_t v) const { return unary_op([&](uint8_t x){ return x * v; }); }
Mat Mat::operator/(uint8_t v) const { return unary_op([&](uint8_t x){ return x / v; }); }
Mat Mat::operator%(uint8_t v) const { return unary_op([&](uint8_t x){ return x % v; }); }
Mat Mat::operator&(uint8_t v) const { return unary_op([&](uint8_t x){ return x & v; }); }
Mat Mat::operator|(uint8_t v) const { return unary_op([&](uint8_t x){ return x | v; }); }

uint8_t& Mat::operator()(uint i, uint j)             { return m_data[i * m_cols + j]; }
uint8_t  Mat::operator()(uint i, uint j) const       { return m_data[i * m_cols + j]; }
uint Mat::rows() const { return m_rows; }
uint Mat::cols() const { return m_cols; }
uint Mat::size() const { return m_rows * m_cols; }
uint Mat::count_non_zero() const {
    uint cnt = 0;
    for(const uint8_t& x: m_data) cnt += (x!=0);
    return cnt;
}
uint8_t* Mat::data() { return m_data.data(); } 
uint8_t* Mat::row(uint r) {return data()+r*m_cols;}

void Mat::set_to(uint8_t val, const Mat& mask) {
    for (uint i = 0; i < m_rows; ++i)
    for (uint j = 0; j < m_cols; ++j)
        if (mask(i, j)) this->operator()(i, j) = val;
}

/* --------------- 工具 --------------- */
std::string Mat::to_string() const {
    std::ostringstream os;
    os << m_rows << " " << m_cols << "\n";
    for (uint i = 0; i < m_rows; ++i) {
        for (uint j = 0; j < m_cols; ++j) os << (int)this->operator()(i, j) << ' ';
        os << '\n';
    }
    return os.str();
}

Mat Mat::get_roi(Rect rect) {
    Mat roi(rect.h, rect.w, uint8_t(0));
    for (int i = 0; i < rect.h; ++i) {
    for (int j = 0; j < rect.w; ++j) {
        roi(i, j) = (*this)(rect.y + i, rect.x + j);
    }
    }
    return roi;
}

void Mat::threshold(uint8_t thresh) {
    for (uint i = 0; i < size(); ++i)
        if (m_data[i] > thresh) m_data[i] = uint8_t(1);
        else m_data[i] = uint8_t(0);
}

Mat Mat::erode(Mat kernel) {
    return morphology(kernel, true);
}

Mat Mat::dilate(Mat kernel) {
    return morphology(kernel, false);
}

Mat Mat::morphology(Mat kernel, bool is_erode) {
    Mat dst(m_rows, m_cols, 0);
    const uint kh  = kernel.rows();
    const uint kw  = kernel.cols();
    const uint kh2 = kh / 2;
    const uint kw2 = kw / 2;

    for (uint i = 0; i < m_rows; ++i)
    for (uint j = 0; j < m_cols; ++j) {
        bool hit = is_erode;          // 腐蚀默认 true，膨胀默认 false
        for (uint ki = 0; ki < kh; ++ki) {
            int di = static_cast<int>(i) + static_cast<int>(ki) - static_cast<int>(kh2);
            if (di < 0 || di >= static_cast<int>(m_rows)) continue;
            for (uint kj = 0; kj < kw; ++kj)
            {
                if (kernel(ki, kj) == 0) continue;
                int dj = static_cast<int>(j) + static_cast<int>(kj) - static_cast<int>(kw2);
                if (dj < 0 || dj >= static_cast<int>(m_cols)) continue;

                if (is_erode) {               // 腐蚀：只要有一个 kernel=1 且 src=0 就失败
                    if (!(*this)(di, dj)) { hit = false; goto BREAK_K; }
                } else {                      // 膨胀：只要有一个 kernel=1 且 src=1 就成功
                    if ( (*this)(di, dj)) { hit = true;  goto BREAK_K; }
                }
            }
        }
        BREAK_K:
        dst(i, j) = hit ? 1 : 0;
    }
    return dst;
}

void Mat::draw_contours(const std::vector<micro_cv::Contour>& contours, uint8_t val, bool fill) {
    for (const auto& c : contours) {
    for (const auto& p : c.points) {
        if (p.x >= 0 && p.x < int(m_cols) && p.y >= 0 && p.y < int(m_rows)) {
            (*this)(p.y, p.x) = val;
        }
    }
    }
    if (!fill) return;
    
    for (auto c : contours) {
        if (c.points.size() < 3) continue;

        Rect rect = c.rect();
        int y_min = std::max(0, rect.y);
        int y_max = std::min(int(m_rows) - 1, rect.y + rect.h - 1);
        for (int y = y_min; y <= y_max; ++y) {
            std::vector<int> intersections;
            for (size_t i = 0; i < c.points.size(); ++i) {
                const Pos& p1 = c.points[i];
                const Pos& p2 = c.points[(i + 1) % c.points.size()];

                if ((p1.y <= y && p2.y > y) || (p2.y <= y && p1.y > y)) {
                    int x = p1.x + (y - p1.y) * (p2.x - p1.x) / (p2.y - p1.y);
                    intersections.push_back(x);
                }
            }

            std::sort(intersections.begin(), intersections.end());
            // 交点数量必须为偶数，否则说明扫描线算法异常，跳过填充
            if (intersections.size() & 1) continue;
            for (size_t i = 0; i < intersections.size(); i += 2) {
                int x_start = std::max(0, intersections[i]);
                int x_end = std::min(int(m_cols) - 1, intersections[i + 1]);
                for (int x = x_start; x <= x_end; ++x) {
                    (*this)(y, x) = val;
                }
            }
        }
    }
}

// 使用Suzuki的边界追踪算法
std::vector<Contour> Mat::find_contours() {
    std::vector<Contour> contours;
    Mat marker(m_rows, m_cols, uint8_t(0));  // 0=未访问 1=已访问
    const uint8_t fg = 1;

    const int dx8[8] = {1, 1, 0,-1,-1,-1, 0, 1};
    const int dy8[8] = {0, 1, 1, 1, 0,-1,-1,-1};
    std::vector<int> parent_map(m_rows * m_cols, -1);

    for (uint i = 0; i < m_rows; ++i) {
    for (uint j = 0; j < m_cols; ++j) {
        if ((*this)(i, j) != fg) continue;
        if (marker(i, j) == 1) continue;
        int parent = -1;
        for (int x = int(j) - 1; x >= 0; --x) {
            if (marker(i, x) != 1) continue;

            for (int k = 0; k < int(contours.size()); ++k) {
                if (point_in_polygon(Pos{int(x), int(i)}, contours[k].points)) {
                    parent = k;
                    break;
                }
            }
            break;
        }

        int external = (parent == -1) ? 1 : 0;
        std::vector<Pos> pts = trace_boundary(*this, Pos{int(j), int(i)}, external);
        if (pts.empty()) continue;

        Contour c;
        c.points = std::move(pts);
        c.parent = parent;
        std::stack<Pos> st;
        st.push({int(j), int(i)});
        while (!st.empty()) {
            Pos p = st.top(); st.pop();
            if (p.x<0||p.x>=int(m_cols)||p.y<0||p.y>=int(m_rows)) continue;
            if ((*this)(p.y,p.x)!=fg || marker(p.y,p.x)==1) continue;
            marker(p.y,p.x) = 1;
            for (int k=0;k<8;++k) st.push({p.x+dx8[k], p.y+dy8[k]});
        }
        contours.push_back(std::move(c));
    }
    }
    return contours;
}

bool Mat::point_in_polygon(const Pos& p, const std::vector<Pos>& poly) {
    bool inside = false;
    for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
        const Pos& a = poly[i];
        const Pos& b = poly[j];
        if (((a.y > p.y) != (b.y > p.y)) &&
            (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x))
            inside = !inside;
    }
    return inside;
}

std::vector<Pos> Mat::trace_boundary(const Mat& bin, Pos start, int& external) {
    std::vector<Pos> contour;
    const int dx8[8] = {1, 1, 0,-1,-1,-1, 0, 1};
    const int dy8[8] = {0, 1, 1, 1, 0,-1,-1,-1};
    const uint8_t fg = 1;

    Pos curr = start;
    int dir = 0;
    Pos first_step = {-1, -1};  // 起点走出的第一个边界像素

    while (true) {
        contour.push_back(curr);
        bool found = false;
        int nd = 0, nx = 0, ny = 0;
        for (int k = 0; k < 8; ++k) {
            nd = (dir + k) & 7;
            nx = curr.x + dx8[nd];
            ny = curr.y + dy8[nd];
            if (nx>=0&&nx<int(bin.m_cols)&&ny>=0&&ny<int(bin.m_rows)&&bin(ny,nx)==fg) {
                found = true;
                break;
            }
        }
        if (!found) break;

        Pos next{nx, ny};
        if (first_step.x < 0) first_step = next;
        // 闭合判据(Jacob): 回到起点像素, 且按同一规则走出的下一个像素与第一次相同。
        // 只判"回到起点像素"会在 1 格宽的凸起/窄缝上提前结束 —— 曾使整间房的轮廓只剩 4 个点、面积 0。
        else if (curr == start && next == first_step) break;

        dir = (nd + 5) & 7;
        curr = next;
        if (contour.size() > bin.size()) break;  // 防御: 理论上不会走到
    }

    return contour;
}

Rect Mat::get_rect() {
    int x1 = static_cast<int>(m_cols), y1 = static_cast<int>(m_rows);
    int x2 = 0, y2 = 0;
    for (uint i = 0; i < m_rows; ++i) {
    for (uint j = 0; j < m_cols; ++j) {
        if ((*this)(i, j)) {
            int c = static_cast<int>(j);
            int r = static_cast<int>(i);
            if (c < x1) x1 = c;
            if (c > x2) x2 = c;
            if (r < y1) y1 = r;
            if (r > y2) y2 = r;
        }
    }
    }
    if (x2 < x1 || y2 < y1) return {0, 0, 0, 0};
    return {x1, y1, x2 - x1 + 1, y2 - y1 + 1};
}

namespace {
    
template<typename Op>
void line_morph3(const uint8_t* __restrict in, uint8_t* __restrict out, int n, Op op) {
    if (n == 1) { out[0] = in[0]; return; }
    out[0] = op(in[0], in[1]);
    out[n-1] = op(in[n-2], in[n-1]);
    
    int i = 1;
    for (; i + 3 < n - 1; i += 4) {
        for (int k = 0; k < 4; ++k) {
            uint8_t a = in[i+k-1], b = in[i+k], c = in[i+k+1];
            out[i+k] = op(op(a, b), c);
        }
    }
    for (; i < n - 1; ++i) {
        out[i] = op(op(in[i-1], in[i]), in[i+1]);
    }
}

template<typename Op>
void col_morph3(const uint8_t* __restrict src, uint8_t* __restrict dst, int w, int h, Op op) {
    if (h == 1) { std::memcpy(dst, src, w); return; }
    
    for (int y = 0; y < h; ++y) {
        const uint8_t *p0 = (y == 0) ? src : src + (y-1)*w;
        const uint8_t *p1 = src + y*w;
        const uint8_t *p2 = (y == h-1) ? p1 : src + (y+1)*w;
        
        for (int x = 0; x < w; ++x) {
            dst[y*w + x] = op(op(p0[x], p1[x]), p2[x]);
        }
    }
}

template<typename Op>
void morph3x3(const uint8_t* src, uint8_t* dst, int w, int h, Op op)
{
    std::vector<uint8_t> tmp(w * h);
    for (int y = 0; y < h; ++y)
        line_morph3(src + y*w, tmp.data() + y*w, w, op);
    
    col_morph3(tmp.data(), dst, w, h, op);
}

}
Mat Mat::erode3x3()  {
    Mat dst(m_rows, m_cols, 0);
    morph3x3(this->m_data.data(), dst.m_data.data(), m_cols, m_rows, [](uint8_t a, uint8_t b) { return std::min(a, b); });
    return dst;
}

Mat Mat::dilate3x3() {
    Mat dst(m_rows, m_cols, 0);
    morph3x3(this->m_data.data(), dst.m_data.data(), m_cols, m_rows, [](uint8_t a, uint8_t b) { return std::max(a, b); });
    return dst;
}

std::vector<std::vector<Pos>> Mat::flood_fill(bool eight_connected) const {
    static const int d_row8[8] = {-1, -1, -1,  0, 0,  1, 1, 1};
    static const int d_col8[8] = {-1,  0,  1, -1, 1, -1, 0, 1};
    static const int d_row4[4] = {-1,  0,  1,  0};
    static const int d_col4[4] = { 0, -1,  0,  1};
    const int* d_row = eight_connected ? d_row8 : d_row4;
    const int* d_col = eight_connected ? d_col8 : d_col4;
    // NOTE: 方向数必须与所用偏移数组的长度一致, 否则只会遍历到半边方向
    const int n_dir = eight_connected ? 8 : 4;

    std::vector<std::vector<Pos>> components;
    if(m_rows == 0 || m_cols == 0) return components;

    const int rows = static_cast<int>(m_rows);
    const int cols = static_cast<int>(m_cols);

    // 0=未访问 1=已访问; 显式栈存扁平索引(i*cols+j), 避免递归爆栈
    std::vector<uint8_t> visited(m_data.size(), 0);
    std::vector<int> stack;

    for(int si = 0; si < rows; ++si) {
    for(int sj = 0; sj < cols; ++sj) {
        const int start = si * cols + sj;
        if(visited[start] || (*this)(si, sj) == 0) continue;

        std::vector<Pos> comp;
        stack.clear();
        visited[start] = 1;
        stack.push_back(start);
        while(!stack.empty()) {
            const int idx = stack.back();
            stack.pop_back();
            const int ci = idx / cols, cj = idx % cols;
            comp.push_back(Pos{cj, ci});          // Pos.x=列, Pos.y=行

            for(int k = 0; k < n_dir; ++k) {
                const int ni = ci + d_row[k], nj = cj + d_col[k];
                if(ni < 0 || ni >= rows || nj < 0 || nj >= cols) continue;
                const int nidx = ni * cols + nj;
                if(visited[nidx] || (*this)(ni, nj) == 0) continue;
                visited[nidx] = 1;
                stack.push_back(nidx);
            }
        }
        components.push_back(std::move(comp));
    }
    }

    // 按面积从大到小排序, 保证 [0] 恒为最大分量
    std::sort(components.begin(), components.end(),
              [](const std::vector<Pos>& a, const std::vector<Pos>& b) { return a.size() > b.size(); });
    return components;
}

void Mat::fill_connected_component(Pos seed, uint8_t val) {
    static const int d_row8[8] = {-1, -1, -1,  0, 0,  1, 1, 1};
    static const int d_col8[8] = {-1,  0,  1, -1, 1, -1, 0, 1};

    const int rows = static_cast<int>(m_rows);
    const int cols = static_cast<int>(m_cols);
    if(seed.x < 0 || seed.x >= cols || seed.y < 0 || seed.y >= rows) return;
    if((*this)(seed.y, seed.x) == val) return;

    // 显式栈存扁平索引(i*cols+j), 避免递归爆栈
    std::vector<int> stack;
    stack.push_back(seed.y * cols + seed.x);
    (*this)(seed.y, seed.x) = val;
    while(!stack.empty()) {
        const int idx = stack.back();
        stack.pop_back();
        const int cy = idx / cols, cx = idx % cols;
        for(int k = 0; k < 8; ++k) {
            const int ny = cy + d_row8[k];
            const int nx = cx + d_col8[k];
            if(ny < 0 || ny >= rows || nx < 0 || nx >= cols) continue;
            if((*this)(ny, nx) == val) continue;
            (*this)(ny, nx) = val;
            stack.push_back(ny * cols + nx);
        }
    }
}

}