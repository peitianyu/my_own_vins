#ifndef __MICRO_CV_H__
#define __MICRO_CV_H__ 

// 1. 类型仅支持uint8_t
// 2. 功能仅支持二值图操作 膨胀腐蚀(自定义核), 轮廓(查找, 填充, 计算面积) 
#include <iostream>
#include <sstream>
#include <algorithm>
#include <vector>
#include <queue>
#include <stack>
#include <unordered_set>
#include <cstring>
#include <cmath>

namespace micro_cv { 
    
struct Pos { 
    int x, y; 
    bool operator==(const Pos& b) {
        return x == b.x && y == b.y;
    }
};
struct Rect { int x, y, w, h; };
struct Contour {
    std::vector<Pos> points; 
    int parent = -1;

    int area();
    Rect rect();
    bool in_contour(const Pos& p);
};

class Mat {
public:
    Mat(uint8_t* data, uint rows, uint cols);
    Mat(uint rows, uint cols, uint8_t val = 0);
    Mat(const std::string& str);

    Mat operator+(const Mat& b) const;
    Mat operator-(const Mat& b) const;
    Mat operator*(const Mat& b) const;
    Mat operator/(const Mat& b) const;
    Mat operator%(const Mat& b) const;
    Mat operator&(const Mat& b) const;
    Mat operator|(const Mat& b) const;
    Mat operator==(uint8_t v) const;
    Mat operator!=(uint8_t v) const;
    Mat operator> (uint8_t v) const;
    Mat operator< (uint8_t v) const;
    Mat operator>=(uint8_t v) const;
    Mat operator<=(uint8_t v) const;
    Mat operator+(uint8_t v) const;
    Mat operator-(uint8_t v) const;
    Mat operator*(uint8_t v) const;
    Mat operator/(uint8_t v) const;
    Mat operator%(uint8_t v) const;
    Mat operator&(uint8_t v) const;
    Mat operator|(uint8_t v) const;

    uint8_t& operator()(uint i, uint j);
    uint8_t  operator()(uint i, uint j) const;
    uint rows() const;
    uint cols() const;
    uint size() const;
    uint8_t* data();
    uint8_t* row(uint r);

    std::string to_string() const;
    uint count_non_zero() const;
    void threshold(uint8_t thresh);
    Rect get_rect();
    Mat get_roi(Rect rect);
    void set_to(uint8_t val, const Mat& mask);

    Mat erode(Mat kernel);// NOTE: 常规膨胀腐蚀, 会比较慢
    Mat dilate(Mat kernel);
    Mat erode3x3();
    Mat dilate3x3();

    std::vector<Contour> find_contours();
    void draw_contours(const std::vector<Contour>& contours, uint8_t val, bool fill = false);

/*     迭代式洪泛(显式栈, 非递归)标记连通分量: 非 0 像素视为前景。
    返回每个分量的像素质点列表(Pos.x=列 j, Pos.y=行 i), 按面积**从大到小**排序,
    因此 [0] 恒为最大连通分量(整体为空表示无前景)。
    eight_connected=true 用 8 邻域, 否则 4 邻域。 */
    std::vector<std::vector<Pos>> flood_fill(bool eight_connected = true) const;

    void fill_connected_component(Pos seed, uint8_t val);
    friend std::ostream& operator<<(std::ostream& os, const Mat& m) { os << m.to_string(); return os; }
private:
    static bool point_in_polygon(const Pos& p, const std::vector<Pos>& poly);

    static std::vector<Pos> trace_boundary(const Mat& bin, Pos start, int& external);

    Mat morphology(Mat kernel, bool is_erode);

    template <typename Func>
    Mat unary_op(Func&& f) const {
        Mat tmp(m_rows, m_cols);
        std::transform(m_data.begin(), m_data.end(), tmp.m_data.begin(), std::forward<Func>(f));
        return tmp;
    }

    template <typename Func>
    Mat binary_op(const Mat& b, Func&& f) const {
        Mat tmp(m_rows, m_cols);
        for (uint i = 0; i < size(); ++i)
            tmp.m_data[i] = f(m_data[i], b.m_data[i]);
        return tmp;
    }
private:
    uint m_rows = 0, m_cols = 0;
    std::vector<uint8_t> m_data;
};

#define FOR_EACH_X(img, x) for (uint x = 0; x < img.rows(); ++x)

#define FOR_EACH_XY(img, x, y) for (uint x = 0; x < img.rows(); ++x) \
                                for (uint y = 0; y < img.cols(); ++y)

} // namespace micro_cv

#endif // __MICRO_CV_H__