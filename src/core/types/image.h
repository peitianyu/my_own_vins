#ifndef __VINS_TYPES_IMAGE_H__
#define __VINS_TYPES_IMAGE_H__

// 自有灰度图像容器（8bit 单通道），替代 cv::Mat；core 不依赖 OpenCV。
// 图像解码/编码（PNG/JPG 等）由上层 I/O 层负责，再把数据填进这里。

#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

namespace vins {

using uchar = std::uint8_t;

struct Image {
    int m_width = 0;
    int m_height = 0;
    int m_stride = 0;             // 每行字节数（>= m_width）
    std::vector<uchar> m_data;

    Image();
    Image(int width, int height, int stride = 0);

    void create(int width, int height, int stride = 0);
    void release();

    bool empty() const;
    int width() const;
    int height() const;
    int cols() const;             // 兼容命名: 列数
    int rows() const;             // 行数

    uchar *row(int y);            // 第 y 行首地址
    const uchar *row(int y) const;
    uchar &at(int x, int y);
    uchar at(int x, int y) const;

    // 边界检查: 像素 (x,y) 是否在图像内
    bool inside(int x, int y) const;

    std::string ToStr() const;
};

std::ostream &operator<<(std::ostream &os, const Image &img);

}  // namespace vins

#endif  // __VINS_TYPES_IMAGE_H__
