#include "types/image.h"

#include <sstream>

namespace vins {

Image::Image() = default;

Image::Image(int width, int height, int stride)
{
    create(width, height, stride);
}

void Image::create(int width, int height, int stride)
{
    m_width = width > 0 ? width : 0;
    m_height = height > 0 ? height : 0;
    m_stride = stride > 0 ? stride : m_width;
    if (m_stride < m_width)
    {
        m_stride = m_width;
    }
    if (m_width <= 0 || m_height <= 0)
    {
        m_width = m_height = m_stride = 0;
        m_data.clear();
        return;
    }
    m_data.assign(static_cast<size_t>(m_stride) * m_height, 0);
}

void Image::release()
{
    m_width = m_height = m_stride = 0;
    m_data.clear();
}

bool Image::empty() const
{
    return m_width <= 0 || m_height <= 0 || m_data.empty();
}

int Image::width() const { return m_width; }
int Image::height() const { return m_height; }
int Image::cols() const { return m_width; }
int Image::rows() const { return m_height; }

uchar *Image::row(int y)
{
    return m_data.data() + static_cast<size_t>(y) * m_stride;
}

const uchar *Image::row(int y) const
{
    return m_data.data() + static_cast<size_t>(y) * m_stride;
}

uchar &Image::at(int x, int y)
{
    return row(y)[x];
}

uchar Image::at(int x, int y) const
{
    return row(y)[x];
}

bool Image::inside(int x, int y) const
{
    return x >= 0 && x < m_width && y >= 0 && y < m_height;
}

std::string Image::ToStr() const
{
    std::ostringstream oss;
    oss << "image " << m_width << "x" << m_height << " stride " << m_stride
        << (empty() ? " (empty)" : "");
    return oss.str();
}

std::ostream &operator<<(std::ostream &os, const Image &img)
{
    os << img.ToStr();
    return os;
}

}  // namespace vins
