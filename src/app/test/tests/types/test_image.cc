#include "app/test/core/gtest.h"
#include "types/image.h"

using namespace vins;

TEST(Image, EmptyAndCreate)
{
    Image img;
    ASSERT_TRUE(img.empty());
    ASSERT_EQ(img.width(), 0);
    ASSERT_EQ(img.height(), 0);

    img.create(640, 480);
    ASSERT_FALSE(img.empty());
    ASSERT_EQ(img.m_width, 640);
    ASSERT_EQ(img.m_height, 480);
    ASSERT_EQ(img.m_stride, 640);
    ASSERT_EQ(img.m_data.size(), 640u * 480u);
    ASSERT_EQ(img.cols(), 640);
    ASSERT_EQ(img.rows(), 480);

    img.release();
    ASSERT_TRUE(img.empty());
}

TEST(Image, AccessAndStride)
{
    Image img(4, 3, 8);  // stride 大于 width
    ASSERT_EQ(img.m_stride, 8);
    ASSERT_EQ(img.m_data.size(), 24u);

    for (int y = 0; y < 3; ++y)
        for (int x = 0; x < 4; ++x)
            img.at(x, y) = static_cast<uchar>(y * 4 + x);

    ASSERT_EQ(img.at(0, 0), 0);
    ASSERT_EQ(img.at(3, 0), 3);
    ASSERT_EQ(img.at(0, 2), 8);
    ASSERT_EQ(img.at(3, 2), 11);
    ASSERT_EQ(img.row(1)[2], 6);

    ASSERT_TRUE(img.inside(0, 0));
    ASSERT_TRUE(img.inside(3, 2));
    ASSERT_FALSE(img.inside(-1, 0));
    ASSERT_FALSE(img.inside(4, 0));
    ASSERT_FALSE(img.inside(0, 3));
}

TEST(Image, StrideTooSmallClamped)
{
    Image img(5, 2, 1);
    ASSERT_EQ(img.m_stride, 5);
    ASSERT_EQ(img.m_data.size(), 10u);
}
