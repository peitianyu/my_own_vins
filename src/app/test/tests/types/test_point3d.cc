#include "app/test/core/gtest.h"
#include "types/point3d.h"

using namespace vins;

TEST(Point3D, ConstructAndAccess)
{
    const Point3D a;
    ASSERT_NEAR(a.norm(), 0.0, 1e-12);

    const Point3D b(1.0, -2.0, 2.0);
    ASSERT_NEAR(b.x(), 1.0, 1e-12);
    ASSERT_NEAR(b.y(), -2.0, 1e-12);
    ASSERT_NEAR(b.z(), 2.0, 1e-12);
    ASSERT_NEAR(b.norm(), 3.0, 1e-12);
    ASSERT_NEAR(b.squaredNorm(), 9.0, 1e-12);

    const Point3D c(Vec3(0.5, 0.5, 0.5));
    ASSERT_NEAR((c.vec() - Vec3(0.5, 0.5, 0.5)).norm(), 0.0, 1e-12);
}

TEST(Point3D, Arithmetic)
{
    const Point3D a(1.0, 2.0, 3.0);
    const Point3D b(0.5, -1.0, 4.0);

    const Point3D sum = a + b;
    ASSERT_NEAR(sum.x(), 1.5, 1e-12);
    ASSERT_NEAR(sum.y(), 1.0, 1e-12);
    ASSERT_NEAR(sum.z(), 7.0, 1e-12);

    const Point3D diff = a - b;
    ASSERT_NEAR(diff.x(), 0.5, 1e-12);
    ASSERT_NEAR(diff.y(), 3.0, 1e-12);
    ASSERT_NEAR(diff.z(), -1.0, 1e-12);

    const Point3D scaled = a * 2.0;
    ASSERT_NEAR(scaled.x(), 2.0, 1e-12);
    ASSERT_NEAR(scaled.z(), 6.0, 1e-12);
    ASSERT_NEAR((2.0 * a - scaled).norm(), 0.0, 1e-12);  // 标量在左

    const Point3D neg = -a;
    ASSERT_NEAR(neg.x(), -1.0, 1e-12);

    Point3D m = a;
    m += b;
    ASSERT_TRUE(m == sum);
    ASSERT_TRUE(m != a);
}

TEST(Point3D, DotCrossNormalize)
{
    const Point3D a(1.0, 0.0, 0.0);
    const Point3D b(0.0, 2.0, 0.0);
    ASSERT_NEAR(a.dot(b), 0.0, 1e-12);

    const Point3D c = a.cross(b);
    ASSERT_NEAR(c.x(), 0.0, 1e-12);
    ASSERT_NEAR(c.y(), 0.0, 1e-12);
    ASSERT_NEAR(c.z(), 2.0, 1e-12);

    const Point3D n = Point3D(3.0, 4.0, 0.0).normalized();
    ASSERT_NEAR(n.norm(), 1.0, 1e-12);
    ASSERT_NEAR(n.x(), 0.6, 1e-12);
    ASSERT_NEAR(n.y(), 0.8, 1e-12);
}

TEST(Point3D, ImplicitConversionAndPrint)
{
    const Point3D a(1.0, 2.0, 3.0);
    const Vec3 &v = a;  // operator const Vec3&
    ASSERT_NEAR(v.norm(), a.norm(), 1e-12);

    const std::string s = a.ToStr();
    ASSERT_TRUE(!s.empty());
}
