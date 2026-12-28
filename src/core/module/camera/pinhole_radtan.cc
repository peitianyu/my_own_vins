#include "module/camera/pinhole_radtan.h"

#include <cmath>

namespace vins {

PinholeRadtan::PinholeRadtan(const PinholeRadtanParam &param, int width, int height)
    : m_param(param)
{
    setImageSize(width, height);
}

void PinholeRadtan::distort(const Vec2 &p, Vec2 &p_d) const
{
    const double x = p.x();
    const double y = p.y();
    const double r2 = x * x + y * y;
    const double radial = 1.0 + r2 * (m_param.m_k1 + r2 * (m_param.m_k2 + r2 * m_param.m_k3));
    const double dx = 2.0 * m_param.m_p1 * x * y + m_param.m_p2 * (r2 + 2.0 * x * x);
    const double dy = m_param.m_p1 * (r2 + 2.0 * y * y) + 2.0 * m_param.m_p2 * x * y;
    p_d = Vec2(x * radial + dx, y * radial + dy);
}

void PinholeRadtan::undistort(const Vec2 &p_d, Vec2 &p) const
{
    // Newton 迭代解 distort(p) = p_d（对强畸变比不动点迭代稳）
    Vec2 pu = p_d;
    for (int i = 0; i < 20; ++i)
    {
        Vec2 pd;
        distort(pu, pd);

        const double x = pu.x();
        const double y = pu.y();
        const double r2 = x * x + y * y;
        const double radial = 1.0 + r2 * (m_param.m_k1 + r2 * (m_param.m_k2 + r2 * m_param.m_k3));
        const double dradial = 2.0 * (m_param.m_k1 + 2.0 * r2 * m_param.m_k2 + 3.0 * r2 * r2 * m_param.m_k3);  // d(radial)/d(r2) * 2

        Eigen::Matrix2d J;
        J(0, 0) = radial + x * dradial * x + 2.0 * m_param.m_p1 * y + 6.0 * m_param.m_p2 * x;
        J(0, 1) = x * dradial * y + 2.0 * m_param.m_p1 * x + 2.0 * m_param.m_p2 * y;
        J(1, 0) = J(0, 1);
        J(1, 1) = radial + y * dradial * y + 6.0 * m_param.m_p1 * y + 2.0 * m_param.m_p2 * x;

        const Vec2 r = pd - p_d;
        if (r.norm() < 1e-14)
        {
            break;
        }
        const double det = J(0, 0) * J(1, 1) - J(0, 1) * J(1, 0);
        if (std::abs(det) < 1e-12)
        {
            break;
        }
        const Vec2 d = J.inverse() * r;
        pu -= d;
        if (d.norm() < 1e-14)
        {
            break;
        }
    }
    p = pu;
}

bool PinholeRadtan::liftProjective(const Vec2 &uv, Vec3 &ray) const
{
    const Vec2 p_d((uv.x() - m_param.m_cx) / m_param.m_fx,
                   (uv.y() - m_param.m_cy) / m_param.m_fy);
    Vec2 p;
    undistort(p_d, p);
    ray = Vec3(p.x(), p.y(), 1.0);
    return true;
}

bool PinholeRadtan::spaceToPlane(const Vec3 &P, Vec2 &uv) const
{
    if (P.z() < 1e-9)
    {
        return false;  // 在相机后方 / 光心
    }
    const Vec2 p(P.x() / P.z(), P.y() / P.z());
    Vec2 p_d;
    distort(p, p_d);
    uv = Vec2(m_param.m_fx * p_d.x() + m_param.m_cx,
              m_param.m_fy * p_d.y() + m_param.m_cy);
    return true;
}

bool PinholeRadtan::spaceToPlaneJacobian(const Vec3 &P, Vec2 &uv,
                                         Eigen::Matrix<double, 2, 3> &J) const
{
    if (P.z() < 1e-9)
    {
        return false;
    }
    const double invz = 1.0 / P.z();
    const double x = P.x() * invz;
    const double y = P.y() * invz;
    const double r2 = x * x + y * y;
    const double radial = 1.0 + r2 * (m_param.m_k1 + r2 * (m_param.m_k2 + r2 * m_param.m_k3));
    const double dradial = 2.0 * (m_param.m_k1 + 2.0 * r2 * m_param.m_k2 + 3.0 * r2 * r2 * m_param.m_k3);

    Eigen::Matrix2d Jd;  // d(x_d, y_d)/d(x, y)
    Jd(0, 0) = radial + x * dradial * x + 2.0 * m_param.m_p1 * y + 6.0 * m_param.m_p2 * x;
    Jd(0, 1) = x * dradial * y + 2.0 * m_param.m_p1 * x + 2.0 * m_param.m_p2 * y;
    Jd(1, 0) = Jd(0, 1);
    Jd(1, 1) = radial + y * dradial * y + 6.0 * m_param.m_p1 * y + 2.0 * m_param.m_p2 * x;

    Eigen::Matrix<double, 2, 3> Jn;  // d(x, y)/dP
    Jn << invz, 0.0, -x * invz,
          0.0, invz, -y * invz;

    Eigen::Matrix2d F;
    F << m_param.m_fx, 0.0, 0.0, m_param.m_fy;
    J = F * Jd * Jn;

    Vec2 p_d;
    distort(Vec2(x, y), p_d);
    uv = Vec2(m_param.m_fx * p_d.x() + m_param.m_cx,
              m_param.m_fy * p_d.y() + m_param.m_cy);
    return true;
}

}  // namespace vins
