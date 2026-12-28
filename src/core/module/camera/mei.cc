#include "module/camera/mei.h"

#include <cmath>

namespace vins {

Mei::Mei(const MeiParam &param, int width, int height)
    : m_param(param)
{
    setImageSize(width, height);
}

void Mei::distortionOffset(const Vec2 &p_u, Vec2 &offset) const
{
    const double x = p_u.x();
    const double y = p_u.y();
    const double r2 = x * x + y * y;
    const double radial = r2 * (m_param.m_k1 + r2 * m_param.m_k2);
    offset.x() = x * radial + 2.0 * m_param.m_p1 * x * y + m_param.m_p2 * (r2 + 2.0 * x * x);
    offset.y() = y * radial + m_param.m_p1 * (r2 + 2.0 * y * y) + 2.0 * m_param.m_p2 * x * y;
}

void Mei::undistort(const Vec2 &p_d, Vec2 &p_u) const
{
    // Newton 迭代解 p_u + offset(p_u) = p_d
    Vec2 pu = p_d;
    for (int i = 0; i < 20; ++i)
    {
        Vec2 off;
        distortionOffset(pu, off);
        const Vec2 pd = pu + off;
        const Vec2 r = pd - p_d;
        if (r.norm() < 1e-14)
        {
            break;
        }
        const double x = pu.x();
        const double y = pu.y();
        const double r2 = x * x + y * y;
        const double radial = 1.0 + r2 * (m_param.m_k1 + r2 * m_param.m_k2);
        const double dradial = 2.0 * (m_param.m_k1 + 2.0 * r2 * m_param.m_k2);  // d(radial)/d(r2)*2

        Eigen::Matrix2d J;
        J(0, 0) = radial + x * dradial * x + 2.0 * m_param.m_p1 * y + 6.0 * m_param.m_p2 * x;
        J(0, 1) = x * dradial * y + 2.0 * m_param.m_p1 * x + 2.0 * m_param.m_p2 * y;
        J(1, 0) = J(0, 1);
        J(1, 1) = radial + y * dradial * y + 6.0 * m_param.m_p1 * y + 2.0 * m_param.m_p2 * x;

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
    p_u = pu;
}

bool Mei::liftProjective(const Vec2 &uv, Vec3 &ray) const
{
    const Vec2 p_d((uv.x() - m_param.m_cx) / m_param.m_fx,
                   (uv.y() - m_param.m_cy) / m_param.m_fy);
    Vec2 p_u;
    undistort(p_d, p_u);

    const double mx = p_u.x();
    const double my = p_u.y();
    const double xi = m_param.m_xi;
    const double rho2 = mx * mx + my * my;

    if (std::abs(xi - 1.0) < 1e-12)
    {
        ray = Vec3(mx, my, (1.0 - rho2) / 2.0);
    }
    else
    {
        const double denom = xi + std::sqrt(1.0 + (1.0 - xi * xi) * rho2);
        const double z = 1.0 - xi * (rho2 + 1.0) / denom;
        ray = Vec3(mx, my, z);
    }
    return true;
}

bool Mei::spaceToPlane(const Vec3 &P, Vec2 &uv) const
{
    const double norm = P.norm();
    if (norm < 1e-12)
    {
        return false;
    }
    const double z = P.z() + m_param.m_xi * norm;
    if (z < 1e-9)
    {
        return false;  // 落在镜像点之后 / 光心
    }
    const Vec2 p_u(P.x() / z, P.y() / z);
    Vec2 off;
    distortionOffset(p_u, off);
    const Vec2 p_d = p_u + off;
    uv = Vec2(m_param.m_fx * p_d.x() + m_param.m_cx,
              m_param.m_fy * p_d.y() + m_param.m_cy);
    return true;
}

bool Mei::spaceToPlaneJacobian(const Vec3 &P, Vec2 &uv,
                               Eigen::Matrix<double, 2, 3> &J) const
{
    const double norm = P.norm();
    if (norm < 1e-12)
    {
        return false;
    }
    const double z = P.z() + m_param.m_xi * norm;
    if (z < 1e-9)
    {
        return false;
    }
    const double invz = 1.0 / z;
    const double invz2 = invz * invz;
    const Vec2 p_u(P.x() * invz, P.y() * invz);

    // dz/dP
    const Vec3 dz(m_param.m_xi * P.x() / norm,
                  m_param.m_xi * P.y() / norm,
                  1.0 + m_param.m_xi * P.z() / norm);

    // d(p_u)/dP
    Eigen::Matrix<double, 2, 3> Jn;
    Jn.row(0) = (1.0 * invz) * Vec3(1.0, 0.0, 0.0) - (P.x() * invz2) * dz;
    Jn.row(1) = (1.0 * invz) * Vec3(0.0, 1.0, 0.0) - (P.y() * invz2) * dz;

    // 畸变雅可比 d(p_d)/d(p_u)（k3 = 0）
    const double x = p_u.x();
    const double y = p_u.y();
    const double r2 = x * x + y * y;
    const double radial = 1.0 + r2 * (m_param.m_k1 + r2 * m_param.m_k2);
    const double dradial = 2.0 * (m_param.m_k1 + 2.0 * r2 * m_param.m_k2);

    Eigen::Matrix2d Jd;
    Jd(0, 0) = radial + x * dradial * x + 2.0 * m_param.m_p1 * y + 6.0 * m_param.m_p2 * x;
    Jd(0, 1) = x * dradial * y + 2.0 * m_param.m_p1 * x + 2.0 * m_param.m_p2 * y;
    Jd(1, 0) = Jd(0, 1);
    Jd(1, 1) = radial + y * dradial * y + 6.0 * m_param.m_p1 * y + 2.0 * m_param.m_p2 * x;

    Eigen::Matrix2d F;
    F << m_param.m_fx, 0.0, 0.0, m_param.m_fy;
    J = F * Jd * Jn;

    Vec2 off;
    distortionOffset(p_u, off);
    const Vec2 p_d = p_u + off;
    uv = Vec2(m_param.m_fx * p_d.x() + m_param.m_cx,
              m_param.m_fy * p_d.y() + m_param.m_cy);
    return true;
}

}  // namespace vins
