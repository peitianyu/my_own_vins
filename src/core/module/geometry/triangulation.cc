#include "module/geometry/triangulation.h"

#include <cmath>

namespace vins {

bool triangulateStereo(const Pose3D &T_cam0_cam1,
                       const Vec2 &norm0, const Vec2 &norm1,
                       Vec3 &P_cam0)
{
    const Vec3 b0(norm0.x(), norm0.y(), 1.0);
    const Vec3 b1(norm1.x(), norm1.y(), 1.0);
    const Mat3 R = T_cam0_cam1.R();
    const Vec3 t = T_cam0_cam1.t();

    // λ0 b0 - λ1 (R b1) = t
    Eigen::Matrix<double, 3, 2> A;
    A.col(0) = b0;
    A.col(1) = -(R * b1);

    const Eigen::Matrix2d AtA = A.transpose() * A;
    const double det = AtA(0, 0) * AtA(1, 1) - AtA(0, 1) * AtA(1, 0);
    if (std::abs(det) < 1e-14)
    {
        return false;  // 两条射线平行（无基线 / 退化）
    }
    const Eigen::Vector2d lam = AtA.inverse() * (A.transpose() * t);
    const double l0 = lam(0);
    const double l1 = lam(1);
    if (l0 <= 0.0 || l1 <= 0.0)
    {
        return false;  // 深度为负
    }
    P_cam0 = l0 * b0;
    return true;
}

bool triangulateTwoView(const Pose3D &T_w_c0, const Pose3D &T_w_c1,
                        const Vec2 &norm0, const Vec2 &norm1,
                        Point3D &P_world)
{
    // 投影矩阵 P = [R_cw | t_cw] = [R_wc^T | -R_wc^T t_wc]
    auto toProj = [](const Pose3D &Twc, Eigen::Matrix<double, 3, 4> &P) {
        const Mat3 Rcw = Twc.R().transpose();
        P.leftCols<3>() = Rcw;
        P.rightCols<1>() = -Rcw * Twc.t();
    };
    Eigen::Matrix<double, 3, 4> P0, P1;
    toProj(T_w_c0, P0);
    toProj(T_w_c1, P1);

    // DLT：每帧 2 行，A (4x4)，最小奇异值对应的右奇异向量为齐次点
    Eigen::Matrix4d A;
    A.row(0) = norm0.x() * P0.row(2) - P0.row(0);
    A.row(1) = norm0.y() * P0.row(2) - P0.row(1);
    A.row(2) = norm1.x() * P1.row(2) - P1.row(0);
    A.row(3) = norm1.y() * P1.row(2) - P1.row(1);

    Eigen::JacobiSVD<Eigen::Matrix4d> svd(A, Eigen::ComputeFullV);
    const Eigen::Vector4d X = svd.matrixV().col(3);
    if (std::abs(X(3)) < 1e-12)
    {
        return false;
    }
    const Vec3 Pw = X.head<3>() / X(3);

    // 两帧相机系深度都要为正
    const Vec3 pc0 = T_w_c0.R().transpose() * (Pw - T_w_c0.t());
    const Vec3 pc1 = T_w_c1.R().transpose() * (Pw - T_w_c1.t());
    if (pc0.z() <= 0.0 || pc1.z() <= 0.0)
    {
        return false;
    }
    P_world = Point3D(Pw);
    return true;
}

}  // namespace vins
