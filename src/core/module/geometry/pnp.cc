#include "module/geometry/pnp.h"

#include <algorithm>

#include "module/camera/pinhole_radtan.h"
#include "module/estimator/factor/reprojection_factor.h"
#include "module/optimizer/optimizer.h"

namespace vins {

bool solvePoseByPnp(const std::vector<Point3D> &pts_world,
                    const std::vector<Vec2> &pts_norm,
                    Pose3D &T_wc,
                    double max_mean_cost,
                    double *final_cost)
{
    const size_t n = std::min(pts_world.size(), pts_norm.size());
    if (n < 4)
    {
        return false;
    }

    // 单位焦距针孔模型：像素坐标 == 归一化平面坐标
    PinholeRadtanParam pp;
    pp.m_fx = 1.0;
    pp.m_fy = 1.0;
    pp.m_cx = 0.0;
    pp.m_cy = 0.0;
    const PinholeRadtan cam(pp);

    std::vector<Point3D> pts(pts_world.begin(), pts_world.begin() + n);

    Optimizer opt;
    const int id_pose = opt.addVariable<Pose3D>(
        &T_wc, 6, [](Pose3D *p, const Eigen::VectorXd &d) {
            Eigen::Matrix<double, 6, 1> dd = d;
            *p = p->boxPlus(dd);
        });

    std::vector<ReprojectionFactor> factors;
    factors.reserve(n);
    for (size_t i = 0; i < n; ++i)
    {
        const int id_pt = opt.addVariable<Point3D>(
            &pts[i], 3, [](Point3D *p, const Eigen::VectorXd &d) { *p = Point3D(p->vec() + Vec3(d)); });
        opt.fixVariable(id_pt);
        factors.emplace_back(&cam, pts_norm[i]);
        opt.addResidualBlock(&factors.back(), {id_pose, id_pt});
    }

    const auto s = opt.solve(20, 1e-3);
    if (final_cost != nullptr)
    {
        *final_cost = s.final_cost;
    }
    const double mean_cost = s.final_cost / static_cast<double>(n);
    return s.converged && mean_cost < max_mean_cost;
}

}  // namespace vins
