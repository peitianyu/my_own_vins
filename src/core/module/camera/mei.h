#ifndef __VINS_MODULE_CAMERA_MEI_H__
#define __VINS_MODULE_CAMERA_MEI_H__

// 全向/鱼眼相机模型（Mei / Unified Camera Model，与 camodocal 的 CataCamera/MEI 一致）
//   投影：给定相机系点 P：
//     z = P.z + xi * |P|
//     p_u = (P.x / z, P.y / z)
//     p_d = p_u + 径向/切向畸变偏移(k1,k2,p1,p2)
//     uv  = (fx * p_d.x + cx, fy * p_d.y + cy)
//   反投影：像素 -> 归一化畸变坐标 -> 递归去畸变得 p_u -> 反投影射线：
//     P = (x, y, 1 - xi*(rho^2+1)/(xi + sqrt(1 + (1-xi^2)*rho^2)))   (xi != 1)
//     P = (x, y, (1 - rho^2)/2)                                       (xi == 1)
//   注意：此射线是齐次性质的比例表示（与 camodocal 一致），z 可正可负，使用时需按 x/z, y/z 或归一化方向处理

#include "module/camera/camera_model.h"

namespace vins {

struct MeiParam {
    double m_xi = 0.0;
    double m_fx = 1.0;
    double m_fy = 1.0;
    double m_cx = 0.0;
    double m_cy = 0.0;
    double m_k1 = 0.0;
    double m_k2 = 0.0;
    double m_p1 = 0.0;
    double m_p2 = 0.0;
};

class Mei : public CameraModel {
  public:
    explicit Mei(const MeiParam &param, int width = 0, int height = 0);

    const char *name() const override { return "mei"; }

    bool liftProjective(const Vec2 &uv, Vec3 &ray) const override;
    bool spaceToPlane(const Vec3 &P, Vec2 &uv) const override;
    bool spaceToPlaneJacobian(const Vec3 &P, Vec2 &uv,
                              Eigen::Matrix<double, 2, 3> &J) const override;

    const MeiParam &param() const { return m_param; }

    // 归一化平面畸变偏移：p_d = p_u + offset(p_u)
    void distortionOffset(const Vec2 &p_u, Vec2 &offset) const;
    // 去畸变（递归/不动点迭代）
    void undistort(const Vec2 &p_d, Vec2 &p_u) const;

  private:
    MeiParam m_param;
};

}  // namespace vins

#endif  // __VINS_MODULE_CAMERA_MEI_H__
