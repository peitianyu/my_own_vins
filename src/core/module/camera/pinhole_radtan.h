#ifndef __VINS_MODULE_CAMERA_PINHOLE_RADTAN_H__
#define __VINS_MODULE_CAMERA_PINHOLE_RADTAN_H__

// 针孔 + 径向/切向畸变模型（与 OpenCV 的 plumb_bob 一致）：
//   x_d = x * (1 + k1 r^2 + k2 r^4 + k3 r^6) + 2 p1 x y + p2 (r^2 + 2 x^2)
//   y_d = y * (1 + k1 r^2 + k2 r^4 + k3 r^6) + p1 (r^2 + 2 y^2) + 2 p2 x y
//   u = fx * x_d + cx,  v = fy * y_d + cy
// 其中 x = P.x / P.z, y = P.y / P.z, r^2 = x^2 + y^2

#include "module/camera/camera_model.h"

namespace vins {

struct PinholeRadtanParam {
    double m_fx = 1.0;
    double m_fy = 1.0;
    double m_cx = 0.0;
    double m_cy = 0.0;
    double m_k1 = 0.0;
    double m_k2 = 0.0;
    double m_p1 = 0.0;
    double m_p2 = 0.0;
    double m_k3 = 0.0;
};

class PinholeRadtan : public CameraModel {
  public:
    explicit PinholeRadtan(const PinholeRadtanParam &param, int width = 0, int height = 0);

    const char *name() const override { return "pinhole_radtan"; }

    bool liftProjective(const Vec2 &uv, Vec3 &ray) const override;
    bool spaceToPlane(const Vec3 &P, Vec2 &uv) const override;
    bool spaceToPlaneJacobian(const Vec3 &P, Vec2 &uv,
                              Eigen::Matrix<double, 2, 3> &J) const override;

    const PinholeRadtanParam &param() const { return m_param; }

    // 归一化平面点 (x,y) 加畸变 -> (x_d, y_d)
    void distort(const Vec2 &p, Vec2 &p_d) const;
    // 归一化平面畸变点 (x_d,y_d) 去畸变 -> (x,y)（迭代求解）
    void undistort(const Vec2 &p_d, Vec2 &p) const;

  private:
    PinholeRadtanParam m_param;
};

}  // namespace vins

#endif  // __VINS_MODULE_CAMERA_PINHOLE_RADTAN_H__
