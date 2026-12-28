#ifndef __VINS_MODULE_CAMERA_CAMERA_MODEL_H__
#define __VINS_MODULE_CAMERA_CAMERA_MODEL_H__

// 相机投影模型抽象接口（纯 Eigen 实现，不依赖 OpenCV / camodocal）
// 约定：
//   - 像素坐标 uv：(u, v)，单位像素，原点在图像左上角
//   - 相机系 3D 点 P：(x, y, z)，z 为光轴方向（z > 0 在前方）
//   - liftProjective(): 像素 -> 相机系射线（比例任意，非零；z 可能非正，见各模型说明）
//   - spaceToPlane():   相机系点 -> 像素（不可投影时返回 false）

#include <string>

#include "types/rotation.h"

namespace vins {

class CameraModel {
  public:
    virtual ~CameraModel();

    virtual const char *name() const = 0;

    // 像素 -> 相机系射线
    virtual bool liftProjective(const Vec2 &uv, Vec3 &ray) const = 0;

    // 相机系 3D 点 -> 像素
    virtual bool spaceToPlane(const Vec3 &P, Vec2 &uv) const = 0;

    // 相机系 3D 点 -> 像素，并给出解析雅可比 J = d(uv)/dP (2x3)
    virtual bool spaceToPlaneJacobian(const Vec3 &P, Vec2 &uv,
                                      Eigen::Matrix<double, 2, 3> &J) const = 0;

    int width() const;
    int height() const;
    void setImageSize(int width, int height);

  protected:
    int m_width = 0;
    int m_height = 0;
};

}  // namespace vins

#endif  // __VINS_MODULE_CAMERA_CAMERA_MODEL_H__
