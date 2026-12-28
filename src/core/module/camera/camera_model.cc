#include "module/camera/camera_model.h"

namespace vins {

CameraModel::~CameraModel() = default;

int CameraModel::width() const { return m_width; }
int CameraModel::height() const { return m_height; }

void CameraModel::setImageSize(int width, int height)
{
    m_width = width;
    m_height = height;
}

}  // namespace vins
