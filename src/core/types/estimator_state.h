#ifndef __VINS_TYPES_ESTIMATOR_STATE_H__
#define __VINS_TYPES_ESTIMATOR_STATE_H__

// 估计器状态枚举（初始化 / 非线性优化）

namespace vins {

enum class EstimatorState {
    INITIAL = 0,      // 初始化阶段（滑窗内累积帧，等待初始化成功）
    NON_LINEAR = 1,   // 正常工作（非线性优化 + 边缘化）
};

const char *EstimatorStateToStr(EstimatorState s);

}  // namespace vins

#endif  // __VINS_TYPES_ESTIMATOR_STATE_H__
