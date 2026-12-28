#include "app/test/core/gtest.h"

#include "types/estimator_state.h"
#include "types/imu_sample.h"
#include "types/keyframe.h"
#include "types/landmark.h"
#include "types/odometry.h"

using namespace vins;

TEST(TypesMisc, ImuSample)
{
    const ImuSample s(1.5, Vec3(0.1, -0.2, 0.3), Vec3(0.0, 0.0, 9.81));
    ASSERT_NEAR(s.m_time_stamp, 1.5, 1e-12);
    ASSERT_NEAR(s.m_gyro.z(), 0.3, 1e-12);
    ASSERT_NEAR(s.m_acc.z(), 9.81, 1e-12);
    ASSERT_TRUE(!s.ToStr().empty());

    const ImuSample d;
    ASSERT_NEAR(d.m_time_stamp, 0.0, 1e-12);
    ASSERT_NEAR(d.m_acc.norm(), 0.0, 1e-12);
}

TEST(TypesMisc, Landmark)
{
    Landmark lm;
    lm.m_id = 42;
    lm.m_pos = Point3D(1.0, 2.0, 3.0);
    lm.m_first_frame = 5;
    lm.m_obs_count = 8;
    ASSERT_EQ(lm.m_id, 42);
    ASSERT_NEAR(lm.m_pos.z(), 3.0, 1e-12);
    ASSERT_TRUE(lm.m_valid);
    ASSERT_TRUE(!lm.ToStr().empty());
}

TEST(TypesMisc, KeyFrame)
{
    KeyFrame kf;
    kf.m_id = 3;
    kf.m_time_stamp = 1403636580.5;
    kf.m_pose = Pose3D(Point3D(1.0, 0.0, 0.0));
    kf.m_vio_pose = kf.m_pose;
    kf.m_velocity = Vec3(0.5, 0.0, 0.0);
    kf.m_ba = Vec3(0.01, -0.02, 0.03);
    kf.m_bg = Vec3(0.001, 0.002, -0.003);
    kf.m_has_loop = true;
    kf.m_loop_id = 1;

    ASSERT_EQ(kf.m_id, 3);
    ASSERT_NEAR(kf.m_pose.t().x(), 1.0, 1e-12);
    ASSERT_TRUE(kf.m_has_loop);
    ASSERT_EQ(kf.m_loop_id, 1);
    ASSERT_TRUE(!kf.ToStr().empty());
}

TEST(TypesMisc, Odometry)
{
    Odometry odom;
    ASSERT_FALSE(odom.m_valid);
    odom.m_time_stamp = 10.0;
    odom.m_pose = Pose3D(Eigen::Quaterniond(Eigen::AngleAxisd(0.1, Vec3::UnitZ())),
                         Point3D(1.0, 2.0, 3.0));
    odom.m_velocity = Vec3(0.2, 0.1, 0.0);
    odom.m_valid = true;

    ASSERT_TRUE(odom.m_valid);
    ASSERT_NEAR(odom.m_pose.t().y(), 2.0, 1e-12);
    ASSERT_TRUE(!odom.ToStr().empty());
}

TEST(TypesMisc, EstimatorState)
{
    ASSERT_TRUE(std::string(EstimatorStateToStr(EstimatorState::INITIAL)) == "INITIAL");
    ASSERT_TRUE(std::string(EstimatorStateToStr(EstimatorState::NON_LINEAR)) == "NON_LINEAR");
}
