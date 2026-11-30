#include "odom_ros2/mapping.hpp"
#include <gtest/gtest.h>
TEST(Mapping,Time){EXPECT_FALSE(odom_ros2::stamp(0,0));EXPECT_FALSE(odom_ros2::stamp(1,1000000000));EXPECT_EQ(*odom_ros2::stamp(2,3),2000000003);}
TEST(Mapping,Covariance){
    odom::Measurement m;std::array<double,6> v{1,2,3,4,5,6};std::array<double,36> c{};
    c[0]=2;c[7]=3;c[35]=4;c[5]=c[30]=.2;
    ASSERT_TRUE(odom_ros2::map_observation(m,v,c,{0,5}));
    EXPECT_EQ(m.value,(std::vector<double>{1,6}));EXPECT_EQ(m.covariance,(std::vector<double>{2,.2,.2,4}));
    c[35]=0;EXPECT_FALSE(odom_ros2::map_observation(m,v,c,{0,5}));
    EXPECT_TRUE(odom_ros2::map_observation(m,v,c,{0,5},{1,0,0,1}));
    std::array<double,3> g{};std::array<double,9> r{};r[0]=-1;r[8]=1;
    EXPECT_FALSE(odom_ros2::map_observation(m,g,r,{2}));
}

TEST(Mapping,PartialMotionAndHeading){
    using namespace odom_ros2;
    EXPECT_EQ(axes("twist","floor_flow_xy"),(std::vector<int>{0,1}));
    EXPECT_EQ(axes("odometry_twist","wheel_linear_speed"),(std::vector<int>{0}));
    EXPECT_EQ(axes("imu_ahrs","ahrs_yaw"),(std::vector<int>{2}));
    EXPECT_EQ(axes("pose_heading","ahrs_yaw"),(std::vector<int>{5}));
    EXPECT_FALSE(planar_heading(0.,0.,0.,0.));
    EXPECT_FALSE(planar_heading(.1,0.,0.,std::sqrt(.99)));
    EXPECT_NEAR(*planar_heading(0.,0.,std::sin(.3),std::cos(.3)),.6,1e-12);
    EXPECT_NEAR(*planar_heading(0.,0.,-std::sin(.3),-std::cos(.3)),.6,1e-12);
    odom::Measurement z;std::array<double,6> v{.4,.2,0.,0.,0.,std::numeric_limits<double>::quiet_NaN()};
    std::array<double,36> c{};c[0]=.01;c[7]=.02;c[1]=c[6]=.003;
    ASSERT_TRUE(map_observation(z,v,c,axes("twist","flow_xy")));
    EXPECT_EQ(z.value,(std::vector<double>{.4,.2}));
    EXPECT_EQ(z.covariance,(std::vector<double>{.01,.003,.003,.02}));
}
