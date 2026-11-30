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
