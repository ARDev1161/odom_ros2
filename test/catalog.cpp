#include "odom_ros2/backend_catalog.hpp"
#include <gtest/gtest.h>
#include <set>
TEST(Catalog,InstalledFactories){
    odom::BackendRegistry r;odom_ros2::populate_registry(r,{},"base_link");
    std::size_t expected=0;
#ifdef WITH_MHERB
    ++expected;
#endif
#ifdef WITH_UKF
    ++expected;
#endif
#ifdef WITH_SR_EKF
    ++expected;
#endif
#ifdef WITH_SR_UKF
    ++expected;
#endif
#ifdef WITH_CKF
    ++expected;
#endif
#ifdef WITH_IMM
    ++expected;
#endif
#ifdef WITH_LINEAR
    ++expected;
#endif
#ifdef WITH_MRPT_EKF
    ++expected;
#endif
#ifdef WITH_MRPT_IEKF
    ++expected;
#endif
#ifdef WITH_GTSAM
    ++expected;
#endif
#ifdef WITH_CERES
    ++expected;
#endif
    ASSERT_EQ(r.available().size(),expected);
    std::set<std::string> ids;
    for(const auto& info:r.available()){
        EXPECT_TRUE(ids.insert(info.id).second);
        EXPECT_TRUE(bool(r.create(info.id)));
    }
    EXPECT_FALSE(r.create("unavailable.invalid"));
}
