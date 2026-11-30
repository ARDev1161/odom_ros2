#pragma once
#include <odom/backends/mherb.hpp>
#include <odom/backends/imm.hpp>
#include <odom/backends/linear.hpp>
#include <odom/backends/mrpt.hpp>
#include <odom/backends/gtsam.hpp>
#include <odom/backends/ceres.hpp>
#include <stdexcept>
namespace odom_ros2 {
inline void populate_registry(odom::BackendRegistry& registry,const odom::PlanarOptions& o,const odom::FrameId& base){
    auto require=[](odom::Status s){if(s!=odom::Status::ok)throw std::runtime_error("backend registration failed");};
#ifdef WITH_MHERB
    require(odom::register_mherb_ekf(registry,o));
#endif
#ifdef WITH_UKF
    require(odom::register_mherb_ukf(registry,o));
#endif
#ifdef WITH_SR_EKF
    require(odom::register_mherb_sr_ekf(registry,o));
#endif
#ifdef WITH_SR_UKF
    require(odom::register_mherb_sr_ukf(registry,o));
#endif
#ifdef WITH_CKF
    require(odom::register_cubature_ckf(registry,o));
#endif
#ifdef WITH_IMM
    require(odom::register_boxplus_imm(registry,{},o));
#endif
#ifdef WITH_LINEAR
    require(odom::register_linear_kf(registry,base,o));
#endif
#ifdef WITH_MRPT_EKF
    require(odom::register_mrpt_ekf(registry,o));
#endif
#ifdef WITH_MRPT_IEKF
    require(odom::register_mrpt_iekf(registry,5,o));
#endif
#ifdef WITH_GTSAM
    require(odom::register_gtsam_fixed_lag(registry,{},o));
#endif
#ifdef WITH_CERES
    require(odom::register_ceres_fixed_lag(registry,{},o));
#endif
}
}
