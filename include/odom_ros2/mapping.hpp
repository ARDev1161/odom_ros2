#pragma once
#include <odom/types.hpp>
#include <Eigen/Cholesky>
#include <cmath>
#include <limits>
namespace odom_ros2 {
inline std::optional<odom::Stamp> stamp(int32_t sec,uint32_t ns,bool allow_zero=false){
    if(sec<0||ns>=1000000000u||(!allow_zero&&sec==0&&ns==0))return {};
    return static_cast<odom::Stamp>(sec)*1000000000LL+ns;
}
inline std::vector<int> axes(const std::string& adapter,const std::string& model){
    if(adapter=="odometry_twist"||adapter=="twist"){
        if(model=="wheel_linear_speed")return {0};
        if(model=="flow_xy"||model=="floor_flow_xy")return {0,1};
        if(model=="wheel_twist")return {0,5};
        if(model=="wheel_planar_twist"||model=="metric_twist_se2"||model=="camera_twist_se2"||model=="vio_twist_se2"||model=="lidar_twist_se2")return {0,1,5};
    }
    if(adapter=="imu_gyro"){
        if(model=="gyro_z")return {2};
        if(model=="gyro_xyz")return {0,1,2};
    }
    if(adapter=="pose_position"&&model=="absolute_position_xy")return {0,1};
    if(adapter=="pose_heading"&&model=="ahrs_yaw")return {5};
    if(adapter=="imu_ahrs"&&model=="ahrs_yaw")return {2};
    return {};
}
// Strict planar quaternion: the yaw covariance must already describe this
// heading coordinate. Do not silently project a tilted 3D orientation.
inline std::optional<double> planar_heading(double x,double y,double z,double w){
    if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(z)||!std::isfinite(w)||
       std::abs(x)>1e-6||std::abs(y)>1e-6||std::abs(x*x+y*y+z*z+w*w-1.)>1e-6)return {};
    return std::atan2(2.*w*z,1.-2.*z*z);
}
inline bool covariance_valid(const std::vector<double>& c,std::size_t n){
    if(n==0||c.size()!=n*n)return false;
    using Row=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
    Eigen::Map<const Row> m(c.data(),n,n);
    return m.allFinite()&&m.isApprox(m.transpose(),1e-10)&&Eigen::LLT<Eigen::MatrixXd>(m).info()==Eigen::Success;
}
template<std::size_t N>bool map_observation(odom::Measurement& m,const std::array<double,N>& v,
    const std::array<double,N*N>& c,const std::vector<int>& indices,const std::vector<double>& override_cov={}){
    if(indices.empty())return false;
    std::vector<double> value,cov;
    for(int i:indices){if(i<0||i>=static_cast<int>(N)||!std::isfinite(v[i]))return false;value.push_back(v[i]);}
    if(override_cov.empty()){
        if(c[0]==-1)return false;
        for(int i:indices)for(int j:indices)cov.push_back(c[i*N+j]);
    }else cov=override_cov;
    if(!covariance_valid(cov,indices.size()))return false;
    m.value=std::move(value);m.covariance=std::move(cov);return true;
}
}
