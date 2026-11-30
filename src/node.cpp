#include "odom_ros2/mapping.hpp"
#include "odom_ros2/msg/quality_evidence.hpp"
#include "odom_ros2/msg/estimate_status.hpp"
#include "odom_ros2/msg/global_observation.hpp"
#include "odom_ros2/msg/global_correction.hpp"
#include "odom_ros2/msg/global_posterior.hpp"
#include "odom_ros2/srv/promote_global_posterior.hpp"
#include <tuple>
#include "odom_ros2/msg/relative_observation.hpp"
#include <odom/metric_motion.hpp>
#include <odom/quality.hpp>
#include "odom_ros2/backend_catalog.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>
#ifdef WITH_ENCODER
#include <sensor_msgs/msg/joint_state.hpp>
#include <odom/processors/encoder.hpp>
#endif
#ifdef WITH_GNSS
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <odom/processors/gnss.hpp>
#endif
#ifdef WITH_IMU_EVIDENCE
#include <odom/processors/imu_evidence.hpp>
#endif
#ifdef WITH_LIDAR_EVIDENCE
#include <sensor_msgs/msg/laser_scan.hpp>
#include <odom/processors/lidar_evidence.hpp>
#endif
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <limits>
#include <chrono>
#include <map>
#include <set>
#include <stdexcept>
#include <algorithm>
#include <type_traits>
using namespace std::chrono_literals;
namespace odom_ros2 {
using CB=rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
class TF final:public odom::ITransformProvider {
    std::shared_ptr<tf2_ros::Buffer> b_;
    rcl_clock_type_t clock_;
public:
    TF(std::shared_ptr<tf2_ros::Buffer> b,rcl_clock_type_t c):b_(std::move(b)),clock_(c){}
    std::optional<odom::Transform> lookup(const odom::FrameId& parent,const odom::FrameId& child,odom::Stamp s)const override{
        if(parent==child)return odom::Transform{};
        if(s<=0)return {}; // TF2 time zero means latest, never use it for acquisition
        try{
            const auto t=b_->lookupTransform(parent,child,rclcpp::Time(s,clock_),rclcpp::Duration::from_seconds(0)).transform;
            odom::Transform out{{t.translation.x,t.translation.y,t.translation.z},{t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w}};
            double q=0;for(auto x:out.translation)if(!std::isfinite(x))return {};
            for(auto x:out.rotation_xyzw){if(!std::isfinite(x))return {};q+=x*x;}
            if(std::abs(q-1)>1e-6)return {};
            return out;
        }catch(const tf2::TransformException&){return {};}
    }
};
struct Input {
    odom::SourceConfig config;
    std::string topic,adapter;
    std::vector<int> indices;
    std::vector<double> override_cov;
    std::uint64_t sequence{},bad{};
    std::optional<odom::Stamp> admission_floor;
    int depth{10};
    bool reliable{};
    rclcpp::SubscriptionBase::SharedPtr subscription,quality_subscription;
    std::string scan_topic,relative_stream;
    std::unique_ptr<odom::ISourceProcessor> scan_processor;
    std::size_t scan_max_beams{};
    std::unique_ptr<odom::ISourceProcessor> imu_processor;
    std::uint64_t imu_sequence{};
    std::unique_ptr<odom::ISourceProcessor> gnss_processor,encoder_processor;
    std::vector<std::string> joints;
    std::vector<double> joint_covariance;
    std::uint64_t joint_sequence{};
    void reset_processors(){
        if(scan_processor)scan_processor->reset();
        if(imu_processor)imu_processor->reset();
        if(gnss_processor)gnss_processor->reset();
        if(encoder_processor)encoder_processor->reset();
        joint_sequence=0;
        imu_sequence=0;
    }
};
class Node final:public rclcpp_lifecycle::LifecycleNode {
    using Odom=nav_msgs::msg::Odometry;
    using Diag=diagnostic_msgs::msg::DiagnosticArray;
    using Quality=odom_ros2::msg::QualityEvidence;
    using EstimateStatus=odom_ros2::msg::EstimateStatus;
    using GlobalObservation=odom_ros2::msg::GlobalObservation;
    using GlobalCorrection=odom_ros2::msg::GlobalCorrection;
    using Posterior=odom_ros2::msg::GlobalPosterior;
    using Promote=odom_ros2::srv::PromoteGlobalPosterior;
    using RelativeObservation=odom_ros2::msg::RelativeObservation;
    using GlobalPose=geometry_msgs::msg::PoseWithCovarianceStamped;
    std::unique_ptr<odom::Fusion> fusion_;
    std::shared_ptr<tf2_ros::Buffer> buffer_;
    std::unique_ptr<tf2_ros::TransformListener> listener_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
    std::map<std::string,Input> inputs_;
    rclcpp_lifecycle::LifecyclePublisher<Odom>::SharedPtr odom_pub_;
    rclcpp_lifecycle::LifecyclePublisher<Diag>::SharedPtr diag_pub_;
    rclcpp_lifecycle::LifecyclePublisher<EstimateStatus>::SharedPtr status_pub_;
    rclcpp::Subscription<Quality>::SharedPtr quality_sub_;
    std::uint64_t bad_evidence_{};
    bool global_enabled_{},global_tf_{},posterior_enabled_{},promotion_enabled_{};
    std::string posterior_stream_,posterior_topic_;
    std::size_t posterior_budget_{256};
    odom::Stamp posterior_age_{};
    std::optional<Posterior> posterior_;
    std::optional<std::pair<std::uint64_t,std::uint64_t>> posterior_watermark_;
    odom::GlobalSelectionOptions selection_;
    std::uint64_t posterior_accepted_{},posterior_rejected_{};
    rclcpp::Subscription<Posterior>::SharedPtr posterior_sub_;
    rclcpp_lifecycle::LifecyclePublisher<Posterior>::SharedPtr posterior_pub_;
    rclcpp::Service<Promote>::SharedPtr promote_;
    std::string map_,global_stream_,global_sensor_,global_topic_;
    std::uint64_t global_accepted_{},global_rejected_{};
    odom::Status last_global_status_{odom::Status::uninitialized};
    std::optional<std::tuple<std::uint64_t,odom::Stamp,std::uint64_t>> last_global_published_;
    std::optional<odom::Stamp> last_global_tf_;
    std::optional<std::uint64_t> last_global_tf_revision_;
    std::optional<std::pair<std::uint64_t,std::uint64_t>> last_global_event_;
    rclcpp_lifecycle::LifecyclePublisher<GlobalCorrection>::SharedPtr global_event_pub_;
    rclcpp::Subscription<GlobalObservation>::SharedPtr global_sub_;
    rclcpp_lifecycle::LifecyclePublisher<GlobalPose>::SharedPtr global_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr global_reset_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_;
    std::vector<rclcpp::ServiceBase::SharedPtr> source_services_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr switch_;
    std::string current_backend_;
    std::vector<odom::BackendInfo> available_backends_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr guard_;
    std::string base_,reference_;
    bool active_{},publish_tf_{},clock_fault_{};
    double timeout_{.5},unobserved_{1e6};
    std::optional<odom::Stamp> last_clock_,last_published_;
    template<class T>T param(const std::string& name,T fallback){
        if(!has_parameter(name))declare_parameter<T>(name,fallback);
        return get_parameter(name).get_value<T>();
    }
    unsigned positive_count(const std::string& name,int64_t fallback){
        const auto count=param(name,fallback);
        if(count<1||count>10000)throw std::runtime_error("invalid policy count "+name);
        return static_cast<unsigned>(count);
    }
    odom::NoiseThresholds thresholds(const std::string& name,bool higher_is_worse){
        const auto values=param(name,std::vector<double>{});
        if(values.size()!=2)throw std::runtime_error("explicit good,bad thresholds required "+name);
        return {values[0],values[1],higher_is_worse};
    }
    void configure_policies(Input& in,const std::string& prefix){
        const auto p=prefix+"adaptive_noise.";
        if(param(p+"enabled",false)){
            auto policy=std::make_shared<odom::AdaptiveNoisePolicy>();
            policy->max_scale=param(p+"max_scale",16.);
            policy->increase_factor=param(p+"increase_factor",2.);
            policy->decrease_factor=param(p+"decrease_factor",2.);
            policy->bad_after=positive_count(p+"bad_after",2);
            policy->good_after=positive_count(p+"good_after",3);
            const auto metric=param(p+"intrinsic.metric",std::string(""));
            if(!metric.empty())policy->intrinsic=odom::IntrinsicNoiseRule{
                metric,thresholds(p+"intrinsic.thresholds",param(p+"intrinsic.higher_is_worse",true)),
                param(p+"intrinsic.not_accounted_in_covariance",false)};
            if(param(p+"baseline_nis.enabled",false))
                policy->baseline_nis=thresholds(p+"baseline_nis.thresholds",true);
            in.config.adaptive_noise=policy;
            if(!odom::valid_adaptive_noise(in.config))throw std::runtime_error("invalid adaptive noise policy "+in.config.id);
        }
        const auto c=prefix+"cross_validation.";
        if(param(c+"enabled",false)){
            auto policy=std::make_shared<odom::CrossValidationPolicy>();
            policy->peers=param(c+"peers",std::vector<std::string>{});
            using C=odom::ObservationComponent;
            const std::map<std::string,C> components={{"velocity_x",C::velocity_x},{"velocity_y",C::velocity_y},
                {"velocity_z",C::velocity_z},{"angular_x",C::angular_x},{"angular_y",C::angular_y},
                {"angular_z",C::angular_z},{"heading",C::heading},{"position_x",C::position_x},{"position_y",C::position_y}};
            for(const auto& name:param(c+"components",std::vector<std::string>{})){
                auto i=components.find(name);if(i==components.end())throw std::runtime_error("unknown cross-validation component "+name);
                policy->components.push_back(i->second);
            }
            const auto limits=thresholds(c+"nis_thresholds",true);
            policy->agreement_nis=limits.good;policy->disagreement_nis=limits.bad;
            policy->minimum_peer_trust=param(c+"minimum_peer_trust",.7);
            policy->minimum_trust=param(c+"minimum_trust",.1);
            policy->decrease_factor=param(c+"decrease_factor",.5);
            policy->recovery_step=param(c+"recovery_step",.1);
            policy->bad_after=positive_count(c+"bad_after",2);
            policy->good_after=positive_count(c+"good_after",3);
            in.config.cross_validation=policy;
            if(!odom::valid_cross_validation(in.config))throw std::runtime_error("invalid cross-validation policy "+in.config.id);
        }
        in.config.report_uncertainty=param(prefix+"report_uncertainty",false);
    }
    static bool good_frame(const std::string& x){return !x.empty()&&x.front()!='/'&&x.find(' ')==std::string::npos;}
    static std::array<double,6> twist(const geometry_msgs::msg::Twist& t){
        return {t.linear.x,t.linear.y,t.linear.z,t.angular.x,t.angular.y,t.angular.z};
    }
    bool clock_ok(){
        const auto now=get_clock()->now().nanoseconds();
        if(last_clock_&&now<*last_clock_)clock_fault_=true;
        last_clock_=now;return !clock_fault_&&now>0;
    }
    void clear(){
        active_=false;timer_.reset();reset_.reset();switch_.reset();source_services_.clear();inputs_.clear();broadcaster_.reset();
        listener_.reset();fusion_.reset();buffer_.reset();odom_pub_.reset();diag_pub_.reset();
        status_pub_.reset();quality_sub_.reset();bad_evidence_=0;
        posterior_sub_.reset();posterior_pub_.reset();promote_.reset();posterior_.reset();posterior_watermark_.reset();posterior_accepted_=posterior_rejected_=0;
        global_sub_.reset();global_pub_.reset();global_event_pub_.reset();global_reset_.reset();last_global_published_.reset();last_global_tf_.reset();last_global_tf_revision_.reset();last_global_event_.reset();global_accepted_=global_rejected_=0;last_global_status_=odom::Status::uninitialized;
        last_clock_.reset();last_published_.reset();clock_fault_=false;
    }
    template<std::size_t N>void receive(const std::string& id,const builtin_interfaces::msg::Time& time,
       const std::string& frame,const std::array<double,N>& v,const std::array<double,N*N>& cov){
        if(!active_||!fusion_||!clock_ok())return;
        auto& in=inputs_.at(id);
        if(!in.config.enabled)return;
        auto s=stamp(time.sec,time.nanosec);
        const auto expected=(in.adapter=="pose_position"||in.adapter=="pose_heading")?in.config.reference_frame:in.config.sensor_frame;
        if(!s||*s>*last_clock_||(in.admission_floor&&*s<=*in.admission_floor)||frame!=expected){++in.bad;return;}
        auto handle=fusion_->source(id);if(!handle){++in.bad;return;}
        if(in.sequence==std::numeric_limits<std::uint64_t>::max()){++in.bad;return;}
        odom::Measurement m;m.source=*handle;m.stamp=*s;m.sequence=++in.sequence;m.arrival_stamp=*last_clock_;
        if(!map_observation(m,v,cov,in.indices,in.override_cov)){++in.bad;return;}
        fusion_->submit(m);
    }
#ifdef WITH_LIDAR_EVIDENCE
    void receive_scan(const std::string& id,const sensor_msgs::msg::LaserScan& scan){
        if(!active_||!fusion_||!clock_ok())return;
        auto& in=inputs_.at(id);
        if(!in.config.enabled)return;
        auto t=stamp(scan.header.stamp.sec,scan.header.stamp.nanosec);
        auto handle=fusion_->source(id);
        if(!t||*t>*last_clock_||!handle||scan.header.frame_id!=in.config.sensor_frame||
           (in.admission_floor&&*t<=*in.admission_floor)||scan.ranges.empty()||
           scan.ranges.size()>in.scan_max_beams){++bad_evidence_;return;}
        odom::NumericSample s;s.source=*handle;s.stamp=*t;s.arrival_stamp=*last_clock_;
        s.schema=odom::lidar_scan_schema;
        s.value={scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max};
        s.value.insert(s.value.end(),scan.ranges.begin(),scan.ranges.end());
        auto result=in.scan_processor->process(s);
        if(!result||result->observation){++bad_evidence_;return;}
        for(auto& q:result->evidence){
            // Scan timestamps are acquisition evidence, not odometry admission sequence.
            q.sequence.reset();fusion_->submit_evidence(q);
        }
    }
#endif
#ifdef WITH_IMU_EVIDENCE
    void receive_imu_evidence(const std::string& id,const sensor_msgs::msg::Imu& imu){
        if(!active_||!fusion_||!clock_ok())return;
        auto& in=inputs_.at(id);
        if(!in.config.enabled||!in.imu_processor)return;
        const auto t=stamp(imu.header.stamp.sec,imu.header.stamp.nanosec);
        const auto handle=fusion_->source(id);
        if(!t||*t>*last_clock_||!handle||imu.header.frame_id!=in.config.sensor_frame||
           (in.admission_floor&&*t<=*in.admission_floor)||
           imu.angular_velocity_covariance[0]==-1||imu.linear_acceleration_covariance[0]==-1||
           in.imu_sequence==std::numeric_limits<std::uint64_t>::max()){++bad_evidence_;return;}
        odom::NumericSample s;s.source=*handle;s.stamp=*t;s.arrival_stamp=*last_clock_;
        s.sequence=in.imu_sequence+1;s.schema=odom::imu_sample_schema;
        s.value={imu.angular_velocity.x,imu.angular_velocity.y,imu.angular_velocity.z,
                 imu.linear_acceleration.x,imu.linear_acceleration.y,imu.linear_acceleration.z};
        auto result=in.imu_processor->process(s);
        if(!result||result->observation){++bad_evidence_;return;}
        in.imu_sequence=s.sequence;
        for(auto& q:result->evidence){
            // Raw sample sequence is not an admitted physical observation identity.
            q.sequence.reset();fusion_->submit_evidence(q);
        }
    }
#endif
#ifdef WITH_GNSS
    void receive_gnss(const std::string& id,const sensor_msgs::msg::NavSatFix& fix){
        if(!active_||!fusion_||!clock_ok())return;
        auto& in=inputs_.at(id);
        if(!in.config.enabled)return;
        const auto t=stamp(fix.header.stamp.sec,fix.header.stamp.nanosec);
        const auto handle=fusion_->source(id);
        if(!t||*t>*last_clock_||!handle||fix.header.frame_id!=in.config.sensor_frame||
           (in.admission_floor&&*t<=*in.admission_floor)||
           in.sequence==std::numeric_limits<std::uint64_t>::max()){++in.bad;return;}
        odom::NumericSample s;s.source=*handle;s.stamp=*t;s.arrival_stamp=*last_clock_;
        s.sequence=in.sequence+1;s.schema=odom::gnss_fix_schema;
        s.value={fix.latitude,fix.longitude,fix.altitude,static_cast<double>(fix.status.status)};
        // Only full known covariance is admitted; approximation/diagonal-only
        // and unknown matrices provide status evidence, not fabricated motion.
        if(fix.position_covariance_type==sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_KNOWN)
            s.covariance.assign(fix.position_covariance.begin(),fix.position_covariance.end());
        auto result=in.gnss_processor->process(s);
        if(!result){++in.bad;return;}
        for(auto& q:result->evidence){
            if(!result->observation)q.sequence.reset();
            fusion_->submit_evidence(q);
        }
        if(result->observation){in.sequence=s.sequence;fusion_->submit(*result->observation);}
    }
#endif
#ifdef WITH_ENCODER
    void receive_joints(const std::string& id,const sensor_msgs::msg::JointState& msg){
        if(!active_||!fusion_||!clock_ok())return;
        auto& in=inputs_.at(id);
        if(!in.config.enabled)return;
        auto t=stamp(msg.header.stamp.sec,msg.header.stamp.nanosec);
        auto handle=fusion_->source(id);
        const auto& values=in.adapter=="joint_velocity"?msg.velocity:msg.position;
        if(!t||*t>*last_clock_||!handle||(!msg.header.frame_id.empty()&&msg.header.frame_id!=in.config.sensor_frame)||
           (in.admission_floor&&*t<=*in.admission_floor)||msg.name.empty()||msg.name.size()>256||
           values.size()!=msg.name.size()||in.joint_sequence==std::numeric_limits<std::uint64_t>::max()){
            ++in.bad;return;
        }
        std::set<std::string> names(msg.name.begin(),msg.name.end());
        if(names.size()!=msg.name.size()){++in.bad;return;}
        odom::NumericSample s;s.source=*handle;s.stamp=*t;s.arrival_stamp=*last_clock_;
        s.sequence=in.joint_sequence+1;
        s.schema=in.adapter=="joint_velocity"?odom::wheel_rate_schema:odom::wheel_angle_schema;
        s.covariance=in.joint_covariance;
        for(const auto& joint:in.joints){
            auto it=std::find(msg.name.begin(),msg.name.end(),joint);
            if(it==msg.name.end()){++in.bad;return;}
            s.value.push_back(values[static_cast<std::size_t>(it-msg.name.begin())]);
        }
        auto result=in.encoder_processor->process(s);
        if(!result){++in.bad;return;}
        in.joint_sequence=s.sequence;
        for(auto& q:result->evidence){
            if(!result->observation)q.sequence.reset();
            fusion_->submit_evidence(q);
        }
        if(result->observation){in.sequence=s.sequence;fusion_->submit(*result->observation);}
    }
#endif
    void receive_relative(const std::string& id,const RelativeObservation& msg){
        if(!active_||!fusion_||!clock_ok())return;
        auto& in=inputs_.at(id);
        if(!in.config.enabled)return;
        const auto begin=stamp(msg.start_stamp.sec,msg.start_stamp.nanosec);
        const auto end=stamp(msg.end_stamp.sec,msg.end_stamp.nanosec);
        const auto handle=fusion_->source(id);
        if(!begin||!end||*begin>=*end||*end>*last_clock_||!handle||
           msg.timeline_epoch!=fusion_->timeline_epoch()||msg.source_generation!=handle->generation||
           msg.sensor_frame!=in.config.sensor_frame||msg.reference_frame!=in.config.reference_frame||
           msg.evidence_stream!=in.relative_stream||!msg.evidence_sequence||
           (in.admission_floor&&*begin<=*in.admission_floor)){++in.bad;return;}
        odom::MetricMotionSample s;
        s.source=*handle;s.stamp=*end;s.start_stamp=*begin;s.sequence=msg.evidence_sequence;
        s.sensor_frame=msg.sensor_frame;s.reference_frame=msg.reference_frame;
        s.kind=odom::MetricMotionKind::relative_pose;s.metric_scale_known=true;s.rotation_observed=true;
        s.value.assign(msg.delta.begin(),msg.delta.end());
        s.covariance.assign(msg.covariance.begin(),msg.covariance.end());
        s.arrival_stamp=*last_clock_;
        s.evidence_ids.push_back({msg.evidence_stream,msg.evidence_epoch,msg.evidence_sequence});
        auto result=odom::normalize_metric_motion(s,in.config);
        if(result.status!=odom::Status::ok||!result.observation){++in.bad;return;}
        fusion_->submit(*result.observation);
    }
    void subscribe(Input& in){
        auto qos=rclcpp::QoS(rclcpp::KeepLast(in.depth));
        if(in.reliable)qos.reliable();else qos.best_effort();
        const auto id=in.config.id;
#ifdef WITH_LIDAR_EVIDENCE
        if(in.scan_processor)in.quality_subscription=create_subscription<sensor_msgs::msg::LaserScan>(
            in.scan_topic,qos,[this,id](sensor_msgs::msg::LaserScan::ConstSharedPtr m){receive_scan(id,*m);});
#endif
#ifdef WITH_GNSS
        if(in.gnss_processor){
            in.subscription=create_subscription<sensor_msgs::msg::NavSatFix>(in.topic,qos,
                [this,id](sensor_msgs::msg::NavSatFix::ConstSharedPtr m){receive_gnss(id,*m);});
            return;
        }
#endif
#ifdef WITH_ENCODER
        if(in.encoder_processor){
            in.subscription=create_subscription<sensor_msgs::msg::JointState>(in.topic,qos,
                [this,id](sensor_msgs::msg::JointState::ConstSharedPtr m){receive_joints(id,*m);});
            return;
        }
#endif
        if(in.adapter=="relative_pose"){
            in.subscription=create_subscription<RelativeObservation>(in.topic,qos,
                [this,id](RelativeObservation::ConstSharedPtr m){receive_relative(id,*m);});
            return;
        }
        if(in.adapter=="odometry_twist")in.subscription=create_subscription<Odom>(in.topic,qos,[this,id](Odom::ConstSharedPtr m){
            receive(id,m->header.stamp,m->child_frame_id,twist(m->twist.twist),m->twist.covariance);});
        else if(in.adapter=="twist")in.subscription=create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(in.topic,qos,[this,id](geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr m){
            receive(id,m->header.stamp,m->header.frame_id,twist(m->twist.twist),m->twist.covariance);});
        else if(in.adapter=="imu_gyro")in.subscription=create_subscription<sensor_msgs::msg::Imu>(in.topic,qos,[this,id](sensor_msgs::msg::Imu::ConstSharedPtr m){
#ifdef WITH_IMU_EVIDENCE
            receive_imu_evidence(id,*m);
#endif
            if(m->angular_velocity_covariance[0]==-1){++inputs_.at(id).bad;return;}
            receive(id,m->header.stamp,m->header.frame_id,std::array<double,3>{m->angular_velocity.x,m->angular_velocity.y,m->angular_velocity.z},m->angular_velocity_covariance);});
        else if(in.adapter=="imu_ahrs")in.subscription=create_subscription<sensor_msgs::msg::Imu>(in.topic,qos,[this,id](sensor_msgs::msg::Imu::ConstSharedPtr m){
            const auto& q=m->orientation;
            auto yaw=planar_heading(q.x,q.y,q.z,q.w);
            if(!yaw||m->orientation_covariance[0]==-1){++inputs_.at(id).bad;return;}
            receive(id,m->header.stamp,m->header.frame_id,std::array<double,3>{0.,0.,*yaw},m->orientation_covariance);});
        else if(in.adapter=="pose_heading")in.subscription=create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(in.topic,qos,[this,id](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m){
            const auto& q=m->pose.pose.orientation;
            auto yaw=planar_heading(q.x,q.y,q.z,q.w);
            if(!yaw){++inputs_.at(id).bad;return;}
            receive(id,m->header.stamp,m->header.frame_id,std::array<double,6>{0.,0.,0.,0.,0.,*yaw},m->pose.covariance);});
        else if(in.adapter=="pose_position")in.subscription=create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(in.topic,qos,[this,id](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m){
            const auto& p=m->pose.pose.position;
            receive(id,m->header.stamp,m->header.frame_id,std::array<double,6>{p.x,p.y,p.z,0,0,0},m->pose.covariance);});
    }
    void receive_quality(const Quality& m){
        if(!active_||!fusion_||!clock_ok())return;
        const auto s=stamp(m.stamp.sec,m.stamp.nanosec);
        auto i=inputs_.find(m.source_id);
        if(!s||*s>*last_clock_||i==inputs_.end()||m.timeline_epoch!=fusion_->timeline_epoch()||
           (i->second.admission_floor&&*s<=*i->second.admission_floor)||m.valid_for_ns<0||
           m.kind>Quality::CONTEXT||m.value_type>Quality::ENUMERATION){++bad_evidence_;return;}
        odom::QualityEvidence q;q.source={m.source_id,m.generation};q.stamp=*s;
        if(m.has_sequence)q.sequence=m.sequence;
        if(m.valid_for_ns)q.valid_for=m.valid_for_ns;
        q.producer=m.producer;q.metric=m.metric;q.unit=m.unit;q.schema_version=m.schema_version;
        q.kind=m.kind==Quality::QUALITY?odom::EvidenceKind::quality:odom::EvidenceKind::context;
        q.provenance.assign(m.provenance.begin(),m.provenance.end());
        switch(m.value_type){
            case Quality::SCALAR:q.value=m.scalar_value;break;
            case Quality::BOOLEAN:q.value=m.boolean_value;break;
            case Quality::INTEGER:q.value=m.integer_value;break;
            case Quality::ENUMERATION:q.value=m.enum_value;break;
            default:++bad_evidence_;return;
        }
        fusion_->submit_evidence(q);
    }
    static geometry_msgs::msg::Transform ros_transform(const odom::Transform& a){
        geometry_msgs::msg::Transform t;
        t.translation.x=a.translation[0];t.translation.y=a.translation[1];t.translation.z=a.translation[2];
        t.rotation.x=a.rotation_xyzw[0];t.rotation.y=a.rotation_xyzw[1];t.rotation.z=a.rotation_xyzw[2];t.rotation.w=a.rotation_xyzw[3];
        return t;
    }
    void publish_global_event(){
        if(!active_||!fusion_||!global_event_pub_)return;
        const auto e=fusion_->last_global_correction();if(!e)return;
        const auto identity=std::make_pair(e->timeline_epoch,e->revision);
        if(last_global_event_==identity)return;
        GlobalCorrection out;out.stamp=rclcpp::Time(e->stamp,get_clock()->get_clock_type());
        out.timeline_epoch=e->timeline_epoch;out.revision=e->revision;out.map_frame=map_;out.odom_frame=reference_;
        switch(e->kind){
        case odom::GlobalCorrectionKind::initialized:out.kind=GlobalCorrection::INITIALIZED;break;
        case odom::GlobalCorrectionKind::filtered:out.kind=GlobalCorrection::FILTERED;break;
        case odom::GlobalCorrectionKind::position_only:out.kind=GlobalCorrection::POSITION_ONLY;break;
        case odom::GlobalCorrectionKind::relocalized:out.kind=GlobalCorrection::RELOCALIZED;break;
        case odom::GlobalCorrectionKind::reset:out.kind=GlobalCorrection::RESET;break;
        case odom::GlobalCorrectionKind::local_history_invalidated:out.kind=GlobalCorrection::LOCAL_HISTORY_INVALIDATED;break;
        }
        out.has_previous=bool(e->previous);out.has_current=bool(e->current);
        if(e->previous)out.previous=ros_transform(*e->previous);
        if(e->current)out.current=ros_transform(*e->current);
        global_event_pub_->publish(out);last_global_event_=identity;
    }
    std::optional<odom::GlobalPosterior> decode_posterior(const Posterior& m)const{
        const auto t=stamp(m.stamp.sec,m.stamp.nanosec);
        if(!t||!last_clock_||*t>*last_clock_||*last_clock_-*t>posterior_age_||
           m.timeline_epoch!=fusion_->timeline_epoch()||m.map_frame!=map_||m.base_frame!=base_||
           m.evidence_stream!=posterior_stream_||!m.evidence_epoch||!m.evidence_sequence||
           m.hypotheses.size()>posterior_budget_)return {};
        odom::GlobalPosterior p;p.stamp=*t;p.timeline_epoch=m.timeline_epoch;p.map_frame=map_;p.base_frame=base_;
        if(m.kind==Posterior::WEIGHTED_PARTICLES)p.kind=odom::GlobalPosteriorKind::weighted_particles;
        else if(m.kind==Posterior::GAUSSIAN_MIXTURE)p.kind=odom::GlobalPosteriorKind::gaussian_mixture;
        else return {};
        p.observed_axes=m.observed_axes;p.hypotheses.reserve(m.hypotheses.size());
        for(const auto& h:m.hypotheses){
            odom::GlobalHypothesis z;z.weight=h.weight;z.map_pose=h.map_pose;
            if(!h.covariance.empty()){
                if(h.covariance.size()!=9)return {};
                std::array<double,9> c;std::copy(h.covariance.begin(),h.covariance.end(),c.begin());z.covariance=c;
            }
            p.hypotheses.push_back(std::move(z));
        }
        if(odom::validate_global_posterior({*t,m.timeline_epoch,map_,base_,posterior_budget_},p)!=odom::Status::ok)return {};
        return p;
    }
    void receive_posterior(const Posterior& m){
        if(!active_||!posterior_enabled_||!fusion_||!clock_ok())return;
        const auto identity=std::make_pair(m.evidence_epoch,m.evidence_sequence);
        if((posterior_watermark_&&identity<=*posterior_watermark_)||!decode_posterior(m)){++posterior_rejected_;return;}
        posterior_watermark_=identity;posterior_=m;++posterior_accepted_;
        posterior_pub_->publish(m); // validated complete diagnostic distribution, no motion update
    }
    void configure_posterior(){
        posterior_enabled_=param("global.posterior.enabled",false);
        promotion_enabled_=param("global.posterior.promotion_enabled",false);
        if(promotion_enabled_&&(!posterior_enabled_||!global_enabled_))throw std::runtime_error("promotion requires posterior and alignment");
        if(!posterior_enabled_)return;
        if(!good_frame(map_)||map_==base_||map_==reference_)throw std::runtime_error("invalid posterior map frame");
        posterior_stream_=param("global.posterior.stream",std::string(""));
        posterior_topic_=param("global.posterior.topic",std::string("~/posterior_input"));
        const auto budget=param("global.posterior.max_hypotheses",int64_t(256));
        posterior_age_=param("global.posterior.max_age_ns",int64_t(1000000000));
        if(posterior_stream_.empty()||posterior_stream_.size()>128||posterior_topic_.empty()||
           budget<1||budget>4096||posterior_age_<=0||posterior_age_>60000000000LL)
            throw std::runtime_error("invalid posterior configuration");
        posterior_budget_=static_cast<std::size_t>(budget);
        // Resolve names to prevent self-subscription even through a remapping.
        if(get_node_topics_interface()->resolve_topic_name(posterior_topic_,false)==
           get_node_topics_interface()->resolve_topic_name("~/global_posterior",false))
            throw std::runtime_error("posterior input/output must be distinct");
        posterior_pub_=create_publisher<Posterior>("~/global_posterior",rclcpp::QoS(4).reliable());
        if(!promotion_enabled_)return;
        if(posterior_stream_==global_stream_)throw std::runtime_error("posterior and absolute stream identities must be distinct");
        const std::string p="global.posterior.selection.";
        selection_.minimum_mass=param(p+"minimum_mass",0.);
        selection_.position_radius_m=param(p+"position_radius_m",0.);
        selection_.yaw_radius_rad=param(p+"yaw_radius_rad",0.);
        selection_.max_position_std_m=param(p+"max_position_std_m",0.);
        selection_.max_yaw_std_rad=param(p+"max_yaw_std_rad",0.);
        const auto distinct=param(p+"minimum_distinct_particles",int64_t(0));
        auto cov=param(p+"covariance_floor",std::vector<double>{});
        selection_.max_correction_translation_m=param(p+"max_correction_translation_m",0.);
        selection_.max_correction_yaw_rad=param(p+"max_correction_yaw_rad",0.);
        if(distinct<2||distinct>budget||!covariance_valid(cov,3))throw std::runtime_error("explicit calibrated selection required");
        selection_.minimum_distinct_particles=static_cast<std::size_t>(distinct);
        std::copy(cov.begin(),cov.end(),selection_.covariance_floor.begin());
        // Core validates all selection parameters before inspecting the distribution.
        odom::GlobalPosterior probe;probe.map_frame=map_;probe.base_frame=base_;
        if(odom::select_global_particle_pose(probe,selection_,{posterior_stream_,1,1}).status==odom::Status::invalid_configuration)
            throw std::runtime_error("invalid particle selection policy");
        promote_=create_service<Promote>("~/promote_global_posterior",[this](const Promote::Request::SharedPtr q,Promote::Response::SharedPtr r){
            odom::Status result=odom::Status::stale_generation;
            if(active_&&clock_ok()&&posterior_&&q->timeline_epoch==posterior_->timeline_epoch&&
               q->evidence_epoch==posterior_->evidence_epoch&&q->evidence_sequence==posterior_->evidence_sequence){
                if(auto p=decode_posterior(*posterior_))
                    result=fusion_->submit_global_posterior(*p,selection_,{posterior_stream_,q->evidence_epoch,q->evidence_sequence},q->relocalize);
            }
            r->success=result==odom::Status::ok;r->status=static_cast<int32_t>(result);
            if(r->success){++global_accepted_;last_global_status_=result;publish_global_event();}
        });
    }
    void receive_global(const GlobalObservation& m){
        if(!active_||!global_enabled_||!fusion_||!clock_ok())return;
        auto reject=[this](odom::Status s){last_global_status_=s;++global_rejected_;};
        const auto t=stamp(m.stamp.sec,m.stamp.nanosec);
        if(!t||*t>*last_clock_||m.timeline_epoch!=fusion_->timeline_epoch()){reject(odom::Status::stale_generation);return;}
        if(m.map_frame!=map_||m.sensor_frame!=global_sensor_||m.evidence_stream!=global_stream_||m.evidence_sequence==0){reject(odom::Status::invalid_configuration);return;}
        const std::vector<double> cov(m.covariance.begin(),m.covariance.end());
        if(!covariance_valid(cov,m.position_only?2:3)){reject(odom::Status::invalid_measurement);return;}
        const odom::EvidenceId evidence{m.evidence_stream,m.evidence_epoch,m.evidence_sequence};
        odom::Status result;
        if(m.position_only){
            odom::AbsolutePlanarPosition z;z.stamp=*t;z.timeline_epoch=m.timeline_epoch;z.map_frame=map_;z.sensor_frame=global_sensor_;
            z.map_sensor_xy={m.pose.position.x,m.pose.position.y};std::copy(cov.begin(),cov.end(),z.covariance.begin());z.evidence=evidence;
            result=fusion_->submit_global_position(z);
        }else{
            odom::AbsolutePlanarPose z;z.stamp=*t;z.timeline_epoch=m.timeline_epoch;z.map_frame=map_;z.sensor_frame=global_sensor_;
            z.map_from_sensor.translation={m.pose.position.x,m.pose.position.y,m.pose.position.z};
            z.map_from_sensor.rotation_xyzw={m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z,m.pose.orientation.w};
            std::copy(cov.begin(),cov.end(),z.covariance.begin());z.evidence=evidence;result=fusion_->submit_global_pose(z);
        }
        if(result==odom::Status::ok){++global_accepted_;last_global_status_=result;publish_global_event();}else reject(result);
    }
    void publish_global(const odom::Estimate& e,bool valid){
        if(!valid||!global_pub_)return;
        const auto event=fusion_->last_global_correction();
        const auto revision=event?event->revision:std::uint64_t(0);
        const auto identity=std::make_tuple(fusion_->timeline_epoch(),e.stamp,revision);
        if(last_global_published_==identity)return;
        auto pose=fusion_->global_pose_at(e.stamp);
        if(pose.status!=odom::Status::ok||!pose.pose||!pose.pose->valid||!pose.pose->covariance||!e.map_from_odom)return;
        const auto& z=*pose.pose;GlobalPose out;out.header.frame_id=map_;out.header.stamp=rclcpp::Time(e.stamp,get_clock()->get_clock_type());
        const auto& p=z.map_from_base.translation;const auto& q=z.map_from_base.rotation_xyzw;
        out.pose.pose.position.x=p[0];out.pose.pose.position.y=p[1];out.pose.pose.position.z=p[2];
        out.pose.pose.orientation.x=q[0];out.pose.pose.orientation.y=q[1];out.pose.pose.orientation.z=q[2];out.pose.pose.orientation.w=q[3];
        const int axes[]={0,1,5};
        for(int i:{2,3,4})out.pose.covariance[i*7]=unobserved_;
        for(int i=0;i<3;++i)for(int j=0;j<3;++j)out.pose.covariance[axes[i]*6+axes[j]]=(*z.covariance)[i*3+j];
        global_pub_->publish(out);last_global_published_=identity;
        // Do not attempt to replace TF2 data at an identical acquisition stamp.
        if(global_tf_&&last_global_tf_!=e.stamp){geometry_msgs::msg::TransformStamped t;t.header=out.header;t.child_frame_id=reference_;
            const auto& a=*e.map_from_odom;t.transform.translation.x=a.translation[0];t.transform.translation.y=a.translation[1];t.transform.translation.z=a.translation[2];
            t.transform.rotation.x=a.rotation_xyzw[0];t.transform.rotation.y=a.rotation_xyzw[1];t.transform.rotation.z=a.rotation_xyzw[2];t.transform.rotation.w=a.rotation_xyzw[3];
            broadcaster_->sendTransform(t);last_global_tf_=e.stamp;last_global_tf_revision_=revision;}
    }
    static void key(diagnostic_msgs::msg::DiagnosticStatus& d,std::string k,std::string v){
        diagnostic_msgs::msg::KeyValue kv;kv.key=std::move(k);kv.value=std::move(v);d.values.push_back(std::move(kv));
    }
    void publish(){
        if(!active_||!fusion_)return;
        const bool clock=clock_ok();const auto now=get_clock()->now();
        auto e=fusion_->snapshot();
        const bool fresh=clock&&e.stamp>0&&e.stamp<=now.nanoseconds()&&
            static_cast<long double>(now.nanoseconds())-e.stamp<=timeout_*1e9;
        const bool valid=fresh&&e.local_valid&&!e.prediction_held&&!e.trajectory_gap&&e.pose_covariance&&e.twist_covariance;
        const auto anchor=global_enabled_?fusion_->global_anchor_at(now.nanoseconds()):odom::AnchorQuery{};
        const bool global_valid=valid&&e.global_valid&&anchor.status==odom::Status::ok&&anchor.anchor&&anchor.anchor->map_from_odom;
        Diag msg;msg.header.stamp=now;
        diagnostic_msgs::msg::DiagnosticStatus status;status.name="odom_ros2/estimate";status.hardware_id="libodom";
        status.level=valid?0:1;status.message=clock_fault_?"clock reset required":valid?"valid":"invalid or stale";
        key(status,"backend",current_backend_);std::string available;for(const auto& b:available_backends_){if(!available.empty())available+=",";available+=b.id;}key(status,"available_backends",available);key(status,"local_valid",valid?"true":"false");key(status,"stamp_ns",std::to_string(e.stamp));
        key(status,"epoch",std::to_string(fusion_->timeline_epoch()));key(status,"config_revision",std::to_string(fusion_->config_revision()));
        key(status,"prediction_held",e.prediction_held?"true":"false");key(status,"trajectory_gap",e.trajectory_gap?"true":"false");
        if(e.planar_observability){key(status,"physical_rank",std::to_string(e.planar_observability->physical_rank));key(status,"supported_rank",std::to_string(e.planar_observability->supported_rank));}
        key(status,"adapter_evidence_rejected",std::to_string(bad_evidence_));
        key(status,"posterior_accepted",std::to_string(posterior_accepted_));key(status,"posterior_rejected",std::to_string(posterior_rejected_));
        key(status,"global_valid",global_valid?"true":"false");key(status,"global_accepted",std::to_string(global_accepted_));key(status,"global_rejected",std::to_string(global_rejected_));key(status,"global_last_status",std::to_string(static_cast<int>(last_global_status_)));
        if(auto event=fusion_->last_global_correction())key(status,"global_revision",std::to_string(event->revision));
        msg.status.push_back(status);
        EstimateStatus typed;typed.stamp=now;typed.estimate_stamp=rclcpp::Time(e.stamp,get_clock()->get_clock_type());
        typed.backend=current_backend_;typed.timeline_epoch=fusion_->timeline_epoch();typed.config_revision=fusion_->config_revision();
        typed.local_valid=valid;typed.global_valid=global_valid;typed.clock_fault=clock_fault_;
        publish_global_event();
        publish_global(e,global_valid);
        if(auto event=fusion_->last_global_correction()){
            typed.has_global_revision=true;typed.global_revision=event->revision;
            typed.global_tf_current=global_tf_&&global_valid&&last_global_tf_==e.stamp&&last_global_tf_revision_==event->revision;
        }
        if(anchor.anchor){typed.has_global_anchor=true;typed.global_anchor_stamp=rclcpp::Time(anchor.anchor->stamp,get_clock()->get_clock_type());
            typed.global_observed_axes=anchor.anchor->observed_axes;
            if(anchor.anchor->heading_stamp){typed.has_global_heading=true;typed.global_heading_stamp=rclcpp::Time(*anchor.anchor->heading_stamp,get_clock()->get_clock_type());}}
        typed.prediction_held=e.prediction_held;typed.trajectory_gap=e.trajectory_gap;
        typed.pose_covariance_available=bool(e.pose_covariance);typed.twist_covariance_available=bool(e.twist_covariance);
        if(e.planar_observability){const auto& o=*e.planar_observability;typed.has_planar_observability=true;typed.physical_axes=o.physical_axes;typed.supported_axes=o.supported_axes;typed.physical_rank=o.physical_rank;typed.supported_rank=o.supported_rank;}
        for(const auto& d:fusion_->diagnostics_at(now.nanoseconds())){
            diagnostic_msgs::msg::DiagnosticStatus x;x.name="odom_ros2/source/"+d.source.id;x.hardware_id="libodom";
            x.level=d.enabled&&d.freshness!=odom::Freshness::fresh?1:0;x.message=d.enabled?"enabled":"disabled";
            key(x,"enabled",d.enabled?"true":"false");key(x,"generation",std::to_string(d.source.generation));key(x,"accepted",std::to_string(d.accepted));key(x,"rejected",std::to_string(d.rejected));
            key(x,"adapter_rejected",std::to_string(inputs_.at(d.source.id).bad));key(x,"last_status",std::to_string(static_cast<int>(d.last_status)));
            typed.source_ids.push_back(d.source.id);typed.source_generations.push_back(d.source.generation);
            key(x,"evidence_accepted",std::to_string(d.evidence_accepted));key(x,"evidence_rejected",std::to_string(d.evidence_rejected));
            key(x,"last_evidence_status",std::to_string(static_cast<int>(d.last_evidence_status)));
            for(const auto& q:fusion_->evidence_at(d.source.id,now.nanoseconds())){
                const auto prefix="evidence."+q.metric;
                key(x,prefix,std::to_string(static_cast<int>(q.state)));
                if(q.evidence){
                    key(x,prefix+".stamp_ns",std::to_string(q.evidence->stamp));
                    key(x,prefix+".unit",q.evidence->unit);
                    key(x,prefix+".value",std::visit([](const auto& value)->std::string{
                        using T=std::decay_t<decltype(value)>;
                        if constexpr(std::is_same_v<T,std::string>)return value;
                        else if constexpr(std::is_same_v<T,bool>)return value?"true":"false";
                        else return std::to_string(value);
                    },q.evidence->value));
                }
            }
            key(x,"configured_noise",std::to_string(d.configured_noise_scale));
            key(x,"applied_noise",std::to_string(d.last_applied_noise_scale));
            key(x,"noise_signal",std::to_string(static_cast<int>(d.noise_signal)));
            key(x,"health",std::to_string(static_cast<int>(d.health)));
            key(x,"cross_state",std::to_string(static_cast<int>(d.cross_state)));
            std::string peers;for(const auto& p:d.cross_peers){if(!peers.empty())peers+=",";peers+=p;}
            key(x,"cross_peers",peers);
            if(d.last_baseline_innovation.statistics)key(x,"baseline_nis",std::to_string(d.last_baseline_innovation.statistics->nis));
            key(x,"freshness",std::to_string(static_cast<int>(d.freshness)));key(x,"trust",std::to_string(d.trust));key(x,"adaptive_noise",std::to_string(d.adaptive_noise_scale));
            if(d.last_innovation.statistics)key(x,"nis",std::to_string(d.last_innovation.statistics->nis));msg.status.push_back(x);
        }
        diag_pub_->publish(msg);status_pub_->publish(typed);
        if(!valid||last_published_==e.stamp)return;
        Odom out;out.header.frame_id=reference_;out.child_frame_id=base_;out.header.stamp=rclcpp::Time(e.stamp,get_clock()->get_clock_type());
        const auto& p=e.odom_from_base.translation;const auto& q=e.odom_from_base.rotation_xyzw;
        out.pose.pose.position.x=p[0];out.pose.pose.position.y=p[1];out.pose.pose.position.z=p[2];
        out.pose.pose.orientation.x=q[0];out.pose.pose.orientation.y=q[1];out.pose.pose.orientation.z=q[2];out.pose.pose.orientation.w=q[3];
        out.twist.twist.linear.x=e.body_twist[0];out.twist.twist.linear.y=e.body_twist[1];out.twist.twist.linear.z=e.body_twist[2];
        out.twist.twist.angular.x=e.body_twist[3];out.twist.twist.angular.y=e.body_twist[4];out.twist.twist.angular.z=e.body_twist[5];
        out.pose.covariance=*e.pose_covariance;out.twist.covariance=*e.twist_covariance;
        for(int i:{2,3,4}){out.pose.covariance[i*7]=unobserved_;out.twist.covariance[i*7]=unobserved_;}
        odom_pub_->publish(out);last_published_=e.stamp;
        if(publish_tf_){geometry_msgs::msg::TransformStamped t;t.header=out.header;t.child_frame_id=base_;
            t.transform.translation.x=p[0];t.transform.translation.y=p[1];t.transform.translation.z=p[2];t.transform.rotation=out.pose.pose.orientation;broadcaster_->sendTransform(t);}
    }
public:
    Node():LifecycleNode("odom"){
        param("backend",std::string("mherb.ekf"));param("frames.base",std::string("base_link"));
        param("frames.odom",std::string("odom"));param("publish.local_tf",false);
        param("publish.timeout_s",.5);param("publish.unobserved_variance",1e6);
        param("sources",std::vector<std::string>{});
        param("global.enabled",false);param("publish.global_tf",false);param("frames.map",std::string("map"));
        guard_=add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& p){
            rcl_interfaces::msg::SetParametersResult r;r.successful=!fusion_;
            if(fusion_){r.reason="cleanup before changing configuration";}return r;});
    }
    CB on_configure(const rclcpp_lifecycle::State&)override{
        try{
            base_=param("frames.base",std::string("base_link"));reference_=param("frames.odom",std::string("odom"));
            publish_tf_=param("publish.local_tf",false);timeout_=param("publish.timeout_s",.5);unobserved_=param("publish.unobserved_variance",1e6);
            if(!good_frame(base_)||!good_frame(reference_)||base_==reference_||!std::isfinite(timeout_)||timeout_<=0||timeout_>60||!std::isfinite(unobserved_)||unobserved_<1000)throw std::runtime_error("invalid output configuration");
            global_enabled_=param("global.enabled",false);global_tf_=param("publish.global_tf",false);map_=param("frames.map",std::string("map"));
            if(global_tf_&&!global_enabled_)throw std::runtime_error("global TF requires enabled alignment");
            if(global_enabled_&&(!good_frame(map_)||map_==base_||map_==reference_))throw std::runtime_error("invalid map frame");
            odom::PlanarOptions options;options.reference_frame=reference_;options.validity_timeout=timeout_;
            odom::BackendRegistry registry;populate_registry(registry,options,base_);available_backends_=registry.available();
            current_backend_=param("backend",std::string("mherb.ekf"));auto backend=registry.create(current_backend_);
            if(!backend)throw std::runtime_error("backend unavailable");
            const auto capabilities=backend->capabilities();
            odom::TemporalOptions temporal;
            const auto policy=param("temporal.policy",std::string("reject_late"));
            if(policy=="fixed_lag")temporal.policy=odom::TemporalPolicy::fixed_lag;
            else if(policy=="rewind_and_replay")temporal.policy=odom::TemporalPolicy::rewind_and_replay;
            else if(policy!="reject_late")throw std::runtime_error("unsupported temporal policy");
            const auto capacity=param("temporal.capacity",int64_t(256));
            temporal.replay_window_ns=param("temporal.replay_window_ns",int64_t(1000000000));
            if(capacity<=0||capacity>4096||temporal.replay_window_ns<=0)throw std::runtime_error("invalid temporal bounds");
            temporal.capacity=static_cast<std::size_t>(capacity);
            std::vector<odom::SourceConfig> configs;
            auto ids=param("sources",std::vector<std::string>{});if(ids.size()>64)throw std::runtime_error("too many sources");
            std::set<std::string> topics;
            for(const auto& id:ids){
                if(id.empty()||id.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_")!=std::string::npos||inputs_.count(id))throw std::runtime_error("invalid source id");
                const auto prefix="source."+id+".";
                Input in;in.config.id=id;in.config.model=param(prefix+"model",std::string(""));in.adapter=param(prefix+"adapter",std::string(""));
                in.topic=param(prefix+"topic",std::string(""));in.config.sensor_frame=param(prefix+"sensor_frame",base_);
                in.config.reference_frame=param(prefix+"reference_frame",reference_);in.config.enabled=param(prefix+"enabled",true);
                in.config.noise_scale=param(prefix+"noise_scale",1.);in.config.report_innovation=param(prefix+"report_innovation",capabilities&&capabilities->innovation_statistics);
                const auto gate=param(prefix+"innovation_gate_nis",0.);
                if(!std::isfinite(gate)||gate<0)throw std::runtime_error("invalid innovation gate "+id);
                if(gate>0)in.config.innovation_gate_nis=gate;
                auto lineage=std::make_shared<odom::SourceProvenance>();
                lineage->complete=param(prefix+"provenance.complete",false);
                lineage->physical_sources=param(prefix+"provenance.physical_sources",std::vector<std::string>{});
                lineage->correlation_groups=param(prefix+"provenance.correlation_groups",std::vector<std::string>{});
                lineage->failure_groups=param(prefix+"provenance.failure_groups",std::vector<std::string>{});
                lineage->dependencies=param(prefix+"provenance.dependencies",std::vector<std::string>{});
                if(lineage->complete||!lineage->physical_sources.empty()||!lineage->correlation_groups.empty()||!lineage->failure_groups.empty()||!lineage->dependencies.empty())in.config.provenance=lineage;
                const auto ns=param(prefix+"freshness_ns",int64_t(500000000));in.config.freshness_timeout_ns=ns;
                const auto depth=param(prefix+"depth",int64_t(10));in.reliable=param(prefix+"reliable",false);
                in.override_cov=param(prefix+"covariance_override",std::vector<double>{});
                auto health=std::make_shared<odom::SourceHealthPolicy>();
                for(const auto& metric:param(prefix+"quality.metrics",std::vector<std::string>{})){
                    if(metric.empty()||metric.front()=='.'||metric.back()=='.'||metric.find("..")!=std::string::npos||metric.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.")!=std::string::npos)throw std::runtime_error("invalid quality metric");
                    const auto q=prefix+"quality."+metric+".";
                    odom::EvidenceSchema schema;schema.metric=metric;schema.producer=param(q+"producer",std::string(""));
                    schema.unit=param(q+"unit",std::string("1"));schema.max_age_ns=param(q+"max_age_ns",int64_t(1000000000));
                    schema.required=param(q+"required",false);
                    const auto version=param(q+"version",int64_t(1));if(version<=0||version>std::numeric_limits<uint32_t>::max())throw std::runtime_error("invalid quality version");
                    schema.version=static_cast<uint32_t>(version);
                    const auto kind=param(q+"kind",std::string("quality")),type=param(q+"type",std::string("scalar"));
                    if(kind=="context")schema.kind=odom::EvidenceKind::context;else if(kind!="quality")throw std::runtime_error("invalid evidence kind");
                    if(type=="scalar")schema.type=odom::EvidenceType::scalar;
                    else if(type=="boolean")schema.type=odom::EvidenceType::boolean;
                    else if(type=="integer")schema.type=odom::EvidenceType::integer;
                    else if(type=="enumeration")schema.type=odom::EvidenceType::enumeration;
                    else throw std::runtime_error("invalid evidence type");
                    schema.enum_values=param(q+"enum_values",std::vector<std::string>{});
                    if(param(q+"has_minimum",false))schema.minimum=param(q+"minimum",0.);
                    if(param(q+"has_maximum",false))schema.maximum=param(q+"maximum",0.);
                    health->schemas.push_back(std::move(schema));
                }
                in.scan_topic=param(prefix+"quality.scan_topic",std::string(""));
                if(!in.scan_topic.empty()){
#ifndef WITH_LIDAR_EVIDENCE
                    throw std::runtime_error("LaserScan evidence component not installed");
#else
                    if(in.config.model!="lidar_twist_se2"||in.scan_topic==in.topic||
                       !topics.insert(in.scan_topic).second)throw std::runtime_error("invalid scan evidence binding "+id);
                    const auto age=param(prefix+"quality.scan_max_age_ns",int64_t(200000000));
                    const auto beams=param(prefix+"quality.scan_max_beams",int64_t(8192));
                    if(age<=0||beams<=0||beams>65536)throw std::runtime_error("invalid scan evidence bounds");
                    in.scan_max_beams=static_cast<std::size_t>(beams);
                    in.scan_processor=odom::make_lidar_evidence_processor({in.scan_max_beams,age});
                    auto scan_schema=odom::lidar_evidence_schema(age);
                    health->schemas.insert(health->schemas.end(),scan_schema.schemas.begin(),scan_schema.schemas.end());
#endif
                }
                if(param(prefix+"quality.imu_numeric",false)){
#ifndef WITH_IMU_EVIDENCE
                    throw std::runtime_error("IMU evidence component not installed");
#else
                    if(in.adapter!="imu_gyro")throw std::runtime_error("IMU evidence requires imu_gyro adapter");
                    odom::ImuEvidenceOptions o;
                    auto window=param(prefix+"quality.imu_window_samples",int64_t(32));
                    auto minimum=param(prefix+"quality.imu_min_samples",int64_t(4));
                    if(window<2||window>512||minimum<2||minimum>window)throw std::runtime_error("invalid IMU window");
                    o.window_samples=static_cast<std::size_t>(window);o.min_samples=static_cast<std::size_t>(minimum);
                    o.max_gap_ns=param(prefix+"quality.imu_max_gap_ns",int64_t(100000000));
                    o.max_age_ns=param(prefix+"quality.imu_max_age_ns",int64_t(100000000));
                    auto scale=[&](const std::string& name)->std::optional<double>{
                        const auto v=param(prefix+"quality."+name,0.);
                        if(!std::isfinite(v)||v<0.)throw std::runtime_error("invalid IMU full scale");
                        if(v==0.)return {};return v;
                    };
                    o.gyro_full_scale_rad_s=scale("imu_gyro_full_scale_rad_s");
                    o.accel_full_scale_m_s2=scale("imu_accel_full_scale_m_s2");
                    o.saturation_fraction=param(prefix+"quality.imu_saturation_fraction",.98);
                    in.imu_processor=odom::make_imu_evidence_processor(o);
                    auto schema=odom::imu_evidence_schema(o.max_age_ns);
                    health->schemas.insert(health->schemas.end(),schema.schemas.begin(),schema.schemas.end());
#endif
                }
                if(in.adapter=="gnss_fix"){
#ifndef WITH_GNSS
                    throw std::runtime_error("GNSS processor component not installed");
#else
                    // The application must explicitly assert that odom is the fixed datum ENU.
                    if(in.config.model!="absolute_position_xy"||!in.override_cov.empty()||
                       !param(prefix+"gnss.reference_is_datum_enu",false))
                        throw std::runtime_error("GNSS requires datum ENU and native covariance");
                    auto datum=param(prefix+"gnss.datum",std::vector<double>{});
                    if(datum.size()!=3)throw std::runtime_error("GNSS datum requires latitude, longitude, ellipsoid height");
                    odom::GnssOptions o;o.datum={datum[0],datum[1],datum[2]};
                    o.max_distance_m=param(prefix+"gnss.max_distance_m",100000.);
                    o.max_age_ns=param(prefix+"gnss.max_age_ns",int64_t(1000000000));
                    in.gnss_processor=odom::make_gnss_processor(o);
                    auto schema=odom::gnss_evidence_schema(o.max_age_ns);
                    health->schemas.insert(health->schemas.end(),schema.schemas.begin(),schema.schemas.end());
#endif
                }
                if(in.adapter=="joint_velocity"||in.adapter=="joint_position"){
#ifndef WITH_ENCODER
                    throw std::runtime_error("encoder processor component not installed");
#else
                    in.joints=param(prefix+"encoder.joints",std::vector<std::string>{});
                    auto radius=param(prefix+"encoder.radius_m",std::vector<double>{});
                    in.joint_covariance=param(prefix+"encoder.covariance",std::vector<double>{});
                    const auto n=in.joints.size();
                    if((n!=1&&n!=2)||radius.size()!=n||std::set<std::string>(in.joints.begin(),in.joints.end()).size()!=n||
                       std::any_of(in.joints.begin(),in.joints.end(),[](const auto& name){return name.empty()||name.size()>128;})||
                       (n==1?in.config.model!="wheel_linear_speed":in.config.model!="wheel_twist")||
                       !in.override_cov.empty()||!covariance_valid(in.joint_covariance,n))
                        throw std::runtime_error("encoder requires named joints, calibrated raw covariance and wheel geometry");
                    odom::EncoderOptions o;o.wheels=n;
                    std::copy(radius.begin(),radius.end(),o.radius_m.begin());
                    o.track_m=param(prefix+"encoder.track_m",n==1?1.:0.);
                    o.max_wheel_rad_s=param(prefix+"encoder.max_wheel_rad_s",0.);
                    o.max_interval_ns=param(prefix+"encoder.max_interval_ns",int64_t(100000000));
                    o.evidence_age_ns=param(prefix+"encoder.evidence_age_ns",int64_t(200000000));
                    o.angle_period_rad=param(prefix+"encoder.angle_period_rad",0.);
                    o.approximate_interval_rate=param(prefix+"encoder.approximate_interval_rate",false);
                    o.interval_rate_variance=param(prefix+"encoder.interval_rate_variance",0.);
                    if(in.adapter=="joint_velocity"&&o.approximate_interval_rate)
                        throw std::runtime_error("interval approximation only applies to positions");
                    in.encoder_processor=odom::make_encoder_processor(o);
                    auto schema=odom::encoder_evidence_schema(o.evidence_age_ns);
                    health->schemas.insert(health->schemas.end(),schema.schemas.begin(),schema.schemas.end());
#endif
                }
                if(in.adapter=="relative_pose"){
                    const auto max_interval=param(prefix+"max_interval_ns",int64_t(1000000000));
                    in.relative_stream=param(prefix+"evidence_stream",std::string(""));
                    if(in.config.model!=odom::relative_pose_model||!capabilities||!capabilities->temporal.joint_intervals||
                       !in.override_cov.empty()||max_interval<=0||in.relative_stream.empty()||in.relative_stream.size()>128||
                       !lineage->complete)throw std::runtime_error("relative pose requires joint backend, explicit complete lineage and native covariance");
                    in.config.max_interval_ns=max_interval;
                }
                if(!health->schemas.empty()){if(!odom::valid_health_policy(*health))throw std::runtime_error("invalid health policy "+id);in.config.health_policy=health;}
                if(in.adapter=="imu_ahrs"||in.adapter=="pose_heading"){
                    if(!lineage->complete)throw std::runtime_error("heading requires explicit complete provenance "+id);
                    if(in.adapter=="imu_ahrs"&&param(prefix+"orientation_reference_frame",std::string(""))!=reference_)
                        throw std::runtime_error("AHRS reference must be explicitly aligned with odom "+id);
                }
                configure_policies(in,prefix);
                in.indices=axes(in.adapter,in.config.model);
                if(in.topic.empty()||!topics.insert(in.topic).second||!good_frame(in.config.sensor_frame)||in.config.reference_frame!=reference_||
                    ns<=0||depth<=0||depth>1000||(in.indices.empty()&&!in.gnss_processor&&!in.encoder_processor&&in.adapter!="relative_pose")||(!in.override_cov.empty()&&!covariance_valid(in.override_cov,in.indices.size())))throw std::runtime_error("invalid source "+id);
                in.depth=static_cast<int>(depth);configs.push_back(in.config);inputs_.emplace(id,std::move(in));
            }
            // Validate the declared comparison components against actual backend descriptors.
            for(const auto& config:configs)if(config.cross_validation){
                const auto& p=*config.cross_validation;
                auto comparable=[&](const odom::SourceConfig& source){
                    const auto d=backend->descriptor(source);
                    return d&&d->direct_component_payload&&!d->pseudo_observation&&
                        d->time==odom::ObservationTime::instantaneous&&d->payload_dimension==d->residual_dimension&&
                        std::all_of(p.components.begin(),p.components.end(),[&](auto c){
                            return std::count(d->components.begin(),d->components.end(),c)==1;});
                };
                if(!comparable(config))throw std::runtime_error("incompatible cross-validation source "+config.id);
                for(const auto& peer:p.peers){
                    auto i=std::find_if(configs.begin(),configs.end(),[&](const auto& s){return s.id==peer;});
                    if(i==configs.end()||!comparable(*i))throw std::runtime_error("incompatible cross-validation peer "+peer);
                }
            }
            buffer_=std::make_shared<tf2_ros::Buffer>(get_clock());
            listener_=std::make_unique<tf2_ros::TransformListener>(*buffer_);
            auto tf=std::make_shared<TF>(buffer_,get_clock()->get_clock_type());
            auto f=std::make_unique<odom::Fusion>(base_,std::move(backend),tf);
            if(f->configure_sources(configs)!=odom::Status::ok)throw std::runtime_error("unsupported source configuration");
            for(const auto& config:configs)if(config.cross_validation){
                const auto& peers=config.cross_validation->peers;
                for(std::size_t i=0;i<peers.size();++i){
                    if(f->relation(config.id,peers[i])!=odom::ProvenanceRelation::declared_independent)
                        throw std::runtime_error("cross-validation requires declared independent source "+peers[i]);
                    for(std::size_t j=0;j<i;++j)if(f->relation(peers[i],peers[j])!=odom::ProvenanceRelation::declared_independent)
                        throw std::runtime_error("cross-validation peers are not declared independent");
                }
            }
            if(f->configure_temporal(temporal)!=odom::Status::ok)throw std::runtime_error("unsupported temporal configuration");
            if(global_enabled_){
#ifndef WITH_MHERB
                throw std::runtime_error("global alignment requires installed mherb EKF correction");
#else
                global_stream_=param("global.stream",std::string(""));global_sensor_=param("global.sensor_frame",base_);
                global_topic_=param("global.topic",std::string("~/global_observation"));
                auto age=param("global.max_anchor_age_ns",int64_t(5000000000LL));
                auto cap=param("global.history_capacity",int64_t(256));auto history=param("global.history_age_ns",int64_t(5000000000LL));
                if(global_stream_.empty()||global_stream_.size()>128||!good_frame(global_sensor_)||global_topic_.empty()||age<=0||age>60000000000LL||cap<=0||cap>4096||history<=0)
                    throw std::runtime_error("invalid global configuration");
                odom::PoseHistoryOptions hist;hist.capacity=static_cast<std::size_t>(cap);hist.max_age_ns=history;hist.max_interpolation_gap_ns=std::min<int64_t>(history,100000000);
                if(f->configure_pose_history(hist)!=odom::Status::ok||f->configure_global_alignment(std::make_unique<odom::GlobalAlignment>(odom::make_mherb_ekf(),odom::AlignmentOptions{age}))!=odom::Status::ok)
                    throw std::runtime_error("global alignment unsupported");
                global_pub_=create_publisher<GlobalPose>("global_pose",10);
                global_event_pub_=create_publisher<GlobalCorrection>("~/global_correction",rclcpp::QoS(16).reliable().transient_local());
#endif
            }
            configure_posterior();
            odom_pub_=create_publisher<Odom>("odom",10);diag_pub_=create_publisher<Diag>("diagnostics",10);status_pub_=create_publisher<EstimateStatus>("~/estimate_status",10);
            if(publish_tf_||global_tf_)broadcaster_=std::make_unique<tf2_ros::TransformBroadcaster>(*this);
            fusion_=std::move(f);
            reset_=create_service<std_srvs::srv::Trigger>("~/reset_timeline",[this](const std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr r){
                if(active_){r->success=false;r->message="deactivate first";return;}
                r->success=fusion_->reset_timeline(odom::ResetMode::reset_local_origin)==odom::Status::ok;
                if(r->success){clock_fault_=false;last_clock_.reset();last_published_.reset();last_global_published_.reset();last_global_tf_.reset();last_global_tf_revision_.reset();last_global_event_.reset();posterior_.reset();posterior_watermark_.reset();for(auto& x:inputs_){x.second.sequence=0;x.second.reset_processors();x.second.admission_floor.reset();}}
                r->message=r->success?"reset":"reset rejected";});
            if(global_enabled_)global_reset_=create_service<std_srvs::srv::Trigger>("~/reset_global_alignment",[this](const std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr r){
                const auto s=fusion_->reset_global_alignment();r->success=s==odom::Status::ok;if(r->success)publish_global_event();r->message=std::to_string(static_cast<int>(s));});
            for(auto& item:inputs_){
                const auto id=item.first;
                source_services_.push_back(create_service<std_srvs::srv::SetBool>("~/sources/"+id+"/enable",
                    [this,id](const std_srvs::srv::SetBool::Request::SharedPtr q,std_srvs::srv::SetBool::Response::SharedPtr r){
                        auto& in=inputs_.at(id);
                        if(q->data==in.config.enabled){r->success=true;r->message="unchanged";return;}
                        if(!clock_ok()){r->message="clock reset required";return;}
                        const auto s=fusion_->set_enabled(id,q->data);r->success=s==odom::Status::ok;
                        if(r->success){in.config.enabled=q->data;in.sequence=0;in.reset_processors();in.admission_floor=*last_clock_;}
                        r->message=std::to_string(static_cast<int>(s));
                    }));
                source_services_.push_back(create_service<std_srvs::srv::Trigger>("~/sources/"+id+"/reset",
                    [this,id](const std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr r){
                        if(!clock_ok()){r->message="clock reset required";return;}
                        const auto s=fusion_->reset_source(id);r->success=s==odom::Status::ok;
                        if(r->success){auto& in=inputs_.at(id);in.sequence=0;in.reset_processors();in.admission_floor=*last_clock_;}
                        r->message=std::to_string(static_cast<int>(s));
                    }));
            }
#if defined(WITH_UKF) && defined(WITH_MHERB)
            switch_=create_service<std_srvs::srv::SetBool>("~/use_ukf",
                [this](const std_srvs::srv::SetBool::Request::SharedPtr q,std_srvs::srv::SetBool::Response::SharedPtr r){
                    std::string desired=q->data?"mherb.ukf":"mherb.ekf";
                    if(current_backend_!="mherb.ekf"&&current_backend_!="mherb.ukf"){r->message="switch only between configured EKF/UKF";return;}
                    if(desired==current_backend_){r->success=true;r->message="unchanged";return;}
                    if(!clock_ok()){r->message="clock reset required";return;}
                    const auto s=fusion_->switch_planar_filter(q->data?odom::make_mherb_ukf():odom::make_mherb_ekf());
                    r->success=s==odom::Status::ok;if(r->success)current_backend_.swap(desired);
                    r->message=std::to_string(static_cast<int>(s));
                });
#endif
            return CB::SUCCESS;
        }catch(const std::exception& e){RCLCPP_ERROR(get_logger(),"%s",e.what());clear();return CB::FAILURE;}
    }
    CB on_activate(const rclcpp_lifecycle::State&)override{
        try{
            for(auto& x:inputs_)subscribe(x.second);
            quality_sub_=create_subscription<Quality>("~/quality",10,[this](Quality::ConstSharedPtr m){receive_quality(*m);});
            if(global_enabled_){global_sub_=create_subscription<GlobalObservation>(global_topic_,10,[this](GlobalObservation::ConstSharedPtr m){receive_global(*m);});global_pub_->on_activate();global_event_pub_->on_activate();}
            if(posterior_enabled_){posterior_sub_=create_subscription<Posterior>(posterior_topic_,rclcpp::QoS(4).reliable(),[this](Posterior::ConstSharedPtr m){receive_posterior(*m);});posterior_pub_->on_activate();}
            odom_pub_->on_activate();diag_pub_->on_activate();status_pub_->on_activate();active_=true;
            timer_=create_wall_timer(100ms,[this]{publish();});return CB::SUCCESS;
        }catch(const std::exception& e){active_=false;timer_.reset();quality_sub_.reset();global_sub_.reset();posterior_sub_.reset();posterior_.reset();for(auto& x:inputs_){x.second.subscription.reset();x.second.quality_subscription.reset();}RCLCPP_ERROR(get_logger(),"%s",e.what());return CB::FAILURE;}
    }
    CB on_deactivate(const rclcpp_lifecycle::State&)override{
        active_=false;timer_.reset();quality_sub_.reset();global_sub_.reset();posterior_sub_.reset();posterior_.reset();for(auto& x:inputs_){x.second.subscription.reset();x.second.quality_subscription.reset();}
        odom_pub_->on_deactivate();diag_pub_->on_deactivate();status_pub_->on_deactivate();if(global_pub_)global_pub_->on_deactivate();if(global_event_pub_)global_event_pub_->on_deactivate();if(posterior_pub_)posterior_pub_->on_deactivate();return CB::SUCCESS;
    }
    CB on_cleanup(const rclcpp_lifecycle::State&)override{clear();return CB::SUCCESS;}
    CB on_shutdown(const rclcpp_lifecycle::State&)override{clear();return CB::SUCCESS;}
};
}
int main(int argc,char** argv){
    rclcpp::init(argc,argv);
    auto node=std::make_shared<odom_ros2::Node>();
    rclcpp::executors::SingleThreadedExecutor ex;ex.add_node(node->get_node_base_interface());ex.spin();rclcpp::shutdown();return 0;
}
