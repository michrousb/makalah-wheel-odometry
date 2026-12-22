#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <memory>
#include <cmath>
#include <cstdint>
#include "wheel_odometry/odometry.hpp"

//jointstate nerima info sudut, kecepatan, dan effort joint
//Odometry ngirim info posisi, orientasi, dan kecepatan 

class OdometryNode : public rclcpp::Node {
    using JointState = sensor_msgs::msg::JointState;
    using Odometry = nav_msgs::msg::Odometry;
    double r_, L_;
    WheelOdometry core_;
    bool ready_ = false; //apakah sudah data roda pertama
    double lastL_ = 0, lastR_ = 0; //sudut roda sblmnya
    int64_t last_ns_ = 0; //waktu pengambilan data sblmnya
    rclcpp::Subscription<JointState>::SharedPtr sub_;
    rclcpp::Publisher<Odometry>::SharedPtr pub_;

    public:
        OdometryNode() : Node("odometry_node"),
        r_(declare_parameter("wheel_radius", 0.033)),
        L_(declare_parameter("wheel_separation", 0.16)),
        core_(r_, L_) 
        {
            pub_= create_publisher<Odometry>("/wheel_odom", 10);
            sub_ = this->create_subscription<JointState>(
                "/joint_states", rclcpp::SensorDataQoS(), std::bind(&OdometryNode::onJoint, this,std::placeholders::_1));
            RCLCPP_INFO(get_logger(), "Waiting for /joint_states");
        }
    
    private:
        void onJoint(const JointState& msg){
            int l = -1, r = -1;
            for(size_t i = 0; i<msg.name.size(); ++i){
                if(msg.name[i] == "wheel_left_joint"){
                    l = i;
                } 
                if(msg.name[i] == "wheel_right_joint"){
                    r = i;
                }

            }
            if (l < 0 || r<0 || static_cast<size_t>(l) >= msg.position.size() || static_cast<size_t>(r) >= msg.position.size()){
                return ;
            }
            //sudut roda
            double left = msg.position[l];
            double right = msg.position[r];
            if(!std::isfinite(left) || !std::isfinite(right)){
                return;
            }
            int64_t ns = rclcpp::Time(msg.header.stamp).nanoseconds();
            //data pertama
            if(!ready_){
                ready_ = true;
                lastL_ = left;
                lastR_ = right;
                last_ns_ = ns;
                return;
            }

            if(ns <= last_ns_){
                return;
            }
            //perubahan sudut roda dan waktu
            double dt = (ns - last_ns_) * 1e-9;
            double dl = left - lastL_;
            double dR = right - lastR_;
            core_.update(dl, dR);
            lastL_ = left;
            lastR_ = right;
            last_ns_ = ns;

            //buat pesan odometri
            Odometry out;
            out.header.stamp = msg.header.stamp;
            out.header.frame_id = "wheel_odom";
            out.child_frame_id = "wheel_base";
            out.pose.pose.position.x = core_.x();
            out.pose.pose.position.y = core_.y();
            auto q = core_.quaternion();
            out.pose.pose.orientation.x = q.x;
            out.pose.pose.orientation.y = q.y;
            out.pose.pose.orientation.z = q.z;
            out.pose.pose.orientation.w = q.w;
            out.twist.twist.linear.x = r_ * (dl + dR) / (2.0 * dt);
            out.twist.twist.angular.z = r_ * (dR - dl) / (L_ * dt);
            pub_->publish(out);
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                "x=%.3f m y=%.3f m yaw=%.2f deg",
                core_.x(), core_.y(), core_.yaw()*180/std::acos(-1.0));

        }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OdometryNode>());
    rclcpp::shutdown();
    return 0;
}
