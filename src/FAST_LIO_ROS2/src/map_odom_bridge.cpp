// map_odom_bridge.cpp
// Bridges FAST-LIO's localization to Nav2's expected TF tree.
//
// FAST-LIO is the sole odometry/localization source (no wheel odom).
// Caterpillar robots have unreliable wheel encoders due to track slip.
//
// Publishes:
//   - map → odom            (static identity — FAST-LIO is globally accurate)
//   - odom → body           (from FAST-LIO /Odometry, direct pass-through)
//   - /odom topic           (nav_msgs/Odometry for Nav2, child_frame = body)
//
// NOTE: Always stamps TF with this->now() because FAST-LIO may use
//       sensor-relative timestamps (e.g. 20915s) instead of epoch time.
//
// TF tree result:
//   map → odom → body → base_link → base_footprint  (URDF provides body→base_link→base_footprint)
//                     → base_scan                     (URDF provides body→base_scan)

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

class MapOdomBridge : public rclcpp::Node
{
public:
    MapOdomBridge() : Node("map_odom_bridge")
    {
        this->declare_parameter<std::string>("odom_frame", "odom");
        this->declare_parameter<std::string>("body_frame", "body");

        this->get_parameter("odom_frame", odom_frame_);
        this->get_parameter("body_frame", body_frame_);

        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
        static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

        // Publish static transforms (map→odom, map→camera_init)
        publishStaticTransforms();

        // Subscribe to FAST-LIO odometry
        sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/Odometry", rclcpp::SensorDataQoS(),
            std::bind(&MapOdomBridge::odomCallback, this, std::placeholders::_1));

        // Republish odom → body TF at 50Hz (fill between FAST-LIO ~10Hz updates)
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&MapOdomBridge::republishTF, this));

        // Odom topic publisher for Nav2
        pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(
            "/odom", rclcpp::SensorDataQoS());

        RCLCPP_INFO(this->get_logger(),
            "MapOdomBridge: /Odometry → map → %s → %s",
            odom_frame_.c_str(), body_frame_.c_str());
    }

private:
    void publishStaticTransforms()
    {
        std::vector<geometry_msgs::msg::TransformStamped> transforms;
        auto now = this->now();

        // map → odom (identity)
        geometry_msgs::msg::TransformStamped t1;
        t1.header.stamp = now;
        t1.header.frame_id = "map";
        t1.child_frame_id = odom_frame_;
        t1.transform.rotation.w = 1.0;
        transforms.push_back(t1);

        // map → camera_init (identity — keeps FAST-LIO frames connected)
        geometry_msgs::msg::TransformStamped t2;
        t2.header.stamp = now;
        t2.header.frame_id = "map";
        t2.child_frame_id = "camera_init";
        t2.transform.rotation.w = 1.0;
        transforms.push_back(t2);

        static_broadcaster_->sendTransform(transforms);
        RCLCPP_INFO(this->get_logger(),
            "Published static: map → %s, map → camera_init (identity)",
            odom_frame_.c_str());
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        // Store the pose directly (camera_init → body ≡ odom → body)
        latest_pose_ = msg->pose.pose;
        latest_twist_ = msg->twist;
        has_data_ = true;

        // Publish TF immediately with current ROS time (not sensor time)
        auto now = this->now();
        publishOdomTF(now);

        // Republish as /odom topic for Nav2 (also with current ROS time)
        nav_msgs::msg::Odometry odom_out;
        odom_out.header.stamp = now;
        odom_out.header.frame_id = odom_frame_;
        odom_out.child_frame_id = body_frame_;
        odom_out.pose = msg->pose;
        odom_out.twist = msg->twist;
        pub_odom_->publish(odom_out);
    }

    void publishOdomTF(const rclcpp::Time& stamp)
    {
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = stamp;
        t.header.frame_id = odom_frame_;
        t.child_frame_id = body_frame_;
        t.transform.translation.x = latest_pose_.position.x;
        t.transform.translation.y = latest_pose_.position.y;
        t.transform.translation.z = latest_pose_.position.z;
        t.transform.rotation = latest_pose_.orientation;
        tf_broadcaster_->sendTransform(t);
    }

    void republishTF()
    {
        // Keep TF fresh between FAST-LIO updates (~10Hz → 50Hz fill)
        if (!has_data_) return;
        publishOdomTF(this->now());
    }

    std::string odom_frame_;
    std::string body_frame_;
    bool has_data_ = false;

    geometry_msgs::msg::Pose latest_pose_;
    nav_msgs::msg::Odometry::_twist_type latest_twist_;

    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MapOdomBridge>());
    rclcpp::shutdown();
    return 0;
}
