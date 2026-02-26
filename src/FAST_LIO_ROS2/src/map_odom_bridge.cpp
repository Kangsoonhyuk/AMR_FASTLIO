// map_odom_bridge.cpp
// Publishes static identity TFs to connect FAST-LIO frames to Nav2 frames.
//
// FAST-LIO publishes: camera_init → body (dynamic, ~10Hz)
// URDF publishes:     body → base_scan, body → base_link → base_footprint
//
// This node adds:
//   - map → camera_init  (static identity)
//   - map → odom          (static identity, for Nav2 local_costmap)
//
// TF tree result:
//   map → camera_init → body → base_link   (FAST-LIO + URDF)
//                            → base_scan    (URDF)
//   map → odom                              (Nav2 reference)

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

class MapOdomBridge : public rclcpp::Node
{
public:
    MapOdomBridge() : Node("map_odom_bridge")
    {
        static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

        std::vector<geometry_msgs::msg::TransformStamped> transforms;
        auto now = this->now();

        // map → camera_init (identity)
        geometry_msgs::msg::TransformStamped t1;
        t1.header.stamp = now;
        t1.header.frame_id = "map";
        t1.child_frame_id = "camera_init";
        t1.transform.rotation.w = 1.0;
        transforms.push_back(t1);

        // map → odom (identity)
        geometry_msgs::msg::TransformStamped t2;
        t2.header.stamp = now;
        t2.header.frame_id = "map";
        t2.child_frame_id = "odom";
        t2.transform.rotation.w = 1.0;
        transforms.push_back(t2);

        static_broadcaster_->sendTransform(transforms);

        RCLCPP_INFO(this->get_logger(),
            "Published static: map → camera_init, map → odom (identity)");
    }

private:
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MapOdomBridge>());
    rclcpp::shutdown();
    return 0;
}
