// cloud_merge_node.cpp
// Merges two point cloud sources into a single /merged_cloud topic in base_link frame.
//   - /lx_camera_node/LxCamera_Cloud : lx_camera cloud in mrdvs_tof frame
//                                       (lx_camera broadcasts TF base_link → mrdvs_tof)
//   - /pointcloud                    : pacecat cloud in base_link frame (90° yaw corrected)
//
// Output: /merged_cloud in base_link frame (PointXYZI)
// Does NOT require FAST-LIO. Only lx_camera and pacecat need to be running.

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <Eigen/Dense>
#include <cmath>

class CloudMergeNode : public rclcpp::Node
{
public:
    CloudMergeNode() : Node("cloud_merge_node")
    {
        this->declare_parameter<double>("pacecat_yaw_deg", 90.0);
        this->declare_parameter<std::string>("output_frame", "base_link");

        double yaw_deg;
        this->get_parameter("pacecat_yaw_deg", yaw_deg);
        this->get_parameter("output_frame", output_frame_);

        float yaw_rad = static_cast<float>(yaw_deg * M_PI / 180.0);
        float c = std::cos(yaw_rad), s = std::sin(yaw_rad);
        rot_z_ << c, -s, 0.0f,
                   s,  c, 0.0f,
                   0.0f, 0.0f, 1.0f;

        RCLCPP_INFO(this->get_logger(),
            "CloudMergeNode: pacecat_yaw_deg=%.1f, output_frame=%s",
            yaw_deg, output_frame_.c_str());

        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        sub_lx_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/lx_camera_node/LxCamera_Cloud", 10,
            std::bind(&CloudMergeNode::lxCallback, this, std::placeholders::_1));

        sub_pacecat_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/pointcloud", 10,
            std::bind(&CloudMergeNode::pacecatCallback, this, std::placeholders::_1));

        pub_merged_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/merged_cloud", 10);
    }

private:
    // Transform lx_camera cloud from mrdvs_tof → output_frame via TF.
    // Deserializes once and stores result as PCL object directly.
    bool transformCloud(
        const sensor_msgs::msg::PointCloud2::SharedPtr& msg_in,
        pcl::PointCloud<pcl::PointXYZI>& cloud_out)
    {
        geometry_msgs::msg::TransformStamped tf_stamped;
        try {
            tf_stamped = tf_buffer_->lookupTransform(
                output_frame_, msg_in->header.frame_id, tf2::TimePointZero);
        } catch (const tf2::TransformException& ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "TF %s→%s not available: %s",
                msg_in->header.frame_id.c_str(), output_frame_.c_str(), ex.what());
            return false;
        }

        auto& tr = tf_stamped.transform;
        Eigen::Quaternionf q(
            static_cast<float>(tr.rotation.w),
            static_cast<float>(tr.rotation.x),
            static_cast<float>(tr.rotation.y),
            static_cast<float>(tr.rotation.z));
        Eigen::Vector3f t(
            static_cast<float>(tr.translation.x),
            static_cast<float>(tr.translation.y),
            static_cast<float>(tr.translation.z));
        Eigen::Matrix3f R = q.toRotationMatrix();

        pcl::PointCloud<pcl::PointXYZI> cloud_in;
        pcl::fromROSMsg(*msg_in, cloud_in);  // deserialize once
        cloud_out.clear();
        cloud_out.reserve(cloud_in.size());

        for (const auto& pt : cloud_in.points) {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
                continue;
            Eigen::Vector3f vw = R * Eigen::Vector3f(pt.x, pt.y, pt.z) + t;
            pcl::PointXYZI p;
            p.x = vw[0]; p.y = vw[1]; p.z = vw[2];
            p.intensity = pt.intensity;
            cloud_out.push_back(p);
        }
        return true;
    }

    void lxCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        // Deserialize + TF transform once, store as PCL object
        pcl::PointCloud<pcl::PointXYZI> cloud;
        if (!transformCloud(msg, cloud)) return;

        latest_lx_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>(std::move(cloud));
        latest_lx_stamp_ = msg->header.stamp;

        publishMerged();
    }

    void pacecatCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        // Deserialize once, apply yaw rotation, store as PCL object
        pcl::PointCloud<pcl::PointXYZI> cloud_in;
        pcl::fromROSMsg(*msg, cloud_in);  // deserialize once

        pcl::PointCloud<pcl::PointXYZI> cloud_out;
        cloud_out.reserve(cloud_in.size());

        for (const auto& pt : cloud_in.points) {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
                continue;
            Eigen::Vector3f vr = rot_z_ * Eigen::Vector3f(pt.x, pt.y, pt.z);
            pcl::PointXYZI p;
            p.x = vr[0]; p.y = vr[1]; p.z = vr[2];
            p.intensity = pt.intensity;
            cloud_out.push_back(p);
        }

        latest_pacecat_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>(std::move(cloud_out));
        latest_pacecat_stamp_ = msg->header.stamp;

        publishMerged();
    }

    void publishMerged()
    {
        if (!latest_lx_ && !latest_pacecat_) return;

        // Merge PCL objects directly — no extra deserialization
        pcl::PointCloud<pcl::PointXYZI> merged;
        if (latest_lx_)      merged += *latest_lx_;
        if (latest_pacecat_) merged += *latest_pacecat_;

        // Serialize once for publishing
        sensor_msgs::msg::PointCloud2 out;
        pcl::toROSMsg(merged, out);
        out.header.frame_id = output_frame_;
        // Use pacecat sensor timestamp (matches IMU uptime domain)
        out.header.stamp = latest_pacecat_ ? latest_pacecat_stamp_ : latest_lx_stamp_;
        pub_merged_->publish(out);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lx_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pacecat_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_merged_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Store as PCL objects — no repeated deserialization overhead
    pcl::PointCloud<pcl::PointXYZI>::Ptr latest_lx_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr latest_pacecat_;
    builtin_interfaces::msg::Time latest_lx_stamp_;
    builtin_interfaces::msg::Time latest_pacecat_stamp_;

    Eigen::Matrix3f rot_z_;
    std::string output_frame_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CloudMergeNode>());
    rclcpp::shutdown();
    return 0;
}
