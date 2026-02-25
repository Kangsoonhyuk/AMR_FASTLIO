// cloud_merge_node.cpp
// Merges PaceCat LiDAR + LX Camera point clouds into /merged_cloud in base_scan (LiDAR) frame.
// - Only publishes when new PaceCat data arrives (maintains ~10Hz rate)
// - LX Camera points are downsampled via VoxelGrid filter to reduce load
// - PaceCat points pass through without transform (already in base_scan)
// - FAST_LIO's extrinsic_R handles base_scan → body rotation

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <Eigen/Dense>
#include <cmath>

// Custom point type preserving per-point timestamp through the merge pipeline.
struct EIGEN_ALIGN16 PointXYZIT {
    PCL_ADD_POINT4D;
    float intensity;
    double timestamp;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

POINT_CLOUD_REGISTER_POINT_STRUCT(PointXYZIT,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, intensity, intensity)
    (double, timestamp, timestamp)
)

class CloudMergeNode : public rclcpp::Node
{
public:
    CloudMergeNode() : Node("cloud_merge_node")
    {
        this->declare_parameter<std::string>("output_frame", "base_scan");
        this->get_parameter("output_frame", output_frame_);

        this->declare_parameter<double>("lx_voxel_size", 0.03);
        this->get_parameter("lx_voxel_size", lx_voxel_size_);

        RCLCPP_INFO(this->get_logger(),
            "CloudMergeNode: output_frame=%s, lx_voxel_size=%.2f",
            output_frame_.c_str(), lx_voxel_size_);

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
    // Look up TF and return rotation + translation from source_frame → output_frame_
    bool lookupTF(const std::string& source_frame,
                  Eigen::Matrix3f& R, Eigen::Vector3f& t)
    {
        geometry_msgs::msg::TransformStamped tf_stamped;
        try {
            tf_stamped = tf_buffer_->lookupTransform(
                output_frame_, source_frame, tf2::TimePointZero);
        } catch (const tf2::TransformException& ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "TF %s->%s not available: %s",
                source_frame.c_str(), output_frame_.c_str(), ex.what());
            return false;
        }

        auto& tr = tf_stamped.transform;
        Eigen::Quaternionf q(
            static_cast<float>(tr.rotation.w),
            static_cast<float>(tr.rotation.x),
            static_cast<float>(tr.rotation.y),
            static_cast<float>(tr.rotation.z));
        t = Eigen::Vector3f(
            static_cast<float>(tr.translation.x),
            static_cast<float>(tr.translation.y),
            static_cast<float>(tr.translation.z));
        R = q.toRotationMatrix();
        return true;
    }

    // LX Camera callback: transform, downsample, store (don't publish)
    void lxCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        Eigen::Matrix3f R;
        Eigen::Vector3f t;
        if (!lookupTF(msg->header.frame_id, R, t)) return;

        // LX Camera has no intensity/timestamp — read as PointXYZ
        pcl::PointCloud<pcl::PointXYZ> cloud_in;
        pcl::fromROSMsg(*msg, cloud_in);

        // Transform to body frame
        pcl::PointCloud<pcl::PointXYZ> cloud_transformed;
        cloud_transformed.reserve(cloud_in.size());
        for (const auto& pt : cloud_in.points) {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
                continue;
            Eigen::Vector3f vw = R * Eigen::Vector3f(pt.x, pt.y, pt.z) + t;
            pcl::PointXYZ p;
            p.x = vw[0]; p.y = vw[1]; p.z = vw[2];
            cloud_transformed.push_back(p);
        }

        // Downsample with VoxelGrid
        pcl::PointCloud<pcl::PointXYZ> cloud_filtered;
        if (lx_voxel_size_ > 0 && !cloud_transformed.empty()) {
            pcl::VoxelGrid<pcl::PointXYZ> vg;
            vg.setInputCloud(cloud_transformed.makeShared());
            vg.setLeafSize(lx_voxel_size_, lx_voxel_size_, lx_voxel_size_);
            vg.filter(cloud_filtered);
        } else {
            cloud_filtered = cloud_transformed;
        }

        // Convert to PointXYZIT for merge compatibility
        auto out = std::make_shared<pcl::PointCloud<PointXYZIT>>();
        out->reserve(cloud_filtered.size());
        for (const auto& pt : cloud_filtered.points) {
            PointXYZIT p;
            p.x = pt.x; p.y = pt.y; p.z = pt.z;
            p.intensity = 0.0f;
            p.timestamp = 0.0;
            out->push_back(p);
        }

        std::lock_guard<std::mutex> lock(mtx_);
        latest_lx_ = out;
    }

    // PaceCat callback: pass through without transform (already in base_scan)
    void pacecatCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        pcl::PointCloud<PointXYZIT> cloud_in;
        pcl::fromROSMsg(*msg, cloud_in);

        auto out = std::make_shared<pcl::PointCloud<PointXYZIT>>(std::move(cloud_in));

        {
            std::lock_guard<std::mutex> lock(mtx_);
            latest_pacecat_ = out;
            latest_pacecat_stamp_ = msg->header.stamp;
        }

        publishMerged();
    }

    void publishMerged()
    {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!latest_pacecat_) return;

        pcl::PointCloud<PointXYZIT> merged;
        merged += *latest_pacecat_;
        if (latest_lx_) {
            merged += *latest_lx_;
        }

        sensor_msgs::msg::PointCloud2 out;
        pcl::toROSMsg(merged, out);
        out.header.frame_id = output_frame_;
        out.header.stamp = latest_pacecat_stamp_;
        pub_merged_->publish(out);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lx_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pacecat_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_merged_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    std::mutex mtx_;
    pcl::PointCloud<PointXYZIT>::Ptr latest_lx_;
    pcl::PointCloud<PointXYZIT>::Ptr latest_pacecat_;
    builtin_interfaces::msg::Time latest_pacecat_stamp_;

    std::string output_frame_;
    double lx_voxel_size_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CloudMergeNode>());
    rclcpp::shutdown();
    return 0;
}
