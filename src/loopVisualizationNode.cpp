#include "dcl_slam/msg/loop_info.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point.hpp>

#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>

#include <thread>
#include <mutex>

using namespace std;

class LoopVisualizationNode : public rclcpp::Node
{
public:
    LoopVisualizationNode()
        : Node("loop_visualization_node")
    {
        number_of_robots_ = this->declare_parameter<int>("/number_of_robots", 3);
        this->get_parameter("/number_of_robots", number_of_robots_);

        for(int i = 0; i < number_of_robots_; i++)
        {
            std::string name = "a";
            name[0] += i;

            int id_copy = i;
            auto sub_keypose = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                name+"/distributedMapping/keyposeCloud", 1,
                [this, id_copy](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg){
                    this->keyposeCloudHandler(msg, id_copy);
                });
            sub_keypose_cloud_vec_.push_back(sub_keypose);

            auto sub_loop = this->create_subscription<dcl_slam::msg::LoopInfo>(
                name+"/distributedMapping/loopInfo", 1,
                [this, id_copy](dcl_slam::msg::LoopInfo::ConstSharedPtr msg){
                    this->loopInfoHandler(msg, id_copy);
                });
            sub_loop_info_vec_.push_back(sub_loop);
        }

        pub_loop_closure_constraints_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "distributedMapping/loopClosureConstraints", 1);

        loop_thread_ = std::thread(&LoopVisualizationNode::loopClosureThread, this);
    }

    ~LoopVisualizationNode()
    {
        if(loop_thread_.joinable())
        {
            loop_thread_.join();
        }
    }

private:
    void keyposeCloudHandler(
        const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg,
        int id)
    {
        pcl::PointCloud<pcl::PointXYZI>::Ptr keyposes(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::fromROSMsg(*msg, *keyposes);
        cloud_queue_vec_[id] = *keyposes;
    }

    void loopInfoHandler(
        const dcl_slam::msg::LoopInfo::ConstSharedPtr& msg,
        int /*id*/)
    {
        if((int)msg->noise != 999 && (int)msg->noise != 888)
        {
            gtsam::Symbol symbol0((msg->robot0 + 'a'), msg->index0);
            gtsam::Symbol symbol1((msg->robot1 + 'a'), msg->index1);
            auto it = loop_indexs_.find(symbol0);
            if(it == loop_indexs_.end() || (it != loop_indexs_.end() && it->second != symbol1))
            {
                loop_indexs_[symbol0] = symbol1;
            }
        }
    }

    void loopClosureThread()
    {
        rclcpp::Rate rate(0.1);

        while(rclcpp::ok())
        {
            rate.sleep();

            if(loop_indexs_.empty())
            {
                continue;
            }

            // loop nodes
            visualization_msgs::msg::Marker nodes;
            nodes.header.frame_id = "world";
            nodes.header.stamp = this->now();
            nodes.action = visualization_msgs::msg::Marker::ADD;
            nodes.type = visualization_msgs::msg::Marker::SPHERE_LIST;
            nodes.ns = "loop_nodes";
            nodes.id = 2;
            nodes.pose.orientation.w = 1;
            nodes.scale.x = 0.3; nodes.scale.y = 0.3; nodes.scale.z = 0.3;
            nodes.color.r = 0.93; nodes.color.g = 0.83; nodes.color.b = 0.0;
            nodes.color.a = 1;

            // loop edges
            visualization_msgs::msg::Marker constraints;
            constraints.header.frame_id = "world";
            constraints.header.stamp = this->now();
            constraints.action = visualization_msgs::msg::Marker::ADD;
            constraints.type = visualization_msgs::msg::Marker::LINE_LIST;
            constraints.ns = "loop_constraints";
            constraints.id = 3;
            constraints.pose.orientation.w = 1;
            constraints.scale.x = 0.1;
            constraints.color.r = 1.0; constraints.color.g = 0.91; constraints.color.b = 0.31;
            constraints.color.a = 1;

            pcl::PointXYZI pose_3d;
            int robot0, robot1, index0, index1;
            gtsam::Symbol key0, key1;
            for(auto it = loop_indexs_.begin(); it != loop_indexs_.end(); ++it)
            {
                key0 = it->first;
                key1 = it->second;
                robot0 = key0.chr() - 'a';
                robot1 = key1.chr() - 'a';
                index0 = key0.index();
                index1 = key1.index();

                if((size_t)index0 >= cloud_queue_vec_[robot0].size() || (size_t)index1 >= cloud_queue_vec_[robot1].size())
                {
                    continue;
                }

                geometry_msgs::msg::Point p;
                pose_3d = cloud_queue_vec_[robot0].points[index0];
                p.x = pose_3d.x;
                p.y = pose_3d.y;
                p.z = pose_3d.z;
                nodes.points.push_back(p);
                constraints.points.push_back(p);
                pose_3d = cloud_queue_vec_[robot1].points[index1];
                p.x = pose_3d.x;
                p.y = pose_3d.y;
                p.z = pose_3d.z;
                nodes.points.push_back(p);
                constraints.points.push_back(p);
            }

            // publish loop closure markers
            visualization_msgs::msg::MarkerArray markers_array;
            markers_array.markers.push_back(nodes);
            markers_array.markers.push_back(constraints);
            pub_loop_closure_constraints_->publish(markers_array);
        }
    }

    int number_of_robots_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_loop_closure_constraints_;
    std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> sub_keypose_cloud_vec_;
    std::vector<rclcpp::Subscription<dcl_slam::msg::LoopInfo>::SharedPtr> sub_loop_info_vec_;
    std::map<int, pcl::PointCloud<pcl::PointXYZI>> cloud_queue_vec_;
    std::map<gtsam::Symbol, gtsam::Symbol> loop_indexs_;
    std::thread loop_thread_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LoopVisualizationNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
