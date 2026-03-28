#include "paramsServer.h"

paramsServer::paramsServer(rclcpp::Node* node) : nh(node)
{
    // robot info
    std::string ns = std::string(nh->get_namespace()); // namespace of robot
    if(ns.length() != 2)
    {
        RCLCPP_ERROR(nh->get_logger(), "Invalid robot prefix (should be either 'a-z' or 'A-Z'): %s", ns.c_str());
        rclcpp::shutdown();
    }
    name_ = ns.substr(1, 1); // remove '/' character
    id_ = name_[0]-'a'; // id of robot

    number_of_robots_ = nh->declare_parameter<int>("number_of_robots", 1);
    if(number_of_robots_ < 1)
    {
        RCLCPP_ERROR(nh->get_logger(), "Invalid robot number (must be positive number): %d", number_of_robots_);
        rclcpp::shutdown();
    }

    std::string param_ns = "dcl_slam";
    // frames name
    world_frame_ = nh->declare_parameter<std::string>(param_ns + ".world_frame", "world");
    odom_frame_ = nh->declare_parameter<std::string>(param_ns + ".odom_frame", "map");

    // lidar configuration
    std::string sensorStr;
    sensorStr = nh->declare_parameter<std::string>(param_ns + ".sensor", "velodyne");
    if(sensorStr == "velodyne")
    {
        sensor_ = LiDARType::VELODYNE;
    }
    else if(sensorStr == "livox")
    {
        sensor_ = LiDARType::LIVOX;
    }
    else
    {
        RCLCPP_ERROR(nh->get_logger(), "Invalid sensor type (must be either 'velodyne' or 'ouster'): %s ", sensorStr.c_str());
        rclcpp::shutdown();
    }
    n_scan_ = nh->declare_parameter<int>(param_ns + ".n_scan", 16);

    // CPU Params
    onboard_cpu_cores_num_ = nh->declare_parameter<int>(param_ns + ".onboard_cpu_cores_num", 4);
    loop_closure_process_interval_ = nh->declare_parameter<float>(param_ns + ".loop_closure_process_interval", 0.02f);
    map_publish_interval_ = nh->declare_parameter<float>(param_ns + ".map_publish_interval", 10.0f);
    mapping_process_interval_ = nh->declare_parameter<float>(param_ns + ".mapping_process_interval", 0.1f);

    // mapping
    global_optmization_enable_ = nh->declare_parameter<bool>(param_ns + ".global_optmization_enable", false);
    use_pcm_ = nh->declare_parameter<bool>(param_ns + ".use_pcm", false);
    pcm_threshold_ = nh->declare_parameter<float>(param_ns + ".pcm_threshold", 0.75f);
    use_between_noise_ = nh->declare_parameter<bool>(param_ns + ".use_between_noise", false);
    optmization_maximum_iteration_ = nh->declare_parameter<int>(param_ns + ".optmization_maximum_iteration", 100);
    fail_safe_wait_time_ = nh->declare_parameter<float>(param_ns + ".failsafe_wait_time", 1.0f);
    fail_safe_steps_ = static_cast<int>(fail_safe_wait_time_/mapping_process_interval_);
    rotation_estimate_change_threshold_ = nh->declare_parameter<float>(param_ns + ".rotation_estimate_change_threshold", 0.1f);
    pose_estimate_change_threshold_ = nh->declare_parameter<float>(param_ns + ".pose_estimate_change_threshold", 0.1f);
    gamma_ = nh->declare_parameter<float>(param_ns + ".gamma", 1.0f);
    use_flagged_init_ = nh->declare_parameter<bool>(param_ns + ".use_flagged_init", true);
    use_landmarks_ = nh->declare_parameter<bool>(param_ns + ".use_landmarks", false);
    use_heuristics_ = nh->declare_parameter<bool>(param_ns + ".use_heuristics", true);

    // downsample
    map_leaf_size_ = nh->declare_parameter<float>(param_ns + ".map_leaf_size", 0.4f);
    descript_leaf_size_ = nh->declare_parameter<float>(param_ns + ".descript_leaf_size", 0.1f);

    // loop closure
    intra_robot_loop_closure_enable_ = nh->declare_parameter<bool>(param_ns + ".intra_robot_loop_closure_enable", true);
    inter_robot_loop_closure_enable_ = nh->declare_parameter<bool>(param_ns + ".inter_robot_loop_closure_enable", true);

    std::string descriptor_type_;
    descriptor_type_ = nh->declare_parameter<std::string>(param_ns + ".descriptor_type", "");
    if(descriptor_type_ == "ScanContext")
    {
        descriptor_type_num_ = DescriptorType::ScanContext;
    }
    else if(descriptor_type_ == "LidarIris")
    {
        descriptor_type_num_ = DescriptorType::LidarIris;
    }
    else if(descriptor_type_ == "M2DP")
    {
        descriptor_type_num_ = DescriptorType::M2DP;
    }
    else
    {
        inter_robot_loop_closure_enable_ = false;
        RCLCPP_WARN(nh->get_logger(), "Invalid descriptor type: %s, turn off interloop...", descriptor_type_.c_str());
    }

    knn_candidates_ = nh->declare_parameter<int>(param_ns + ".knn_candidates", 10);
    exclude_recent_frame_num_ = nh->declare_parameter<int>(param_ns + ".exclude_recent_frame_num", 30);
    search_radius_ = nh->declare_parameter<float>(param_ns + ".search_radius", 15.0f);
    match_mode_ = nh->declare_parameter<int>(param_ns + ".match_mode", 2);
    iris_row_ = nh->declare_parameter<int>(param_ns + ".iris_row", 80);
    iris_column_ = nh->declare_parameter<int>(param_ns + ".iris_column", 360);
    descriptor_distance_threshold_ = nh->declare_parameter<float>(param_ns + ".descriptor_distance_threshold", 0.4f);
    history_keyframe_search_num_ = nh->declare_parameter<int>(param_ns + ".history_keyframe_search_num", 16);
    fitness_score_threshold_ = nh->declare_parameter<float>(param_ns + ".fitness_score_threshold", 0.2f);
    ransac_maximum_iteration_ = nh->declare_parameter<int>(param_ns + ".ransac_maximum_iteration", 1000);
    ransac_threshold_ = nh->declare_parameter<float>(param_ns + ".ransac_threshold", 0.5f);
    ransac_outlier_reject_threshold_ = nh->declare_parameter<float>(param_ns + ".ransac_outlier_reject_threshold", 0.05f);

    // keyframe params
    keyframe_distance_threshold_ = nh->declare_parameter<float>(param_ns + ".keyframe_distance_threshold", 1.0f);
    keyframe_angle_threshold_ = nh->declare_parameter<float>(param_ns + ".keyframe_angle_threshold", 0.2f);

    // visualization
    global_map_visualization_radius_ = nh->declare_parameter<float>(param_ns + ".global_map_visualization_radius", 60.0f);

    // output directory
    save_directory_ = nh->declare_parameter<std::string>(param_ns + ".save_directory", "/dcl_output");
}


Eigen::Affine3f paramsServer::gtsamPoseToAffine3f(gtsam::Pose3 pose)
{
    return pcl::getTransformation(pose.translation().x(), pose.translation().y(), pose.translation().z(),
        pose.rotation().roll(), pose.rotation().pitch(), pose.rotation().yaw());
}

geometry_msgs::msg::Transform paramsServer::gtsamPoseToTransform(gtsam::Pose3 pose)
{
    geometry_msgs::msg::Transform transform_msg;
    transform_msg.translation.x = pose.translation().x();
    transform_msg.translation.y = pose.translation().y();
    transform_msg.translation.z = pose.translation().z();
    transform_msg.rotation.w = pose.rotation().toQuaternion().w();
    transform_msg.rotation.x = pose.rotation().toQuaternion().x();
    transform_msg.rotation.y = pose.rotation().toQuaternion().y();
    transform_msg.rotation.z = pose.rotation().toQuaternion().z();

    return transform_msg;
}


gtsam::Pose3 paramsServer::transformToGtsamPose(const geometry_msgs::msg::Transform& pose)
{
    return gtsam::Pose3(gtsam::Rot3::Quaternion(pose.rotation.w, pose.rotation.x, pose.rotation.y, pose.rotation.z),
        gtsam::Point3(pose.translation.x, pose.translation.y, pose.translation.z));
}


gtsam::Pose3 paramsServer::pclPointTogtsamPose3(PointPose6D point)
{
    return gtsam::Pose3(gtsam::Rot3::RzRyRx(double(point.roll), double(point.pitch), double(point.yaw)),
        gtsam::Point3(double(point.x), double(point.y), double(point.z)));
}


pcl::PointCloud<PointPose3D>::Ptr paramsServer::transformPointCloud(pcl::PointCloud<PointPose3D> cloud_in, PointPose6D* pose)
{
    pcl::PointCloud<PointPose3D>::Ptr cloud_out(new pcl::PointCloud<PointPose3D>());

    int cloud_size = cloud_in.size();
    cloud_out->resize(cloud_size);

    Eigen::Affine3f trans_cur = pcl::getTransformation(pose->x, pose->y, pose->z, pose->roll, pose->pitch, pose->yaw);

    #pragma omp parallel for num_threads(onboard_cpu_cores_num_)
    for(int i = 0; i < cloud_size; ++i)
    {
        const auto &p_from = cloud_in.points[i];
        cloud_out->points[i].x = trans_cur(0,0)*p_from.x + trans_cur(0,1)*p_from.y + trans_cur(0,2)*p_from.z + trans_cur(0,3);
        cloud_out->points[i].y = trans_cur(1,0)*p_from.x + trans_cur(1,1)*p_from.y + trans_cur(1,2)*p_from.z + trans_cur(1,3);
        cloud_out->points[i].z = trans_cur(2,0)*p_from.x + trans_cur(2,1)*p_from.y + trans_cur(2,2)*p_from.z + trans_cur(2,3);
        cloud_out->points[i].intensity = p_from.intensity;
    }
    return cloud_out;
}

pcl::PointCloud<PointPose3D>::Ptr paramsServer::transformPointCloud(pcl::PointCloud<PointPose3D> cloud_in, gtsam::Pose3 pose)
{
    pcl::PointCloud<PointPose3D>::Ptr cloud_out(new pcl::PointCloud<PointPose3D>());

    int cloud_size = cloud_in.size();
    cloud_out->resize(cloud_size);

    Eigen::Affine3f trans_cur = pcl::getTransformation(pose.translation().x(), pose.translation().y(), pose.translation().z(),
        pose.rotation().roll(), pose.rotation().pitch(), pose.rotation().yaw());

    #pragma omp parallel for num_threads(onboard_cpu_cores_num_)
    for(int i = 0; i < cloud_size; ++i)
    {
        const auto &p_from = cloud_in.points[i];
        cloud_out->points[i].x = trans_cur(0,0)*p_from.x + trans_cur(0,1)*p_from.y + trans_cur(0,2)*p_from.z + trans_cur(0,3);
        cloud_out->points[i].y = trans_cur(1,0)*p_from.x + trans_cur(1,1)*p_from.y + trans_cur(1,2)*p_from.z + trans_cur(1,3);
        cloud_out->points[i].z = trans_cur(2,0)*p_from.x + trans_cur(2,1)*p_from.y + trans_cur(2,2)*p_from.z + trans_cur(2,3);
        cloud_out->points[i].intensity = p_from.intensity;
    }
    return cloud_out;
}
