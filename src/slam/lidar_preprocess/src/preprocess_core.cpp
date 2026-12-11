#include "lidar_preprocess/preprocess.h"
#include <pcl/filters/radius_outlier_removal.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace {
double elapsed_ms(std::chrono::steady_clock::time_point start,
                  std::chrono::steady_clock::time_point end)
{
    return std::chrono::duration<double, std::milli>(end - start).count();
}

constexpr double kOutlierRadius = 0.3;
constexpr int kMinNeighbors = 5;
using Cell = std::array<int, 3>;

struct CellHash
{
    std::size_t operator()(const Cell & cell) const noexcept
    {
        return (std::uint32_t(cell[0]) * 73856093u) ^
               (std::uint32_t(cell[1]) * 19349663u) ^
               (std::uint32_t(cell[2]) * 83492791u);
    }
};

void remove_radius_outliers(const Preprocessor::PointCloudT::Ptr & cloud)
{
    // A cell is slightly wider than the search radius to accommodate float
    // distance rounding at a cell boundary. Only adjacent cells can contribute.
    const double cell_size = std::nextafter(static_cast<float>(kOutlierRadius),
                                         std::numeric_limits<float>::infinity());
    const double radius_squared = kOutlierRadius * kOutlierRadius;
    std::unordered_map<Cell, std::vector<std::size_t>, CellHash> cells;
    cells.reserve(cloud->size());
    std::vector<Cell> point_cells;
    point_cells.reserve(cloud->size());
    for (std::size_t i = 0; i < cloud->size(); ++i) {
        const auto & p = (*cloud)[i];
        // Keep the integer cell calculation bounded even for malformed inputs.
        if (std::max({std::fabs(p.x), std::fabs(p.y), std::fabs(p.z)}) > 1e6f) {
            pcl::RadiusOutlierRemoval<Preprocessor::PointT> filter;
            filter.setRadiusSearch(kOutlierRadius);
            filter.setMinNeighborsInRadius(kMinNeighbors);
            filter.setInputCloud(cloud);
            filter.filter(*cloud);
            return;
        }
        const Cell cell{static_cast<int>(std::floor(p.x / cell_size)),
                        static_cast<int>(std::floor(p.y / cell_size)),
                        static_cast<int>(std::floor(p.z / cell_size))};
        point_cells.push_back(cell);
        cells[cell].push_back(i);
    }

    Preprocessor::PointCloudT::VectorType retained;
    retained.reserve(cloud->size());
    for (std::size_t i = 0; i < cloud->size(); ++i) {
        const auto & p = (*cloud)[i];
        const auto & cell = point_cells[i];
        // As with PCL's dense-cloud search, the query point counts as a neighbor.
        int needed = kMinNeighbors + 1;
        const auto count_cell = [&](const Cell & key) {
            const auto found = cells.find(key);
            if (found == cells.end()) return;
            for (const auto index : found->second) {
                const auto & other = (*cloud)[index];
                const float dx = p.x - other.x;
                const float dy = p.y - other.y;
                const float dz = p.z - other.z;
                const float distance_squared = dx * dx + dy * dy + dz * dz;
                if (distance_squared <= radius_squared && --needed == 0) break;
            }
        };
        count_cell(cell);
        for (int x = -1; x <= 1 && needed > 0; ++x) {
            for (int y = -1; y <= 1 && needed > 0; ++y) {
                for (int z = -1; z <= 1 && needed > 0; ++z) {
                    if (x == 0 && y == 0 && z == 0) continue;
                    count_cell({cell[0] + x, cell[1] + y, cell[2] + z});
                }
            }
        }
        if (needed == 0) retained.push_back(p);
    }
    cloud->points.swap(retained);
    cloud->width = cloud->size();
    cloud->height = 1;
}
}


Preprocessor::Preprocessor() :  node_handle_(), private_node_handle_("~"), front_cloud_ptr_(new PointCloudT),
                                left_cloud_ptr_(new PointCloudT), right_cloud_ptr_(new PointCloudT), 
                                middle_cloud_ptr_(new PointCloudT), all_cloud_ptr_(new PointCloudT),
                                sync(syncPolicy(100))
{
    private_node_handle_.param("staticyaml_dir", staticyaml_dir_, std::string(""));
    ReadStaticYaml(staticyaml_dir_);
    private_node_handle_.param("isMultiLidar", isMultiLidar, false);
    private_node_handle_.param("parallel_filters", parallel_filters_, true);

    const double yaml_ground_leaf = ground_voxel_leaf_size_;
    private_node_handle_.param("ground_voxel_leaf_size", ground_voxel_leaf_size_, yaml_ground_leaf);
    const bool yaml_scan_classifier = use_autoware_scan_ground_filter_;
    private_node_handle_.param("use_autoware_scan_ground_filter",
                               use_autoware_scan_ground_filter_, yaml_scan_classifier);
    if (!std::isfinite(ground_voxel_leaf_size_) || ground_voxel_leaf_size_ < 0.05 ||
        ground_voxel_leaf_size_ > 1.0) {
        throw std::invalid_argument("ground_voxel_leaf_size must be between 0.05 and 1.0 m");
    }
    downSizeFilterGround.setLeafSize(ground_voxel_leaf_size_, ground_voxel_leaf_size_, ground_voxel_leaf_size_);
    private_node_handle_.param("publish_legacy_ndt_cloud", publish_legacy_ndt_cloud_, false);
    if (publish_legacy_ndt_cloud_)
        downSizeFilterNdtGround.setLeafSize(0.6, 0.6, 0.6);

    size_L = 50;  //50
    size_W = 50;  //120
    size_cell = cell_size_ ;
    ROS_INFO("Ground segmentation: %s",
        use_autoware_scan_ground_filter_ ? "Autoware ScanGroundFilter (non-grid)" : "legacy grid");
    if (use_autoware_scan_ground_filter_ && !publish_legacy_ndt_cloud_) return;
    
    cell_isCover = new int*[int(2*size_L/size_cell)] ;
    for (size_t i = 0; i < int(2*size_L/size_cell); i++)
        cell_isCover[i] = new int[int(2*size_W/size_cell)];

    cell_max_Z = new float*[int(2*size_L/size_cell)] ;
    for (size_t i = 0; i < int(2*size_L/size_cell); i++)
        cell_max_Z[i] = new float[int(2*size_W/size_cell)];

    cell_min_Z = new float*[int(2*size_L/size_cell)] ;
    for (size_t i = 0; i < int(2*size_L/size_cell); i++)
        cell_min_Z[i] = new float[int(2*size_W/size_cell)];

    cell_not_ground = new int*[int(2*size_L/size_cell)] ;
    for (size_t i = 0; i < int(2*size_L/size_cell); i++)
        cell_not_ground[i] = new int[int(2*size_W/size_cell)];
}

Preprocessor::~Preprocessor()
{
    if (use_autoware_scan_ground_filter_ && !publish_legacy_ndt_cloud_) return;

    for (size_t i = 0; i < int(2*size_L/size_cell); i++)
        delete[] cell_isCover[i];
    delete[] cell_isCover ;

    for (size_t i = 0; i < int(2*size_L/size_cell); i++)
        delete[] cell_max_Z[i];
    delete[] cell_max_Z ;

    for (size_t i = 0; i < int(2*size_L/size_cell); i++)
        delete[] cell_min_Z[i];
    delete[] cell_min_Z ;

    for (size_t i = 0; i < int(2*size_L/size_cell); i++)
        delete[] cell_not_ground[i];
    delete[] cell_not_ground ;
}


void Preprocessor::Run()
{
    // ground_middle_pub_ = nh_.advertise<pcl::PCLPointCloud2>("/middle_lidar_pcl", 10); //PCL格式的点云
    // ground_front_pub_  = nh_.advertise<pcl::PCLPointCloud2>("/front_lidar_pcl", 10); 
    // ground_left_pub_   = nh_.advertise<pcl::PCLPointCloud2>("/left_lidar_pcl", 10);
    // ground_right_pub_  = nh_.advertise<pcl::PCLPointCloud2>("/right_lidar_pcl", 10);
    // points_concat_pub_ = nh_.advertise<pcl::PCLPointCloud2>("/concat_lidar_pcl", 10);

    if (publish_legacy_ndt_cloud_)
        ros_ndt_points_pub_ =
            nh_.advertise<sensor_msgs::PointCloud2>("/all_lidars_preprocessed_ndt_ros", 10);

    if (isMultiLidar)
    {
        ros::Rate rate(10);

        ros_concat_points_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/all_lidars_concat_ros", 10); //总的拼接后的ros点云
        ros_cliped_all_points_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/all_lidars_preprocessed_ros", 10); //总的拼接、预处理后的有地面的ros点云
        ros_cliped_without_ground_points_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/all_lidars_preprocessed_without_ground_ros", 10); //总的拼接、预处理后的无地面的ros点云
        ros_ground_points_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/all_lidars_preprocessed_ground_ros", 10); //总的拼接、预处理后的地面的ros点云

        // ①分别接收2个topic
        mf_front_sub.subscribe(ros::get_node(), front_lidar_sub_topic_, rmw_qos_profile_sensor_data);
        // mf_left_sub.  subscribe(node_handle_, left_lidar_sub_topic_,   50, ros::TransportHints().tcpNoDelay());
        // mf_right_sub. subscribe(node_handle_, right_lidar_sub_topic_,  50, ros::TransportHints().tcpNoDelay());
        mf_middle_sub.subscribe(ros::get_node(), middle_lidar_sub_topic_, rmw_qos_profile_sensor_data);
        
        // ②将2个topic的数据进行同步
        // sync.connectInput(mf_front_sub, mf_left_sub, mf_right_sub, mf_middle_sub);
        // sync.registerCallback(boost::bind(&Preprocessor::MultiLidarCallback, this, _1, _2, _3, _4));
        sync.connectInput(mf_front_sub, mf_middle_sub);
        sync.registerCallback(std::bind(
            &Preprocessor::MultiLidarCallback, this,
            std::placeholders::_1, std::placeholders::_2));

        while(ros::ok())
        {
            double start_time = ros::Time::now().toSec();
            ros::spinOnce();
            if (publish_legacy_ndt_cloud_ && !isLidarGotIn[3]) {
                rate.sleep();
                continue;
            }

            // *all_cloud_ptr_ = *left_cloud_ptr_ + *right_cloud_ptr_;
            // *all_cloud_ptr_ = *front_cloud_ptr_ + *all_cloud_ptr_;
            // *all_cloud_ptr_ = *middle_cloud_ptr_ + *all_cloud_ptr_;
            *all_cloud_ptr_ = *front_cloud_ptr_ + *middle_cloud_ptr_;
            all_cloud_ptr_->header.stamp = middle_cloud_ptr_->header.stamp;

            TransformCloud2TargetLink(all_cloud_ptr_, T_middle2veh); //将激光雷达坐标系/rslida_link转到车体坐标系/veh
            // points_concat_pub_.publish(*all_cloud_ptr_);  
            TransPubPCL2ROS(all_cloud_ptr_, ros_concat_points_pub_);

            PointCloudT::Ptr cloud_cliped_all_ptr(new PointCloudT);
            PointCloudT::Ptr cloud_cliped_without_ground_ptr(new PointCloudT);
            PointCloudT::Ptr cloud_cliped_ground_ptr(new PointCloudT);

            ProcessCloudStreams(all_cloud_ptr_, cloud_cliped_all_ptr, cloud_cliped_without_ground_ptr,
                                cloud_cliped_ground_ptr);

            TransPubPCL2ROS(cloud_cliped_all_ptr, ros_cliped_all_points_pub_);
            TransPubPCL2ROS(cloud_cliped_without_ground_ptr, ros_cliped_without_ground_points_pub_);
            TransPubPCL2ROS(cloud_cliped_ground_ptr, ros_ground_points_pub_);

            ROS_INFO("\033[32mLidar's State:   Front:  %d,   Left:  %d,   Right:  %d,   Middle:  %d", 
                    isLidarGotIn[0], isLidarGotIn[1], isLidarGotIn[2], isLidarGotIn[3]);
            std::fill(std::begin(isLidarGotIn), std::end(isLidarGotIn), 0);

            double end_time = ros::Time::now().toSec();
            ROS_INFO("once spin cost time: %f sec",end_time-start_time);
            rate.sleep();
            std::cout << "--------------------------once spin-----------------------------------" << std::endl;
        }
    }
    // 单个雷达
    else
    {
        ros_cliped_all_points_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/all_lidars_preprocessed_ros", 10); //总的拼接、预处理后的有地面的ros点云
        ros_cliped_without_ground_points_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/all_lidars_preprocessed_without_ground_ros", 10); //总的拼接、预处理后的无地面的ros点云
        ros_ground_points_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/all_lidars_preprocessed_ground_ros", 10); //总的拼接、预处理后的地面的ros点云

        points_middle_sub_ = node_handle_.subscribe<sensor_msgs::PointCloud2>(
            // Keep the newest scan when filtering is slower than the LiDAR.
            // Queuing old scans delays both localization and obstacle maps.
            middle_lidar_sub_topic_, 1, &Preprocessor::SingleLidarCallback, this);

        ros::spin();
    }
}

// void Preprocessor::MultiLidarCallback(const sensor_msgs::PointCloud2ConstPtr & front, const sensor_msgs::PointCloud2ConstPtr & left,
//                                       const sensor_msgs::PointCloud2ConstPtr & right, const sensor_msgs::PointCloud2ConstPtr & middle)
void Preprocessor::MultiLidarCallback(const sensor_msgs::PointCloud2ConstPtr & front,  const sensor_msgs::PointCloud2ConstPtr & middle)
{
    isLidarGotIn[0] = 1;
    LidarTimeNow[0] = front->header.stamp;
    PointCloudT::Ptr front_pcl(new PointCloudT);
    pcl::fromROSMsg(*front, *front_pcl);
    TransformCloud2TargetLink(front_pcl, T_front2middle_); //转到middle_lidar下
    front_pcl->header.frame_id = "rslidar_link";
    // ground_front_pub_.publish(front_pcl);
    front_cloud_ptr_->clear();
    *front_cloud_ptr_ = *front_pcl;

    // isLidarGotIn[1] = 1;
    // LidarTimeNow[1] = left->header.stamp;
    // PointCloudT::Ptr left_pcl(new PointCloudT);
    // pcl::fromROSMsg(*left, *left_pcl);
    // TransformCloud2TargetLink(left_pcl, T_left2middle_); //转到middle_lidar下
    // left_pcl->header.frame_id = "rslidar_link";
    // // ground_left_pub_.publish(left_pcl);
    // left_cloud_ptr_->clear();
    // *left_cloud_ptr_ = *left_pcl;

    // isLidarGotIn[2] = 1;
    // LidarTimeNow[2] = right->header.stamp;
    // PointCloudT::Ptr right_pcl(new PointCloudT);
    // pcl::fromROSMsg(*right, *right_pcl);
    // TransformCloud2TargetLink(right_pcl,T_right2middle_);
    // right_pcl->header.frame_id = "rslidar_link";
    // // ground_right_pub_.publish(right_pcl);
    // right_cloud_ptr_->clear();
    // *right_cloud_ptr_ = *right_pcl;

    isLidarGotIn[3] = 1;
    LidarTimeNow[3] = middle->header.stamp;
    PointCloudT::Ptr middle_pcl(new PointCloudT);
    pcl::fromROSMsg(*middle, *middle_pcl);
    middle_pcl->header.frame_id = "rslidar_link";
    // ground_middle_pub_.publish(middle_pcl);
    middle_cloud_ptr_->clear();
    *middle_cloud_ptr_ = *middle_pcl;

    // double min_t = LidarTimeNow[0].toSec();
    // double max_t = LidarTimeNow[0].toSec();
    // for (int i = 1; i < 4; i++)
    // {
    //     if (LidarTimeNow[i].toSec() < min_t)
    //         min_t = LidarTimeNow[i].toSec();
    //     if (LidarTimeNow[i].toSec() > max_t)
    //         max_t = LidarTimeNow[i].toSec();
    // }

    ROS_INFO("\033[33mMax_Diff_Time is:  %f ms", (fabs(LidarTimeNow[0].toSec() - LidarTimeNow[3].toSec()))*1000 );
}

void Preprocessor::SingleLidarCallback(const sensor_msgs::PointCloud2ConstPtr & middle)
{
    const auto begin = std::chrono::steady_clock::now();
    const double callback_time_sec = std::chrono::duration<double>(begin.time_since_epoch()).count();
    const double gap_ms = last_callback_time_sec_ > 0.0 ?
        (callback_time_sec - last_callback_time_sec_) * 1000.0 : 0.0;
    last_callback_time_sec_ = callback_time_sec;
    const double input_age_ms = (ros::get_node()->now() - rclcpp::Time(middle->header.stamp)).seconds() * 1000.0;
    PointCloudT::Ptr middle_pcl(new PointCloudT);
    pcl::fromROSMsg(*middle, *middle_pcl);
    middle_pcl->header.frame_id = "rslidar_link";
    middle_cloud_ptr_->clear();
    *middle_cloud_ptr_ = *middle_pcl;

    TransformCloud2TargetLink(middle_cloud_ptr_, T_middle2veh); //  矫正32线的位置和角度，变换到/veh坐标系下

    PointCloudT::Ptr cloud_cliped_all_ptr(new PointCloudT);
    PointCloudT::Ptr cloud_cliped_without_ground_ptr(new PointCloudT);
    PointCloudT::Ptr cloud_cliped_ground_ptr(new PointCloudT);

    ProcessCloudStreams(middle_cloud_ptr_, cloud_cliped_all_ptr, cloud_cliped_without_ground_ptr,
                        cloud_cliped_ground_ptr);
    const auto filtered = std::chrono::steady_clock::now();
    TransPubPCL2ROS(cloud_cliped_all_ptr, ros_cliped_all_points_pub_);
    TransPubPCL2ROS(cloud_cliped_without_ground_ptr, ros_cliped_without_ground_points_pub_);
    TransPubPCL2ROS(cloud_cliped_ground_ptr, ros_ground_points_pub_);
    const auto end = std::chrono::steady_clock::now();
    RCLCPP_INFO_THROTTLE(ros::get_logger(), ros::get_clock(), 1000,
        "Preprocess timing: stamp=%d.%09u input_age=%.1fms callback_gap=%.1fms "
        "total=%.1fms split=%.1fms obstacle=%.1fms ground=%.1fms voxel=%.1fms "
        "filters_wall=%.1fms publish=%.1fms parallel=%d points=%zu/%zu",
        middle->header.stamp.sec, middle->header.stamp.nanosec, input_age_ms, gap_ms,
        elapsed_ms(begin,end), filter_timings_.split_ms, filter_timings_.obstacle_ms,
        filter_timings_.ground_ms, filter_timings_.voxel_ms, filter_timings_.filters_wall_ms,
        elapsed_ms(filtered,end), parallel_filters_, middle_cloud_ptr_->size(), cloud_cliped_all_ptr->size());
}

void Preprocessor::TransformCloud2TargetLink(PointCloudT::Ptr in_cloud, Eigen::Matrix4d Trans)
{
    Eigen::Matrix4d Trans_ = Trans;
    pcl::transformPointCloud(*in_cloud, *in_cloud, Trans_);
}

void Preprocessor::TransPubPCL2ROS(PointCloudT::Ptr &input_cloud, ros::Publisher ros_pub) 
{
    sensor_msgs::PointCloud2 output;
    pcl::toROSMsg(*input_cloud, output);
    output.header = pcl_conversions::fromPCL(input_cloud->header);
    output.header.frame_id = "veh"; // T_middle2veh has already put points in veh coordinates.
    ros_pub.publish(output);
}

void Preprocessor::ClassifyLegacyGrid(const PointCloudT & cloud)
{
    // 初始化
    for (unsigned int i = 0; i < int(2*size_L/size_cell); i++)
    { 
        for (unsigned int j = 0; j < int(2*size_W/size_cell); j++)
        {
            cell_isCover[i][j] = 0;
            cell_max_Z[i][j] = -999.0;
            cell_min_Z[i][j] = 999.0;
            cell_not_ground[i][j] = 0;
        }
    }

    //得到原点周围每一个xy处，z的max与min
    for (unsigned int i = 0; i < cloud.points.size(); i++)
    {
        //只对原点周围、高度低于0//原始为z_threshold 的 可能地面点 进行处理
		if (std::isfinite(cloud.points[i].z) && abs(cloud.points[i].x) < size_W &&
            abs(cloud.points[i].y) < size_L && 
            cloud.points[i].z < 0 )
        {
            int cell_i = int(cloud.points[i].y/size_cell) + int(size_L/size_cell); //计算点在栅格xy平面内的具体位置
            int cell_j = int(cloud.points[i].x/size_cell) + int(size_W/size_cell);

            cell_isCover[cell_i][cell_j] = 1; //该位置有 可能地面点
            
            //更新该xy坐标位置的最大z
            if (cell_max_Z[cell_i][cell_j] < cloud.points[i].z)  
                cell_max_Z[cell_i][cell_j] = cloud.points[i].z; 
            
            //更新该xy坐标位置的最小z
            if ( cell_min_Z[cell_i][cell_j] > cloud.points[i].z)  
                cell_min_Z[cell_i][cell_j] = cloud.points[i].z; 
            	
        }
    }

    //核心程序，根据该xy处z的跳变是否太过平缓，判断是否为地面（地面非常平缓）
    for (unsigned int i = 0; i < int(2*size_L/size_cell); i++)
    { 
        for (unsigned int j = 0; j < int(2*size_W/size_cell); j++)
        {
            if (cell_isCover[i][j] == 1 && (cell_max_Z[i][j]-cell_min_Z[i][j]) > ground_remove_threshold_) 
            {
                cell_not_ground[i][j] = 1;
            }
        }
    }

}

void Preprocessor::BuildLegacyNdtCloud(const PointCloudT::Ptr & input, PointCloudT::Ptr & ndt_cloud)
{
    ndt_cloud.reset(new PointCloudT);
    PointCloudT::Ptr obstacles(new PointCloudT), ground(new PointCloudT);
    FilterCloud(input, ndt_cloud, obstacles, ground, false, downSizeFilterNdtGround);
}

void Preprocessor::PublishLegacyNdtCloud(const PointCloudT::Ptr & input)
{
    if (!publish_legacy_ndt_cloud_) return;
    PointCloudT::Ptr ndt_cloud;
    BuildLegacyNdtCloud(input, ndt_cloud);
    TransPubPCL2ROS(ndt_cloud, ros_ndt_points_pub_);
}

void Preprocessor::ProcessCloudStreams(const PointCloudT::Ptr & input, const PointCloudT::Ptr & combined,
                                       const PointCloudT::Ptr & obstacles, const PointCloudT::Ptr & ground)
{
    if (publish_legacy_ndt_cloud_ && parallel_filters_ && use_autoware_scan_ground_filter_) {
        // Only the coarse stream uses the legacy classification scratch grid.
        // Both streams read the input, and each has its own voxel filter and outputs.
        auto fine = std::async(std::launch::async, [this, input, combined, obstacles, ground] {
            ClipCloud(input, combined, obstacles, ground);
        });
        PublishLegacyNdtCloud(input);
        fine.get();
    } else {
        PublishLegacyNdtCloud(input);
        ClipCloud(input, combined, obstacles, ground);
    }
}

void Preprocessor::ClipCloud(const PointCloudT::Ptr in_cloud_ptr, PointCloudT::Ptr out_all_cloud_ptr,
                             PointCloudT::Ptr out_without_ground_cloud_ptr, PointCloudT::Ptr out_ground_cloud_ptr)
{
    FilterCloud(in_cloud_ptr, out_all_cloud_ptr, out_without_ground_cloud_ptr, out_ground_cloud_ptr,
                use_autoware_scan_ground_filter_, downSizeFilterGround, &filter_timings_);
}

void Preprocessor::FilterCloud(const PointCloudT::Ptr in_cloud_ptr, PointCloudT::Ptr out_all_cloud_ptr,
                               PointCloudT::Ptr out_without_ground_cloud_ptr, PointCloudT::Ptr out_ground_cloud_ptr,
                               bool use_scan_classifier, pcl::VoxelGrid<PointT> & ground_filter,
                               FilterTimings * timings)
{
    const auto begin = std::chrono::steady_clock::now();
    out_all_cloud_ptr->points.clear();
    out_without_ground_cloud_ptr->points.clear();
    out_ground_cloud_ptr->points.clear();

    if (!use_scan_classifier) ClassifyLegacyGrid(*in_cloud_ptr);

    std::vector<std::size_t> candidates;
    if (use_scan_classifier) candidates.reserve(in_cloud_ptr->size());

    const int max_cell_i = int(2 * size_L / size_cell);
    const int max_cell_j = int(2 * size_W / size_cell);
    for (std::size_t i = 0; i < in_cloud_ptr->size(); ++i) {
        const auto & point = (*in_cloud_ptr)[i];
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
            std::fabs(point.x) > size_W + size_cell || std::fabs(point.y) > size_L + size_cell) {
            continue;
        }

        const int cell_i = int(point.y / size_cell) + int(size_L / size_cell);
        const int cell_j = int(point.x / size_cell) + int(size_W / size_cell);
        if (cell_i < 0 || cell_i >= max_cell_i || cell_j < 0 || cell_j >= max_cell_j ||
            !(point.z < z_threshold_) ||
            !(std::abs(point.x + lidar2veh_x_) > x_threshold_ ||
              std::abs(point.y + lidar2veh_y_) > y_threshold_) ||
            !(std::sqrt(std::pow(point.x, 2) + std::pow(point.y, 2) + std::pow(point.z, 2)) >
              min_dist_)) {
            continue;
        }

        if (use_scan_classifier) {
            candidates.push_back(i);
        } else if (cell_not_ground[cell_i][cell_j] == 1 || point.z > ground_z_ + ground_beyond_threshold_) {
            out_without_ground_cloud_ptr->points.push_back(point);
        } else {
            out_ground_cloud_ptr->points.push_back(point);
        }
    }

    if (use_scan_classifier && !candidates.empty()) {
        const auto non_ground = lidar_preprocess::classify_scan_ground(
            *in_cloud_ptr, candidates, ground_z_, scan_ground_filter_settings_);
        for (std::size_t i = 0; i < candidates.size(); ++i) {
            auto & output = non_ground[i] ? *out_without_ground_cloud_ptr : *out_ground_cloud_ptr;
            output.points.push_back((*in_cloud_ptr)[candidates[i]]);
        }
    }

    // The two clouds and their filter instances are independent. Join before
    // merging results so classification, radius thresholds and output order stay identical.
    const auto split_end = std::chrono::steady_clock::now();
    if (timings) timings->split_ms = elapsed_ms(begin, split_end);
    auto filter_ground = [out_ground_cloud_ptr, &ground_filter, timings]() {
        const auto ground_begin = std::chrono::steady_clock::now();
        remove_radius_outliers(out_ground_cloud_ptr);
        const auto ground_end = std::chrono::steady_clock::now();
        ground_filter.setInputCloud(out_ground_cloud_ptr);
        ground_filter.filter(*out_ground_cloud_ptr);
        if (timings) {
            timings->ground_ms = elapsed_ms(ground_begin, ground_end);
            timings->voxel_ms = elapsed_ms(ground_end, std::chrono::steady_clock::now());
        }
    };
    std::future<void> ground_job;
    if (parallel_filters_) ground_job = std::async(std::launch::async, filter_ground);
    const auto obstacle_begin = std::chrono::steady_clock::now();
    //6.滤除离散点
    remove_radius_outliers(out_without_ground_cloud_ptr);
    if (timings) timings->obstacle_ms = elapsed_ms(obstacle_begin, std::chrono::steady_clock::now());
    if (parallel_filters_) ground_job.get();
    else filter_ground();
    if (timings) timings->filters_wall_ms = elapsed_ms(split_end, std::chrono::steady_clock::now());

    *out_all_cloud_ptr = *out_without_ground_cloud_ptr + *out_ground_cloud_ptr;
    out_without_ground_cloud_ptr->header = in_cloud_ptr->header;
    out_ground_cloud_ptr->header = in_cloud_ptr->header;
    out_all_cloud_ptr->header = in_cloud_ptr->header;

    // ROS_INFO("preprocess_core.cpp: ClipCloud has Finished! ");
}

void Preprocessor::ReadStaticYaml(string dir)
{
    m_read_dynamic_yaml_ = new ReadYaml(dir);

    //去过近点
    min_dist_ = m_read_dynamic_yaml_->ReturnMinDist();
    
    //去地面
    leaf_size_ = m_read_dynamic_yaml_->ReturnLeftSize();
    ground_voxel_leaf_size_ = m_read_dynamic_yaml_->GroundVoxelLeafSize();
    cell_size_ = m_read_dynamic_yaml_->ReturnCellSize();
    z_threshold_ = m_read_dynamic_yaml_->Returnzthreshold();
    y_threshold_ = m_read_dynamic_yaml_->ReturnYThreshold();
    x_threshold_ = m_read_dynamic_yaml_->ReturnXThreshold();
    lidar2veh_x_ = m_read_dynamic_yaml_->ReturnLidar2Veh_X();
    lidar2veh_y_ = m_read_dynamic_yaml_->ReturnLidar2Veh_Y();
    ground_remove_threshold_ = m_read_dynamic_yaml_->ReturnGroundRemoveThreshold();
    ground_z_ = m_read_dynamic_yaml_->ReturnGroundZ();
    ground_beyond_threshold_ = m_read_dynamic_yaml_->ReturnGroundBeyondThreshold();
    use_autoware_scan_ground_filter_ = m_read_dynamic_yaml_->UseAutowareScanGroundFilter();
    scan_ground_filter_settings_ = m_read_dynamic_yaml_->ScanGroundFilterSettings();
    //收发topics
    middle_lidar_sub_topic_ = m_read_dynamic_yaml_->ReturnMiddleLidarSubTopic();
    front_lidar_sub_topic_ = m_read_dynamic_yaml_->ReturnFrontLidarSubTopic();
    left_lidar_sub_topic_ = m_read_dynamic_yaml_->ReturnLeftLidarSubTopic();
    right_lidar_sub_topic_ = m_read_dynamic_yaml_->ReturnRightLidarSubTopic();

    T_middle2veh = m_read_dynamic_yaml_->ReturnMiddle2Veh();
    T_front2middle_ = m_read_dynamic_yaml_->ReturnFront2Middle();
    T_left2middle_ = m_read_dynamic_yaml_->ReturnLeft2Middle();
    T_right2middle_ = m_read_dynamic_yaml_->ReturnRight2Middle();

    delete m_read_dynamic_yaml_;
}
