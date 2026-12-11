//IMU参与了对全局位姿的优化，是优化的第二步，除此以外就没用过IMU的数据了。

// 备注：因子图中的坐标系都是正常的车辆坐标系，FLU。transformAftMapped系列的坐标系都是lego-loam坐标系，LUF。

// 更新：2024-09-11：针对回环进行了迭代优化，增加2D检测和迭代优化，在launch添加了接口。
// 更新：2024-09-12：2D回环无需进行额外的Z矫正迭代，依靠icp自身就能够进行迭代。注释掉了无关的接口与代码(但勿删)。

#include "lego_loam/utility.h"

#include <cstdint>
#include <map>
#include <set>

// Boost 1.74 list serialization requires this declaration before GTSAM headers.
#include <boost/serialization/library_version_type.hpp>

#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/Values.h>

#include <gtsam/nonlinear/ISAM2.h>

using namespace gtsam;

class mapOptimization
{
private:
    NonlinearFactorGraph gtSAMgraph;
    Values initialEstimate;
    Values optimizedEstimate;
    ISAM2 *isam; // 因子图优化器
    Values isamCurrentEstimate;

    noiseModel::Diagonal::shared_ptr priorNoise;
    noiseModel::Diagonal::shared_ptr odometryNoise;
    noiseModel::Diagonal::shared_ptr constraintNoise;

    ros::NodeHandle nh;
    std::string imuTopic;
    std::string forSlamPointCloudTopic;
    int max_delay;
    double loopTimeThre;
    bool isLoopMode2D;
    // double z_adjustment;// 每次迭代Z的修正值
    // int max_attempt_times;// 最大迭代次数

    double pitchShakeThre1D; // 该值咋来的：通过csv观测。越小，则越能够去除抖动数据对merge的影响，但也会降低merge的频率。
    double pitchDataThre; // 算法估计、IMU测量之间的差值阈值，如果大于此，则说明IMU的数据太差，异常值剔除。
    double coeffP; // 经验值。不能太小，否则会过分依赖IMU，导致IMU的抖动与异常影响算法精度。
    double coeffR;
    double coeffZ; // 根据GPS海拔的置信程度来决定。越信任，越小。


    ros::Publisher pubLaserCloudSurround;
    ros::Publisher pubOdomAftMapped;
    ros::Publisher pubKeyPoses;

    ros::Publisher pubLaserCloudSurroundForSlam;

    ros::Publisher pubHistoryKeyFrames;
    ros::Publisher pubIcpKeyFrames;
    ros::Publisher pubRecentKeyFrames;
    ros::Publisher pubRegisteredCloud;

    ros::Subscriber subLaserCloudCornerLast;
    ros::Subscriber subLaserCloudSurfLast;
    ros::Subscriber subOutlierCloudLast;
    ros::Subscriber subLaserOdometry;
    ros::Subscriber subImu;
    ros::Subscriber subForSlamPointCloud;
    ros::Subscriber subFallbackForSlamPointCloud;

    nav_msgs::Odometry odomAftMapped;
    tf::StampedTransform aftMappedTrans;
    tf::TransformBroadcaster tfBroadcaster;

    vector<pcl::PointCloud<PointType>::Ptr> cornerCloudKeyFrames;  // 原始ros弱角点点云的DS集合累积
    vector<pcl::PointCloud<PointType>::Ptr> surfCloudKeyFrames;    // 原始ros弱面点点云的DS集合累积
    vector<pcl::PointCloud<PointType>::Ptr> outlierCloudKeyFrames; // 原始ros out点的DS集合累积

    vector<pcl::PointCloud<PointType>::Ptr> forSlamCloudKeyFrames; // 原始ros全部点云经过XG预处理（及XG动态点滤除）的集合累积

    deque<pcl::PointCloud<PointType>::Ptr> recentCornerCloudKeyFrames; // 在回环true时：存储50个(or小于50个)最新的、原始的、世界系的、DS的、来自featureAssociation的、弱角点
    deque<pcl::PointCloud<PointType>::Ptr> recentSurfCloudKeyFrames; // 在回环true时：存储50个(or小于50个)最新的、原始的、世界系的、DS的、来自featureAssociation的、弱面点
    deque<pcl::PointCloud<PointType>::Ptr> recentOutlierCloudKeyFrames; // 在回环true时：存储50个(or小于50个)最新的、原始的、世界系的、DS的、来自featureAssociation的、out点
    int latestFrameID;

    vector<int> surroundingExistingKeyPosesID;                               // 在回环false时：存储一些（无数量限制）实时位于车辆周围的、位姿关键帧的ID
    deque<pcl::PointCloud<PointType>::Ptr> surroundingCornerCloudKeyFrames;  // 在回环false时：存储一些（无数量限制）实时位于车辆周围的、世界系的、原始的、DS的、来自featureAssociation的、弱角点
    deque<pcl::PointCloud<PointType>::Ptr> surroundingSurfCloudKeyFrames;    // 在回环false时：存储一些（无数量限制）实时位于车辆周围的、世界系的、原始的、DS的、来自featureAssociation的、弱面点
    deque<pcl::PointCloud<PointType>::Ptr> surroundingOutlierCloudKeyFrames; // 在回环false时：存储一些（无数量限制）实时位于车辆周围的、世界系的、原始的、DS的、来自featureAssociation的、out点

    PointType previousRobotPosPoint; // 使用完成 [2阶段-LM+IMU优化] 的上帧位置点
    PointType currentRobotPosPoint;  // 使用完成 [2阶段-LM+IMU优化] 的本帧位置点

    pcl::PointCloud<PointType>::Ptr cloudKeyPoses3D;     // 所有关键帧三自由度位置集合 (x,y,z表示位置,i表示位姿点在集合中的索引)（这是经过因子图优化后的位置），可以理解为路径点
    pcl::PointCloud<PointType>::Ptr cloudKeyPoses2D;     // 所有关键帧二自由度位置集合 (x,y,z=0表示位置,i表示位姿点在集合中的索引)（这是经过因子图优化后的位置），可以理解为路径点
    pcl::PointCloud<PointTypePose>::Ptr cloudKeyPoses6D; // 关键帧六自由度位姿集合 (x,y,z表示位置,i表示索引,rpy表示姿态,time记录里程计时间)（这是经过因子图优化后的位置），可以理解为路径点

    pcl::PointCloud<PointType>::Ptr surroundingKeyPoses;   // 回环为false时：从cloudKeyPoses3D中提取的、在车辆周围的pose关键帧
    pcl::PointCloud<PointType>::Ptr surroundingKeyPosesDS; // 回环为false时：从cloudKeyPoses3D中提取的、在车辆周围的pose关键帧的DS

    pcl::PointCloud<PointType>::Ptr laserCloudCornerLast;   // 通过ros接收到的、原始的、激光雷达系的、弱角点点云
    pcl::PointCloud<PointType>::Ptr laserCloudSurfLast;     // 通过ros接收到的、原始的、激光雷达系的、弱面点点云
    pcl::PointCloud<PointType>::Ptr laserCloudCornerLastDS; // 通过ros接收到的、原始的、激光雷达系的、弱角点点云DS
    pcl::PointCloud<PointType>::Ptr laserCloudSurfLastDS;   // 通过ros接收到的、原始的、激光雷达系的、弱面点点云DS

    pcl::PointCloud<PointType>::Ptr laserCloudOutlierLast;   // 通过ros接收到的out点点云
    pcl::PointCloud<PointType>::Ptr laserCloudOutlierLastDS; // 通过ros接收到的out点点云DS

    pcl::PointCloud<PointType>::Ptr laserCloudSurfTotalLast;   // 通过ros接收到的、世界系的、原始的、弱面+out点点云DS
    pcl::PointCloud<PointType>::Ptr laserCloudSurfTotalLastDS; //通过ros接收到的、世界系的、原始的、弱面+out点点云DS²

    pcl::PointCloud<PointType>::Ptr laserCloudOri; // 在[步骤4特征点优化中]表现良好的[弱角点+弱面点]
    pcl::PointCloud<PointType>::Ptr coeffSel;      // 在[步骤4特征点优化中]表现良好的[弱角点+弱面点]的参数

    pcl::PointCloud<PointType>::Ptr laserCloudCornerFromMap;   // 所提取到的、关键帧Pose对应的、世界系的、弱角点 拼接得到的点云地图  (每轮进行清空)
    pcl::PointCloud<PointType>::Ptr laserCloudSurfFromMap;     // 所提取到的、关键帧Pose对应的、世界系的、弱面点+out点 拼接得到点云地图  (每轮进行清空)
    pcl::PointCloud<PointType>::Ptr laserCloudCornerFromMapDS; // 所提取到的、关键帧Pose对应的、世界系的、弱角点 拼接得到的点云地图  (每轮进行清空)的DS
    pcl::PointCloud<PointType>::Ptr laserCloudSurfFromMapDS;    // 所提取到的、关键帧Pose对应的、世界系的、弱面点+out点 拼接得到点云地图  (每轮进行清空)的DS

    pcl::KdTreeFLANN<PointType>::Ptr kdtreeCornerFromMap;
    pcl::KdTreeFLANN<PointType>::Ptr kdtreeSurfFromMap;

    pcl::KdTreeFLANN<PointType>::Ptr kdtreeSurroundingKeyPoses; // 所有关键帧位置点集合的KD树
    pcl::KdTreeFLANN<PointType>::Ptr kdtreeHistoryKeyPoses;

    pcl::PointCloud<PointType>::Ptr nearHistorySurfKeyFrameCloud;     // 回环检测：回环逻辑成立的条件下，[和当前位置比较近的 1个 很早之前的 老旧的 轨迹点] 的前后总计50个点的总转坐标系+拼接的结果，即 [回环中，过去时刻附近的一坨点云集合]，即map
    pcl::PointCloud<PointType>::Ptr nearHistorySurfKeyFrameCloudDS;   // 回环检测：回环逻辑成立的条件下，[和当前位置比较近的 1个 很早之前的 老旧的 轨迹点] 的前后总计50个点的总转坐标系+拼接的结果，即 [回环中，过去时刻附近的一坨点云集合]DS，即map

    pcl::PointCloud<PointType>::Ptr latestCornerKeyFrameCloud; // 回环检测：最新一帧的原始弱角点转换坐标系后的拼接叠加
    pcl::PointCloud<PointType>::Ptr latestSurfKeyFrameCloud;   // 回环检测：最新一帧的原始弱面点+角点转换坐标系后的拼接叠加，即scan
    pcl::PointCloud<PointType>::Ptr latestSurfKeyFrameCloudDS; // 回环检测：最新一帧的原始弱面点+角点转换坐标系后的拼接叠加DS，即scan

    pcl::KdTreeFLANN<PointType>::Ptr kdtreeGlobalMap;
    pcl::PointCloud<PointType>::Ptr globalMapKeyPoses;
    pcl::PointCloud<PointType>::Ptr globalMapKeyPosesDS;
    pcl::PointCloud<PointType>::Ptr globalMapKeyFrames;
    pcl::PointCloud<PointType>::Ptr globalMapKeyFramesDS;

    std::vector<int> pointSearchInd;
    std::vector<float> pointSearchSqDis;

    pcl::VoxelGrid<PointType> downSizeFilterCorner;
    pcl::VoxelGrid<PointType> downSizeFilterSurf;
    pcl::VoxelGrid<PointType> downSizeFilterOutlier;
    pcl::VoxelGrid<PointType> downSizeFilterHistoryKeyFrames;    // for histor key frames of loop closure
    pcl::VoxelGrid<PointType> downSizeFilterSurroundingKeyPoses; // for surrounding key poses of scan-to-map optimization
    pcl::VoxelGrid<PointType> downSizeFilterGlobalMapKeyPoses;   // for global map visualization
    pcl::VoxelGrid<PointType> downSizeFilterGlobalMapKeyFrames;  // for global map visualization

    std_msgs::Header cloudHeader;
    builtin_interfaces::msg::Time lastProcessedScanStamp;

    double timeLaserCloudCornerLast;
    double timeLaserCloudSurfLast;
    double timeLaserOdometry;
    double timeLaserCloudOutlierLast;
    double timeLastGloalMapPublish;

    bool newLaserCloudCornerLast;
    bool newLaserCloudSurfLast;
    bool newLaserOdometry;
    bool newLaserCloudOutlierLast;

    struct MapScan
    {
        pcl::PointCloud<PointType>::Ptr cloud;
        bool primary;
    };
    // Both cloud producers round sensor timestamps to microseconds through PCL.
    static constexpr std::uint64_t mapScanBufferUs = 1000000;
    std::map<std::uint64_t, MapScan> recentMapScans;
    std::map<std::uint64_t, std::size_t> pendingMapKeyFrames;
    int primaryMapScanCount = 0;
    int fallbackMapScanCount = 0;
    pcl::PointCloud<PointType>::Ptr globalMapSaveFramesForSlam; // 全局原始点云经过XG预处理（及XG动态点滤除）容器

    float transformLast[6];       // 上帧、完成 [3阶段-LM+IMU+因子图优化] 的、全局位姿（是最终的优化结果：精估计 全局位置）；特殊：在第一次运行程序时也作为一个中间变量存储第一帧的“调整好、需要送去优化的、全局位姿”
    float transformSum[6];        // 本帧、原生、全局位姿，laserOdometry节点的粗估计数据PYR+XYZ
    float transformIncre[6];      // 两帧间、全局位姿的增量
    float transformTobeMapped[6]; //  ①本帧、调整后、需要送去优化的、全局位姿（在每一帧的第一个函数执行完）；    ②将LM优化得到的增量加到①上得到的[1阶段-LM]优化位姿（在LM优化的第三步） ；    ③拿IMU对②进行进一步的矫正，得到[2阶段-LM+IMU]优化后、本帧、全局位姿；    ④拿因子图优化对③进行进一步优化，得到 [3阶段-LM+IMU+因子图] 优化后、本帧、全局位姿（是 精估计 全局位姿）（且该位姿会在下一帧作为“上一帧、最终优化的、全局位姿”参与程序刚开始的执行）。
    float transformBefMapped[6];  // 上帧、原生、全局位姿，laserOdometry节点的粗估计数据PYR+XYZ，是 transformSum 的上帧保存。
    float transformAftMapped[6];  // ①本帧、完成 [2阶段-LM+IMU优化] 的、全局位姿（在transformUpdata实现）  ；②本帧、完成 [3阶段-LM+IMU+因子图优化] 的、全局位姿（是最终的优化结果：精估计 全局位置）

    int imuPointerFront; // 与里程计时间对准的IMU数据索引
    int imuPointerLast;  // 最新的IMU数据索引

    double imuTime[imuQueLength];
    float imuRoll[imuQueLength];
    float imuPitch[imuQueLength];
    float imuAlti[imuQueLength];
    float imuMeanPitch[imuQueLength];

    std::mutex mtx;

    double timeLastProcessing; // 上一次进行全局位姿优化的时间

    PointType pointOri, pointSel, pointProj, coeff;

    cv::Mat matA0; // 存放距离平面点最近的五个点(5×3矩阵)
    cv::Mat matB0;
    cv::Mat matX0;

    cv::Mat matA1;
    cv::Mat matD1;
    cv::Mat matV1;

    bool isDegenerate;
    cv::Mat matP;

    int laserCloudCornerFromMapDSNum; // 所提取到的、关键帧Pose对应的、弱面点+out点 拼接得到点云地图  (每轮进行清空)的DS的数量
    int laserCloudSurfFromMapDSNum;   // 所提取到的、关键帧Pose对应的、弱角点 拼接得到点云地图  (每轮进行清空)的DS的数量
    int laserCloudCornerLastDSNum;    // 通过ros接收到的弱角点点云 DS后的点数量
    int laserCloudSurfLastDSNum;      // 通过ros接收到的弱面点点云 DS后的点数量
    int laserCloudOutlierLastDSNum;   // 通过ros接收到的out点点云 DS后的点数量
    int laserCloudSurfTotalLastDSNum;

    int closestHistoryFrameID;   // 回环检测：回环逻辑成立的条件下，和当前位置比较近的 1个 很早之前的 老旧的 轨迹点ID
    int latestFrameIDLoopCloure; // 回环检测：回环逻辑成立的条件下，最新的一帧轨迹点姿态信息（cloudKeyPoses3D关键帧姿态信息）的ID
    std::set<int> loopClosedSourceKeyFrames;

    bool aLoopIsClosed;

    float cRoll, sRoll, cPitch, sPitch, cYaw, sYaw, tX, tY, tZ;             // 将 transformTobeMapped的：①本帧、调整后、需要送去优化的、全局位姿 进行sincos化
    float ctRoll, stRoll, ctPitch, stPitch, ctYaw, stYaw, tInX, tInY, tInZ; // 用来记录变换的三角函数值

public:
    // 【构造函数】：
    mapOptimization() : nh("~")
    {
        // 1.设置与提取参数
        ISAM2Params parameters;
        // 因子图中每次变化超过该阈值时，ISAM2 优化器将重新线性化非线性因子。
        parameters.relinearizeThreshold = 0.01;
        // relinearizeSkip 设置为 1，表示每个因子添加到图中后都进行重新线性化。
        parameters.relinearizeSkip = 1;
        isam = new ISAM2(parameters);

        imuTopic = nh.param<std::string>("imu_topic", "/imu");
        forSlamPointCloudTopic = nh.param<std::string>("forSlamPointCloudTopic", "/all_lidars_preprocessed_ros");
        nh.param("max_delay", max_delay, 100);
        nh.param("loopTimeThre", loopTimeThre, 60.0);
        nh.param("isLoopMode2D", isLoopMode2D, false);
        // nh.param("z_adjustment", z_adjustment, -1.0);
        // nh.param("max_attempt_times", max_attempt_times, 10);
        nh.param("pitchShakeThre1D", pitchShakeThre1D, 0.10);
        nh.param("pitchDataThre", pitchDataThre, 2.50);
        nh.param("coeffP", coeffP, 0.500);
        nh.param("coeffR", coeffR, 0.980);
        nh.param("coeffZ", coeffZ, 1.000);
        double globalMapLeafSize = 0.2;
        nh.param("global_map_leaf_size", globalMapLeafSize, 0.2);
        if (!std::isfinite(globalMapLeafSize) || globalMapLeafSize <= 0.0) {
            ROS_WARN("global_map_leaf_size must be positive and finite; using 0.2 m");
            globalMapLeafSize = 0.2;
        }


        // 2.订阅话题
        subLaserCloudCornerLast = nh.subscribe<sensor_msgs::PointCloud2>("/laser_cloud_corner_last", 2, &mapOptimization::laserCloudCornerLastHandler, this);
        subLaserCloudSurfLast = nh.subscribe<sensor_msgs::PointCloud2>("/laser_cloud_surf_last", 2, &mapOptimization::laserCloudSurfLastHandler, this);
        subOutlierCloudLast = nh.subscribe<sensor_msgs::PointCloud2>("/outlier_cloud_last", 2, &mapOptimization::laserCloudOutlierLastHandler, this);
        subLaserOdometry = nh.subscribe<nav_msgs::Odometry>("/laser_to_init", 5, &mapOptimization::laserOdometryHandler, this);

        subImu = nh.subscribe<sensor_msgs::Imu>(imuTopic, 50, &mapOptimization::imuHandler, this);
        subForSlamPointCloud = nh.subscribe<sensor_msgs::PointCloud2>(
            forSlamPointCloudTopic, 4, &mapOptimization::primaryMapScanHandler, this);
        const auto fallbackMapCloudTopic = nh.param<std::string>("fallbackForSlamPointCloudTopic", "");
        if (!fallbackMapCloudTopic.empty() && fallbackMapCloudTopic != forSlamPointCloudTopic)
        {
            subFallbackForSlamPointCloud = nh.subscribe<sensor_msgs::PointCloud2>(
                fallbackMapCloudTopic, 4, &mapOptimization::fallbackMapScanHandler, this);
        }


        // 3.发布话题
        pubKeyPoses = nh.advertise<sensor_msgs::PointCloud2>("/key_pose_origin", 2); // 发布cloudKeyPoses3D，这包含了位置信息，但是是点云格式，方便在rviz显示路径点
        pubLaserCloudSurround = nh.advertise<sensor_msgs::PointCloud2>("/laser_cloud_surround_origin", 2); // lego-loam: /laser_cloud_surround，等价于  原始输入点的建图
        pubLaserCloudSurroundForSlam = nh.advertise<sensor_msgs::PointCloud2>("/laser_cloud_surround", 2); // 是预处理后的点云的建图 ---ljx mortify
        pubOdomAftMapped = nh.advertise<nav_msgs::Odometry>("/aft_mapped_to_init", 5); // nav_msgs::Odometry类型的位姿信息，包含了粗估计、精估计的6D位姿

        pubHistoryKeyFrames = nh.advertise<sensor_msgs::PointCloud2>("/history_cloud", 2); // 下面是一些不太重要的中间量，可以可视化看看
        pubIcpKeyFrames = nh.advertise<sensor_msgs::PointCloud2>("/corrected_cloud", 2);
        pubRecentKeyFrames = nh.advertise<sensor_msgs::PointCloud2>("/recent_cloud", 2);
        pubRegisteredCloud = nh.advertise<sensor_msgs::PointCloud2>("/registered_cloud", 2);


        // 4.设置降采样参数
        downSizeFilterCorner.setLeafSize(0.2, 0.2, 0.2);
        downSizeFilterSurf.setLeafSize(0.4, 0.4, 0.4);
        downSizeFilterOutlier.setLeafSize(0.4, 0.4, 0.4);

        downSizeFilterHistoryKeyFrames.setLeafSize(0.4, 0.4, 0.4);    // for histor key frames of loop closure
        downSizeFilterSurroundingKeyPoses.setLeafSize(1.0, 1.0, 1.0); // for surrounding key poses of scan-to-map optimization

        downSizeFilterGlobalMapKeyPoses.setLeafSize(1.0, 1.0, 1.0);  // for global map visualization
        downSizeFilterGlobalMapKeyFrames.setLeafSize(globalMapLeafSize, globalMapLeafSize, globalMapLeafSize); // 发布的全局地图及保存的PCD的降采样

        odomAftMapped.header.frame_id = "vmap"; // 后端优化位姿位于全局地图坐标系
        odomAftMapped.child_frame_id = "vveh";   // 原为aft_mapped

        aftMappedTrans.frame_id_ = "vmap";      // 后端优化位姿位于全局地图坐标系
        aftMappedTrans.child_frame_id_ = "vveh"; // 原为aft_mapped

        // 5.分配内存
        allocateMemory();
    }

    void allocateMemory()
    {
        cloudKeyPoses3D.reset(new pcl::PointCloud<PointType>());
        cloudKeyPoses2D.reset(new pcl::PointCloud<PointType>());
        cloudKeyPoses6D.reset(new pcl::PointCloud<PointTypePose>());

        kdtreeSurroundingKeyPoses.reset(new pcl::KdTreeFLANN<PointType>());
        kdtreeHistoryKeyPoses.reset(new pcl::KdTreeFLANN<PointType>());

        surroundingKeyPoses.reset(new pcl::PointCloud<PointType>());
        surroundingKeyPosesDS.reset(new pcl::PointCloud<PointType>());

        laserCloudCornerLast.reset(new pcl::PointCloud<PointType>());      // corner feature set from odoOptimization
        laserCloudSurfLast.reset(new pcl::PointCloud<PointType>());        // surf feature set from odoOptimization
        laserCloudCornerLastDS.reset(new pcl::PointCloud<PointType>());    // downsampled corner featuer set from odoOptimization
        laserCloudSurfLastDS.reset(new pcl::PointCloud<PointType>());      // downsampled surf featuer set from odoOptimization
        laserCloudOutlierLast.reset(new pcl::PointCloud<PointType>());     // corner feature set from odoOptimization
        laserCloudOutlierLastDS.reset(new pcl::PointCloud<PointType>());   // downsampled corner feature set from odoOptimization
        laserCloudSurfTotalLast.reset(new pcl::PointCloud<PointType>());   // surf feature set from odoOptimization
        laserCloudSurfTotalLastDS.reset(new pcl::PointCloud<PointType>()); // downsampled surf featuer set from odoOptimization

        laserCloudOri.reset(new pcl::PointCloud<PointType>());
        coeffSel.reset(new pcl::PointCloud<PointType>());

        laserCloudCornerFromMap.reset(new pcl::PointCloud<PointType>());
        laserCloudSurfFromMap.reset(new pcl::PointCloud<PointType>());
        laserCloudCornerFromMapDS.reset(new pcl::PointCloud<PointType>());
        laserCloudSurfFromMapDS.reset(new pcl::PointCloud<PointType>());

        kdtreeCornerFromMap.reset(new pcl::KdTreeFLANN<PointType>());
        kdtreeSurfFromMap.reset(new pcl::KdTreeFLANN<PointType>());

        globalMapSaveFramesForSlam.reset(new pcl::PointCloud<PointType>()); // ljx

        nearHistorySurfKeyFrameCloud.reset(new pcl::PointCloud<PointType>());
        nearHistorySurfKeyFrameCloudDS.reset(new pcl::PointCloud<PointType>());

        latestCornerKeyFrameCloud.reset(new pcl::PointCloud<PointType>());
        latestSurfKeyFrameCloud.reset(new pcl::PointCloud<PointType>());
        latestSurfKeyFrameCloudDS.reset(new pcl::PointCloud<PointType>());

        kdtreeGlobalMap.reset(new pcl::KdTreeFLANN<PointType>());
        globalMapKeyPoses.reset(new pcl::PointCloud<PointType>());
        globalMapKeyPosesDS.reset(new pcl::PointCloud<PointType>());
        globalMapKeyFrames.reset(new pcl::PointCloud<PointType>());
        globalMapKeyFramesDS.reset(new pcl::PointCloud<PointType>());

        timeLaserCloudCornerLast = 0;
        timeLaserCloudSurfLast = 0;
        timeLaserOdometry = 0;
        timeLaserCloudOutlierLast = 0;
        timeLastGloalMapPublish = 0;

        timeLastProcessing = -1;

        newLaserCloudCornerLast = false;
        newLaserCloudSurfLast = false;

        newLaserOdometry = false;
        newLaserCloudOutlierLast = false;

        for (int i = 0; i < 6; ++i)
        {
            transformLast[i] = 0;
            transformSum[i] = 0;
            transformIncre[i] = 0;
            transformTobeMapped[i] = 0;
            transformBefMapped[i] = 0;
            transformAftMapped[i] = 0;
        }

        imuPointerFront = 0;
        imuPointerLast = -1;

        for (int i = 0; i < imuQueLength; ++i)
        {
            imuTime[i] = 0;
            imuRoll[i] = 0;
            imuPitch[i] = 0;
            imuAlti[i] = 0;
            imuMeanPitch[i] = 0;
        }

        gtsam::Vector Vector6(6);
        Vector6 << 1e-6, 1e-6, 1e-6, 1e-8, 1e-8, 1e-6;
        priorNoise = noiseModel::Diagonal::Variances(Vector6);
        odometryNoise = noiseModel::Diagonal::Variances(Vector6);

        matA0 = cv::Mat(5, 3, CV_32F, cv::Scalar::all(0));
        matB0 = cv::Mat(5, 1, CV_32F, cv::Scalar::all(-1));
        matX0 = cv::Mat(3, 1, CV_32F, cv::Scalar::all(0));

        matA1 = cv::Mat(3, 3, CV_32F, cv::Scalar::all(0));
        matD1 = cv::Mat(1, 3, CV_32F, cv::Scalar::all(0));
        matV1 = cv::Mat(3, 3, CV_32F, cv::Scalar::all(0));

        isDegenerate = false;
        matP = cv::Mat(6, 6, CV_32F, cv::Scalar::all(0));

        laserCloudCornerFromMapDSNum = 0;
        laserCloudSurfFromMapDSNum = 0;
        laserCloudCornerLastDSNum = 0;
        laserCloudSurfLastDSNum = 0;
        laserCloudOutlierLastDSNum = 0;
        laserCloudSurfTotalLastDSNum = 0;

        aLoopIsClosed = false;

        latestFrameID = 0;
    }

    // 【回调函数】：

    // 5个回调函数，分别是cornor特征点、surface特征点、outlier非聚类点（转发）、粗估计的laser_odom、imu
    void laserCloudCornerLastHandler(const sensor_msgs::PointCloud2ConstPtr &msg)
    {
        cloudHeader = msg->header;

        timeLaserCloudCornerLast = ros::Time(cloudHeader.stamp).toSec();
        laserCloudCornerLast->clear();
        pcl::fromROSMsg(*msg, *laserCloudCornerLast);
        newLaserCloudCornerLast = true;
    }

    void laserCloudSurfLastHandler(const sensor_msgs::PointCloud2ConstPtr &msg)
    {
        timeLaserCloudSurfLast = ros::Time(msg->header.stamp).toSec();
        laserCloudSurfLast->clear();
        pcl::fromROSMsg(*msg, *laserCloudSurfLast);
        newLaserCloudSurfLast = true;
    }

    void laserCloudOutlierLastHandler(const sensor_msgs::PointCloud2ConstPtr &msg)
    {
        timeLaserCloudOutlierLast = ros::Time(msg->header.stamp).toSec();
        laserCloudOutlierLast->clear();
        pcl::fromROSMsg(*msg, *laserCloudOutlierLast);
        newLaserCloudOutlierLast = true;
    }

    void laserOdometryHandler(const nav_msgs::Odometry::ConstPtr &laserOdometry)
    {
        timeLaserOdometry = ros::Time(laserOdometry->header.stamp).toSec();
        double roll, pitch, yaw;
        geometry_msgs::Quaternion geoQuat = laserOdometry->pose.pose.orientation;
        tf::Matrix3x3(tf::Quaternion(geoQuat.z, -geoQuat.x, -geoQuat.y, geoQuat.w)).getRPY(roll, pitch, yaw);
        transformSum[0] = -pitch;
        transformSum[1] = -yaw;
        transformSum[2] = roll;
        transformSum[3] = laserOdometry->pose.pose.position.x;
        transformSum[4] = laserOdometry->pose.pose.position.y;
        transformSum[5] = laserOdometry->pose.pose.position.z;
        newLaserOdometry = true;
    }

    void imuHandler(const sensor_msgs::Imu::ConstPtr &imuIn)
    {
        double roll, pitch, yaw;
        tf::Quaternion orientation;
        tf::quaternionMsgToTF(imuIn->orientation, orientation);
        tf::Matrix3x3(orientation).getRPY(roll, pitch, yaw); // 没用yaw
        imuPointerLast = (imuPointerLast + 1) % imuQueLength;
        imuTime[imuPointerLast] = ros::Time(imuIn->header.stamp).toSec();
        imuRoll[imuPointerLast] = roll;
        imuPitch[imuPointerLast] = pitch;
        imuAlti[imuPointerLast] = imuIn->angular_velocity_covariance[0]; // XG自定义
        imuMeanPitch[imuPointerLast] = imuIn->angular_velocity_covariance[5]; // XG自定义
    }

    void primaryMapScanHandler(const sensor_msgs::PointCloud2ConstPtr &msg)
    {
        laserCloudForSlamHandler(msg, true);
    }

    void fallbackMapScanHandler(const sensor_msgs::PointCloud2ConstPtr &msg)
    {
        laserCloudForSlamHandler(msg, false);
    }

    void laserCloudForSlamHandler(const sensor_msgs::PointCloud2ConstPtr &msg, bool primary)
    {
        int &scanCount = primary ? primaryMapScanCount : fallbackMapScanCount;
        if (scanCount <= max_delay)
        {
            ++scanCount;
            return;
        }
        const auto stamp = pcl_conversions::toPCL(msg->header.stamp);
        const auto existing = recentMapScans.find(stamp);
        if (stamp == 0 || (existing != recentMapScans.end() && existing->second.primary))
            return;

        pcl::PointCloud<PointType>::Ptr cloud(new pcl::PointCloud<PointType>());
        pcl::fromROSMsg(*msg, *cloud);
        if (cloud->empty())
            return;
        for (auto &point : cloud->points)
        {
            const float x = point.x;
            point.x = point.y;
            point.y = point.z;
            point.z = x;
        }

        recentMapScans[stamp] = MapScan{cloud, primary};
        const auto newestStamp = recentMapScans.rbegin()->first;
        if (newestStamp > mapScanBufferUs)
            recentMapScans.erase(recentMapScans.begin(), recentMapScans.lower_bound(newestStamp - mapScanBufferUs));

        // The cloud and lidar odometry arrive through different processing paths.
        const auto pending = pendingMapKeyFrames.find(stamp);
        if (pending != pendingMapKeyFrames.end())
        {
            std::lock_guard<std::mutex> lock(mtx);
            forSlamCloudKeyFrames[pending->second] = cloud;
            if (primary)
                pendingMapKeyFrames.erase(pending);
        }
    }

    // 【核心函数】：

    // 【A】main函数中的子线程1，用于回环检测
    void loopClosureThread()
    {
        // 不开启回环检测则不执行后续内容
        if (loopClosureEnableFlag == false)
            return;

        ros::Rate rate(1); // 回环频率：1Hz
        while (ros::ok())
        {
            rate.sleep();
            performLoopClosure();
        }
    }

    // 【A】是loopClosureThread中部分内容的封装，是回环检测的主功能函数
    void performLoopClosure()
    {
        if (!detectLoopClosure())
            return;

        // ICP 设置
        // pcl::IterativeClosestPoint 是 Point Cloud Library (PCL) 中的一个算法，用于点云之间的配准。
        // 该算法通过迭代的方式寻找两个点云之间的最佳转换关系，使得一个点云能够最佳地匹配到另一个点云上。
        pcl::IterativeClosestPoint<PointType, PointType> icp;
        pcl::PointCloud<PointType>::Ptr unused_result(new pcl::PointCloud<PointType>());

        icp.setMaxCorrespondenceDistance(100); // 设置最大距离阈值
        icp.setMaximumIterations(100);         // 设置最大迭代次数
        icp.setTransformationEpsilon(1e-6);    // 设置了变换的容差, 当配准中计算得到的变换矩阵的元素值小于这个容差，收敛。
        icp.setEuclideanFitnessEpsilon(1e-6);  // 设置了欧几里得适应度的容差, 是衡量点云配准质量的指标，当适应度的值小于这个容差，OK
        icp.setRANSACIterations(0);            // RANSAC是用于鲁棒估计的算法, 0: 不使用RANSAC算法，不对输入的点云数据进行任何鲁棒性处理。

        icp.setInputTarget(nearHistorySurfKeyFrameCloudDS); // 目标点云：曾经的点云

        float extraTransAdjustZ = 0.0;

        // if (isLoopMode2D) // 如果选择2D回环
        // {
        //     pcl::PointCloud<PointType>::Ptr adjustedCloud(new pcl::PointCloud<PointType>());
        //     pcl::copyPointCloud(*latestSurfKeyFrameCloud, *adjustedCloud);
        //     for (int attempt=0; attempt<max_attempt_times;++attempt)
        //     {
        //         double start_time = ros::Time::now().toSec();
        //         if (attempt !=0) // 第一次不做修正
        //             for (auto& point : *adjustedCloud)
        //                 point.y += z_adjustment;  // 注意当前帧输入后做了坐标变换
        //         icp.setInputSource(adjustedCloud);        // 搜索源点云：现在的点云
        //         icp.align(*unused_result);                          // 执行点云配准, unused_result接收配准的结果
        //         if (icp.hasConverged() == true && icp.getFitnessScore() <= historyKeyframeFitnessScore) // 成功
        //         {
        //             extraTransAdjustZ = z_adjustment * attempt;
        //             std::cout << "\033[32m   The LoopDetect succeeds with "
        //                                 <<"Z adjustment: [" << z_adjustment*attempt <<"] m. "
        //                                 <<"FitnessScore: [" <<icp.getFitnessScore()<<"] (Smaller is Better). "
        //                                 <<"\033[0m   " << 
        //             std::endl;
        //             break;
        //         }
        //         std::cout << "\033[33m   "
        //                            <<"Loop ICP has tried [" << attempt+1 << "] times with "
        //                            <<"Z adjustment: [" << z_adjustment*attempt <<"] m. "
        //                         //    <<"Time: ["<<ros::Time::now().toSec()-start_time<<"] s. "
        //                            <<"hasConverged: [" <<icp.hasConverged()<<"] . "
        //                            <<"FitnessScore: [" <<icp.getFitnessScore()<<"] (Smaller is Better). "
        //                            <<"\033[0m   " << 
        //         std::endl;
        //         // 可以在rviz中观测到迭代的过程
        //          if (pubIcpKeyFrames.getNumSubscribers() != 0)
        //          {
        //             sensor_msgs::PointCloud2 cloudMsgTemp;
        //             pcl::toROSMsg(*adjustedCloud, cloudMsgTemp);
        //             cloudMsgTemp.header.stamp = cloudHeader.stamp;
        //             cloudMsgTemp.header.frame_id = "vlidar_init"; // 原为/camera_init
        //             pubIcpKeyFrames.publish(cloudMsgTemp);
        //          }
        //         if (attempt == max_attempt_times-1)
        //         {
        //             std::cout << "\033[31m   The LoopDetect Finally FAILED!  \033[0m" << std::endl;
        //             return;
        //         }
        //     }
        //     std::cout << "\033[32m   The LoopDetect succeeds. ExtraAdjustZ = ["<<extraTransAdjustZ<<"] \033[0m" << std::endl;
        // }


        // else // 默认执行，源码。
        // {
        icp.setInputSource(latestSurfKeyFrameCloud);        // 搜索源点云：现在的点云
        icp.align(*unused_result);                          // 执行点云配准, unused_result接收配准的结果
        
        // ljx关于得分的理解：利用最后一次迭代的矩阵，将src点云进行trans，将对src_trans的每个点，找其在target点中最近点，得到二者距离
        // 最后计算平均每个点的这个src_trans-TO-target距离。将这个平均距离作为得分。
        if (icp.hasConverged() == false || icp.getFitnessScore() > historyKeyframeFitnessScore)
        {
            ROS_WARN_THROTTLE(5.0,
                "Loop closure rejected: source=%d target=%d fitness=%.6f converged=%d",
                latestFrameIDLoopCloure, closestHistoryFrameID,
                icp.getFitnessScore(), static_cast<int>(icp.hasConverged()));
            std::cout << "\033[31m   The LoopDetect FAILED!  \033[0m" 
                                <<"FitnessScore: [" <<icp.getFitnessScore()<<"] (Smaller is Better). "
                                <<"\033[0m   " << 
            std::endl;
            return;
        }
            std::cout << "\033[32m   The LoopDetect succeeds with "
                                <<"FitnessScore: [" <<icp.getFitnessScore()<<"] (Smaller is Better). "
                                <<"\033[0m   " << 
            std::endl;
        // }



        // 得到平移和旋转的角度
        float x, y, z, roll, pitch, yaw;
        Eigen::Affine3f correctionCameraFrame;
        correctionCameraFrame = icp.getFinalTransformation(); // get transformation in camera frame (because points are in camera frame)
        pcl::getTranslationAndEulerAngles(correctionCameraFrame, x, y, z, roll, pitch, yaw);

        y += extraTransAdjustZ; // ljx: 因为lego-loam的y是冲天的。

        if (pubIcpKeyFrames.getNumSubscribers() != 0)
        {
            correctionCameraFrame = pcl::getTransformation(x, y, z, roll, pitch, yaw); // ljx改进
            pcl::PointCloud<PointType>::Ptr closed_cloud(new pcl::PointCloud<PointType>());
            // pcl::transformPointCloud(*latestSurfKeyFrameCloud, *closed_cloud, icp.getFinalTransformation());
            pcl::transformPointCloud(*latestSurfKeyFrameCloud, *closed_cloud, correctionCameraFrame);
            sensor_msgs::PointCloud2 cloudMsgTemp;
            pcl::toROSMsg(*closed_cloud, cloudMsgTemp);
            cloudMsgTemp.header.stamp = cloudHeader.stamp;
            cloudMsgTemp.header.frame_id = "vlidar_init"; // 原为/camera_init
            pubIcpKeyFrames.publish(cloudMsgTemp);
        }

        Eigen::Affine3f correctionLidarFrame = pcl::getTransformation(z, x, y, yaw, roll, pitch);

        std::lock_guard<std::mutex> lock(mtx);
        // transform from world origin to wrong pose
        Eigen::Affine3f tWrong = pclPointToAffine3fCameraToLidar(cloudKeyPoses6D->points[latestFrameIDLoopCloure]);
        // transform from world origin to corrected pose
        Eigen::Affine3f tCorrect = correctionLidarFrame * tWrong; // pre-multiplying -> successive rotation about a fixed frame

        pcl::getTranslationAndEulerAngles(tCorrect, x, y, z, roll, pitch, yaw);
        gtsam::Pose3 poseFrom = Pose3(Rot3::RzRyRx(roll, pitch, yaw), Point3(x, y, z));
        gtsam::Pose3 poseTo = pclPointTogtsamPose3(cloudKeyPoses6D->points[closestHistoryFrameID]);

        gtsam::Vector Vector6(6);
        float noiseScore = icp.getFitnessScore();
        Vector6 << noiseScore, noiseScore, noiseScore, noiseScore, noiseScore, noiseScore;
        constraintNoise = noiseModel::Diagonal::Variances(Vector6);
        /*
            add constraints
            */
        // 重新添加因子图
        gtSAMgraph.add(BetweenFactor<Pose3>(latestFrameIDLoopCloure, closestHistoryFrameID, poseFrom.between(poseTo), constraintNoise));
        isam->update(gtSAMgraph);
        isam->update();
        gtSAMgraph.resize(0);
        loopClosedSourceKeyFrames.insert(latestFrameIDLoopCloure);
        // 因子图优化结束，其结果在 主线程 第5、6步骤中执行

        aLoopIsClosed = true;
        ROS_INFO("Loop closure accepted: source=%d target=%d fitness=%.6f",
            latestFrameIDLoopCloure, closestHistoryFrameID, noiseScore);
    }

    // 【A】是performLoopClosure中部分内容的封装
    bool detectLoopClosure()
    {
        latestSurfKeyFrameCloud->clear();
        nearHistorySurfKeyFrameCloud->clear();
        nearHistorySurfKeyFrameCloudDS->clear();

        std::lock_guard<std::mutex> lock(mtx);
        if (cloudKeyPoses3D->empty())
            return false;
        latestFrameIDLoopCloure = cloudKeyPoses3D->size() - 1;
        if (loopClosedSourceKeyFrames.count(latestFrameIDLoopCloure) != 0)
            return false;
        const double sourceTime = cloudKeyPoses6D->back().time;
        // find the closest history key frame
        std::vector<int> pointSearchIndLoop;
        std::vector<float> pointSearchSqDisLoop;

        // 搜寻 半径范围(10m)内 所有的 在当前车辆位置附近的 其他轨迹点（关键帧位置信息）
        // [1] 回环距离先验 - 3D - 源码
        if ( !isLoopMode2D )
        {
            kdtreeHistoryKeyPoses->setInputCloud(cloudKeyPoses3D);
            kdtreeHistoryKeyPoses->radiusSearch(currentRobotPosPoint, historyKeyframeSearchRadius, pointSearchIndLoop, pointSearchSqDisLoop, 0);
        }
        // [2] 回环距离先验 - 2D - ljx改进: 针对lego-loam的轴漂移问题，如果回环很大，Z飘很大，则xy重合也无法回环，因此2D处理
        else
        {
        PointType currentRobotPosPoint2D = currentRobotPosPoint;
        currentRobotPosPoint2D.y = 0;
        kdtreeHistoryKeyPoses->setInputCloud(cloudKeyPoses2D);
        kdtreeHistoryKeyPoses->radiusSearch(currentRobotPosPoint2D, historyKeyframeSearchRadius, pointSearchIndLoop, pointSearchSqDisLoop, 0);
        }

        // std::cout<<"SIZE = "<<pointSearchIndLoop.size()<<std::endl;   // DEBUG -- ljx

        closestHistoryFrameID = -1;
        for (int i = 0; i < pointSearchIndLoop.size(); ++i) // 遍历当前位置周围的那些路径点
        {
            int id = pointSearchIndLoop[i]; 
            // std::cout<<"TIME = "<<abs(cloudKeyPoses6D->points[id].time - timeLaserOdometry)<<std::endl; // DEBUG -- ljx

            // 刚刚kdtree找到的 附近路径点 比较老，时间距今很远
            if (id < latestFrameIDLoopCloure && sourceTime - cloudKeyPoses6D->points[id].time > loopTimeThre)
            {
                closestHistoryFrameID = id;
                break; // 就找1个老旧的点就行了
            }
        }

        // 附近的轨迹点都很新鲜，没有遇到很久之前的轨迹点，说明车辆没回到之前来过的地方，没有“回环检测”的逻辑条件
        if (closestHistoryFrameID == -1)
        {
            return false;
        }

        // save latest key frames
        // 最新帧的原始弱角点、弱面点 后叠加在一起
        ROS_INFO("Loop closure candidate: source=%d target=%d",
            latestFrameIDLoopCloure, closestHistoryFrameID);
        *latestSurfKeyFrameCloud += *transformPointCloud(cornerCloudKeyFrames[latestFrameIDLoopCloure], &cloudKeyPoses6D->points[latestFrameIDLoopCloure]);
        *latestSurfKeyFrameCloud += *transformPointCloud(surfCloudKeyFrames[latestFrameIDLoopCloure], &cloudKeyPoses6D->points[latestFrameIDLoopCloure]);

        pcl::PointCloud<PointType>::Ptr hahaCloud(new pcl::PointCloud<PointType>());
        int cloudSize = latestSurfKeyFrameCloud->points.size();
        for (int i = 0; i < cloudSize; ++i)
        {
            // 滤掉非法点
            if ((int)latestSurfKeyFrameCloud->points[i].intensity >= 0)
            {
                hahaCloud->push_back(latestSurfKeyFrameCloud->points[i]);
            }
        }
        latestSurfKeyFrameCloud->clear();
        *latestSurfKeyFrameCloud = *hahaCloud;

        // historyKeyframeSearchNum在utility.h中定义为25，刚刚找到的老旧点 前后总计51个点（轨迹点）的拼接
        for (int j = -historyKeyframeSearchNum; j <= historyKeyframeSearchNum; ++j)
        {
            if (closestHistoryFrameID + j < 0 || closestHistoryFrameID + j >= latestFrameIDLoopCloure)
                continue;

            *nearHistorySurfKeyFrameCloud += *transformPointCloud(cornerCloudKeyFrames[closestHistoryFrameID + j], &cloudKeyPoses6D->points[closestHistoryFrameID + j]);
            *nearHistorySurfKeyFrameCloud += *transformPointCloud(surfCloudKeyFrames[closestHistoryFrameID + j], &cloudKeyPoses6D->points[closestHistoryFrameID + j]);
        }

        downSizeFilterHistoryKeyFrames.setInputCloud(nearHistorySurfKeyFrameCloud);
        downSizeFilterHistoryKeyFrames.filter(*nearHistorySurfKeyFrameCloudDS);

        if (pubHistoryKeyFrames.getNumSubscribers() != 0)
        {
            sensor_msgs::PointCloud2 cloudMsgTemp;
            pcl::toROSMsg(*nearHistorySurfKeyFrameCloudDS, cloudMsgTemp);
            cloudMsgTemp.header.stamp = cloudHeader.stamp;
            cloudMsgTemp.header.frame_id = "vlidar_init"; // 原为/camera_init
            pubHistoryKeyFrames.publish(cloudMsgTemp);
        }

        return true;
    }

    // 【B】main函数中的子线程2，用于可视化和pcd文件保存
    void visualizeGlobalMapThread()
    {
        ros::Rate rate(0.2); // 0.2Hz, 5s
        while (ros::ok())
        {
            rate.sleep();
            publishGlobalMap(); // 不停的发布 全局地图级点云
        }

    }

    // 【B】是visualizeGlobalMapThread中部分内容的封装
    void publishGlobalMap()
    {
        struct MapKeyFrame
        {
            PointTypePose pose;
            pcl::PointCloud<PointType>::Ptr corner;
            pcl::PointCloud<PointType>::Ptr surface;
            pcl::PointCloud<PointType>::Ptr outliers;
            pcl::PointCloud<PointType>::Ptr mapScan;
        };
        std::vector<MapKeyFrame, Eigen::aligned_allocator<MapKeyFrame>> keyFrames;
        builtin_interfaces::msg::Time mapStamp;

        {
            std::lock_guard<std::mutex> lock(mtx);
            if (cloudKeyPoses3D->empty())
                return;

            std::vector<int> nearbyIndices;
            std::vector<float> nearbySquaredDistances;
            kdtreeGlobalMap->setInputCloud(cloudKeyPoses3D);
            kdtreeGlobalMap->radiusSearch(currentRobotPosPoint, globalMapVisualizationSearchRadius,
                nearbyIndices, nearbySquaredDistances, 0);
            for (int index : nearbyIndices)
                globalMapKeyPoses->points.push_back(cloudKeyPoses3D->points[index]);

            downSizeFilterGlobalMapKeyPoses.setInputCloud(globalMapKeyPoses);
            downSizeFilterGlobalMapKeyPoses.filter(*globalMapKeyPosesDS);
            for (const auto &keyPose : globalMapKeyPosesDS->points)
            {
                const int index = static_cast<int>(keyPose.intensity);
                keyFrames.push_back({cloudKeyPoses6D->points[index], cornerCloudKeyFrames[index],
                    surfCloudKeyFrames[index], outlierCloudKeyFrames[index], forSlamCloudKeyFrames[index]});
            }
            mapStamp = lastProcessedScanStamp;
        }

        for (auto &keyFrame : keyFrames)
        {
            *globalMapKeyFrames += *transformPointCloud(keyFrame.corner, &keyFrame.pose);
            *globalMapKeyFrames += *transformPointCloud(keyFrame.surface, &keyFrame.pose);
            *globalMapKeyFrames += *transformPointCloud(keyFrame.outliers, &keyFrame.pose);
            if (keyFrame.mapScan)
                *globalMapSaveFramesForSlam += *transformPointCloud(keyFrame.mapScan, &keyFrame.pose);
        }

        // downsample visualized points
        downSizeFilterGlobalMapKeyFrames.setInputCloud(globalMapKeyFrames);
        downSizeFilterGlobalMapKeyFrames.filter(*globalMapKeyFramesDS);

        downSizeFilterGlobalMapKeyFrames.setInputCloud(globalMapSaveFramesForSlam);
        downSizeFilterGlobalMapKeyFrames.filter(*globalMapSaveFramesForSlam);

        sensor_msgs::PointCloud2 cloudMsgTemp;
        pcl::toROSMsg(*globalMapKeyFramesDS, cloudMsgTemp);
        cloudMsgTemp.header.stamp = mapStamp;
        cloudMsgTemp.header.frame_id = "vlidar_init"; // 原为/camera_init
        pubLaserCloudSurround.publish(cloudMsgTemp);

        // 发布：全局 原始点云 经过XG预处理（及XG动态点滤除）---ljx mortify
        pcl::toROSMsg(*globalMapSaveFramesForSlam, cloudMsgTemp);
        cloudMsgTemp.header.stamp = mapStamp;
        cloudMsgTemp.header.frame_id = "vlidar_init"; // map
        pubLaserCloudSurroundForSlam.publish(cloudMsgTemp);

        globalMapKeyPoses->clear();
        globalMapKeyPosesDS->clear();
        globalMapKeyFrames->clear();
        // globalMapKeyFramesDS->clear();
        globalMapSaveFramesForSlam->clear();
    }

    // 1.将坐标转移到世界坐标系下,得到可用于建图的Lidar坐标，即修改了transformTobeMapped的值
    //      根据本帧、上帧全局姿态优化时的原始（指：来自粗估计的，未经图优化的）里程计 transformSum、transformBefMapped
    //      以及上帧全局姿态优化的结果 transformAftMapped
    //      计算本帧姿态优化的初始值，赋值给 transformTobeMapped
    void transformAssociateToMap()
    {
        float x1 = cos(transformSum[1]) * (transformBefMapped[3] - transformSum[3]) - sin(transformSum[1]) * (transformBefMapped[5] - transformSum[5]);
        float y1 = transformBefMapped[4] - transformSum[4];
        float z1 = sin(transformSum[1]) * (transformBefMapped[3] - transformSum[3]) + cos(transformSum[1]) * (transformBefMapped[5] - transformSum[5]);

        float x2 = x1;
        float y2 = cos(transformSum[0]) * y1 + sin(transformSum[0]) * z1;
        float z2 = -sin(transformSum[0]) * y1 + cos(transformSum[0]) * z1;

        transformIncre[3] = cos(transformSum[2]) * x2 + sin(transformSum[2]) * y2;
        transformIncre[4] = -sin(transformSum[2]) * x2 + cos(transformSum[2]) * y2;
        transformIncre[5] = z2;

        float sbcx = sin(transformSum[0]);
        float cbcx = cos(transformSum[0]);
        float sbcy = sin(transformSum[1]);
        float cbcy = cos(transformSum[1]);
        float sbcz = sin(transformSum[2]);
        float cbcz = cos(transformSum[2]);

        float sblx = sin(transformBefMapped[0]);
        float cblx = cos(transformBefMapped[0]);
        float sbly = sin(transformBefMapped[1]);
        float cbly = cos(transformBefMapped[1]);
        float sblz = sin(transformBefMapped[2]);
        float cblz = cos(transformBefMapped[2]);

        float salx = sin(transformAftMapped[0]);
        float calx = cos(transformAftMapped[0]);
        float saly = sin(transformAftMapped[1]);
        float caly = cos(transformAftMapped[1]);
        float salz = sin(transformAftMapped[2]);
        float calz = cos(transformAftMapped[2]);

        float srx = -sbcx * (salx * sblx + calx * cblx * salz * sblz + calx * calz * cblx * cblz) - cbcx * sbcy * (calx * calz * (cbly * sblz - cblz * sblx * sbly) - calx * salz * (cbly * cblz + sblx * sbly * sblz) + cblx * salx * sbly) - cbcx * cbcy * (calx * salz * (cblz * sbly - cbly * sblx * sblz) - calx * calz * (sbly * sblz + cbly * cblz * sblx) + cblx * cbly * salx);
        transformTobeMapped[0] = -asin(srx);

        float srycrx = sbcx * (cblx * cblz * (caly * salz - calz * salx * saly) - cblx * sblz * (caly * calz + salx * saly * salz) + calx * saly * sblx) - cbcx * cbcy * ((caly * calz + salx * saly * salz) * (cblz * sbly - cbly * sblx * sblz) + (caly * salz - calz * salx * saly) * (sbly * sblz + cbly * cblz * sblx) - calx * cblx * cbly * saly) + cbcx * sbcy * ((caly * calz + salx * saly * salz) * (cbly * cblz + sblx * sbly * sblz) + (caly * salz - calz * salx * saly) * (cbly * sblz - cblz * sblx * sbly) + calx * cblx * saly * sbly);
        float crycrx = sbcx * (cblx * sblz * (calz * saly - caly * salx * salz) - cblx * cblz * (saly * salz + caly * calz * salx) + calx * caly * sblx) + cbcx * cbcy * ((saly * salz + caly * calz * salx) * (sbly * sblz + cbly * cblz * sblx) + (calz * saly - caly * salx * salz) * (cblz * sbly - cbly * sblx * sblz) + calx * caly * cblx * cbly) - cbcx * sbcy * ((saly * salz + caly * calz * salx) * (cbly * sblz - cblz * sblx * sbly) + (calz * saly - caly * salx * salz) * (cbly * cblz + sblx * sbly * sblz) - calx * caly * cblx * sbly);
        transformTobeMapped[1] = atan2(srycrx / cos(transformTobeMapped[0]),
                                       crycrx / cos(transformTobeMapped[0]));

        float srzcrx = (cbcz * sbcy - cbcy * sbcx * sbcz) * (calx * salz * (cblz * sbly - cbly * sblx * sblz) - calx * calz * (sbly * sblz + cbly * cblz * sblx) + cblx * cbly * salx) - (cbcy * cbcz + sbcx * sbcy * sbcz) * (calx * calz * (cbly * sblz - cblz * sblx * sbly) - calx * salz * (cbly * cblz + sblx * sbly * sblz) + cblx * salx * sbly) + cbcx * sbcz * (salx * sblx + calx * cblx * salz * sblz + calx * calz * cblx * cblz);
        float crzcrx = (cbcy * sbcz - cbcz * sbcx * sbcy) * (calx * calz * (cbly * sblz - cblz * sblx * sbly) - calx * salz * (cbly * cblz + sblx * sbly * sblz) + cblx * salx * sbly) - (sbcy * sbcz + cbcy * cbcz * sbcx) * (calx * salz * (cblz * sbly - cbly * sblx * sblz) - calx * calz * (sbly * sblz + cbly * cblz * sblx) + cblx * cbly * salx) + cbcx * cbcz * (salx * sblx + calx * cblx * salz * sblz + calx * calz * cblx * cblz);
        transformTobeMapped[2] = atan2(srzcrx / cos(transformTobeMapped[0]),
                                       crzcrx / cos(transformTobeMapped[0]));

        x1 = cos(transformTobeMapped[2]) * transformIncre[3] - sin(transformTobeMapped[2]) * transformIncre[4];
        y1 = sin(transformTobeMapped[2]) * transformIncre[3] + cos(transformTobeMapped[2]) * transformIncre[4];
        z1 = transformIncre[5];

        x2 = x1;
        y2 = cos(transformTobeMapped[0]) * y1 - sin(transformTobeMapped[0]) * z1;
        z2 = sin(transformTobeMapped[0]) * y1 + cos(transformTobeMapped[0]) * z1;

        transformTobeMapped[3] = transformAftMapped[3] - (cos(transformTobeMapped[1]) * x2 + sin(transformTobeMapped[1]) * z2);
        transformTobeMapped[4] = transformAftMapped[4] - y2;
        transformTobeMapped[5] = transformAftMapped[5] - (-sin(transformTobeMapped[1]) * x2 + cos(transformTobeMapped[1]) * z2);
    }

    // 2.提取周围关键帧
    void extractSurroundingKeyFrames()
    {
        if (cloudKeyPoses3D->points.empty() == true)
            return;

        // 有回环：直接拿序列里最新的前**帧的点云作为研究对象
        // 没回环：不敢拿序列里最新的那些，得从实际出发，把车辆当前位置周围的那些帧的点云作为研究对象

        // 【1】若有回环检测
        if (loopClosureEnableFlag == true)
        {
            // 【1.1】recentCornerCloudKeyFrames保存的点云数量太少，则清空后重新塞入新的点云直至数量够
            // only use recent key poses for graph building 只使用最近的关键姿态进行图的构建
            // 如果附近角点队列数量少于 50，例如：程序刚启动，位姿点少于50
            if (recentCornerCloudKeyFrames.size() < surroundingKeyframeSearchNum)
            {
                // queue is not full (the beginning of mapping or a loop is just closed)
                // clear recent key frames queue
                recentCornerCloudKeyFrames.clear();
                recentSurfCloudKeyFrames.clear();
                recentOutlierCloudKeyFrames.clear();
                int numPoses = cloudKeyPoses3D->points.size();
                for (int i = numPoses - 1; i >= 0; --i)
                {
                    int thisKeyInd = (int)cloudKeyPoses3D->points[i].intensity; // ljx感觉，这个不就是i吗。。thisKeyInd从 size-1 一直到 0
                    PointTypePose thisTransformation = cloudKeyPoses6D->points[thisKeyInd];
                    updateTransformPointCloudSinCos(&thisTransformation);
                    // extract surrounding map
                    // for循环后，recent**的顺序，与原始的一致
                    recentCornerCloudKeyFrames.push_front(transformPointCloud(cornerCloudKeyFrames[thisKeyInd]));
                    recentSurfCloudKeyFrames.push_front(transformPointCloud(surfCloudKeyFrames[thisKeyInd]));
                    recentOutlierCloudKeyFrames.push_front(transformPointCloud(outlierCloudKeyFrames[thisKeyInd]));
                    if (recentCornerCloudKeyFrames.size() >= surroundingKeyframeSearchNum) // 只需要保存最新的50个
                        break;
                }
            }

            // 【1.2】recentCornerCloudKeyFrames中点云保存的数量较多
            else
            {
                // queue is full, pop the oldest key frame and push the latest key frame
                // 更新存储的关键帧，把旧的弹出，新的添加进去
                if (latestFrameID != cloudKeyPoses3D->points.size() - 1) // 这个if，防止某一次执行程序没有给cloudKeyPoses3D进行push（例如：车辆未运动）就重复执行。
                {
                    recentCornerCloudKeyFrames.pop_front();
                    recentSurfCloudKeyFrames.pop_front();
                    recentOutlierCloudKeyFrames.pop_front();
                    // push latest scan to the end of queue
                    latestFrameID = cloudKeyPoses3D->points.size() - 1;
                    PointTypePose thisTransformation = cloudKeyPoses6D->points[latestFrameID];
                    updateTransformPointCloudSinCos(&thisTransformation);
                    recentCornerCloudKeyFrames.push_back(transformPointCloud(cornerCloudKeyFrames[latestFrameID]));
                    recentSurfCloudKeyFrames.push_back(transformPointCloud(surfCloudKeyFrames[latestFrameID]));
                    recentOutlierCloudKeyFrames.push_back(transformPointCloud(outlierCloudKeyFrames[latestFrameID]));
                }
            }

            // 【1.3】点云拼接
            for (int i = 0; i < recentCornerCloudKeyFrames.size(); ++i)
            {
                *laserCloudCornerFromMap += *recentCornerCloudKeyFrames[i];
                *laserCloudSurfFromMap += *recentSurfCloudKeyFrames[i];
                *laserCloudSurfFromMap += *recentOutlierCloudKeyFrames[i];
            }
        }
        // 【2】若没有回环检测
        else
        {
            surroundingKeyPoses->clear();
            surroundingKeyPosesDS->clear();

            // 【2.1】搜索附近关键帧，赋值给surroundingKeyPoses
            //  找到最近的 50个 当前周围的关键帧
            kdtreeSurroundingKeyPoses->setInputCloud(cloudKeyPoses3D);
            kdtreeSurroundingKeyPoses->radiusSearch(currentRobotPosPoint, (double)surroundingKeyframeSearchRadius, pointSearchInd, pointSearchSqDis, 0);
            
            for (int i = 0; i < pointSearchInd.size(); ++i)
                surroundingKeyPoses->points.push_back(cloudKeyPoses3D->points[pointSearchInd[i]]);
            downSizeFilterSurroundingKeyPoses.setInputCloud(surroundingKeyPoses);
            downSizeFilterSurroundingKeyPoses.filter(*surroundingKeyPosesDS);

            // 【2.2】删除 不在周围的 已有关键帧：在【2.1】中搜到的周围帧中，看看哪个 已有的关键帧 已经离得太远了用不上了，就把这个老登关键帧删了
            int numSurroundingPosesDS = surroundingKeyPosesDS->points.size();
            for (int i = 0; i < surroundingExistingKeyPosesID.size(); ++i)
            {
                bool existingFlag = false;
                for (int j = 0; j < numSurroundingPosesDS; ++j)
                {
                    // 双重循环，不断对比surroundingExistingKeyPosesID[i]和surroundingKeyPosesDS的点的index
                    // 如果能够找到一样的，说明存在相同的关键点(因为surroundingKeyPosesDS从cloudKeyPoses3D中筛选而来)
                    if (surroundingExistingKeyPosesID[i] == (int)surroundingKeyPosesDS->points[j].intensity)
                    {
                        existingFlag = true;
                        break;
                    }
                }
                // 针对该 已有的关键帧，在 当前搜到的周围关键帧 中，没有找到一致的。
                if (existingFlag == false)
                {
                    // 如果surroundingExistingKeyPosesID[i]对比了一轮的已经存在的关键位姿的索引后（intensity保存的就是size()）
                    // 没有找到相同的关键点，那么把这个点从当前队列中删除
                    // 否则的话，existingFlag为true，该关键点就将它留在队列中
                    surroundingExistingKeyPosesID.erase(surroundingExistingKeyPosesID.begin() + i);
                    surroundingCornerCloudKeyFrames.erase(surroundingCornerCloudKeyFrames.begin() + i);
                    surroundingSurfCloudKeyFrames.erase(surroundingSurfCloudKeyFrames.begin() + i);
                    surroundingOutlierCloudKeyFrames.erase(surroundingOutlierCloudKeyFrames.begin() + i);
                    --i;
                }
            }

            // 【2.3】添加 新的关键帧：车辆当前周围的那些关键帧（已DS），居然有一些我还存到 已有关键帧 里面，那我赶紧存一下
            for (int i = 0; i < numSurroundingPosesDS; ++i)
            {
                bool existingFlag = false;
                for (auto iter = surroundingExistingKeyPosesID.begin(); iter != surroundingExistingKeyPosesID.end(); ++iter)
                {
                    // 把surroundingExistingKeyPosesID内没有对应的点放进一个队列里
                    // 这个队列专门存放周围存在的关键帧，但是和surroundingExistingKeyPosesID的点没有对应的，也就是新的点
                    if ((*iter) == (int)surroundingKeyPosesDS->points[i].intensity)
                    {
                        existingFlag = true;
                        break;
                    }
                }
                if (existingFlag == true)
                {
                    continue;
                }
                else
                {
                    int thisKeyInd = (int)surroundingKeyPosesDS->points[i].intensity;
                    PointTypePose thisTransformation = cloudKeyPoses6D->points[thisKeyInd];
                    updateTransformPointCloudSinCos(&thisTransformation);
                    surroundingExistingKeyPosesID.push_back(thisKeyInd);
                    surroundingCornerCloudKeyFrames.push_back(transformPointCloud(cornerCloudKeyFrames[thisKeyInd]));
                    surroundingSurfCloudKeyFrames.push_back(transformPointCloud(surfCloudKeyFrames[thisKeyInd]));
                    surroundingOutlierCloudKeyFrames.push_back(transformPointCloud(outlierCloudKeyFrames[thisKeyInd]));
                }
            }

            // 【2.4】点云拼接
            for (int i = 0; i < surroundingExistingKeyPosesID.size(); ++i)
            {
                *laserCloudCornerFromMap += *surroundingCornerCloudKeyFrames[i];
                *laserCloudSurfFromMap += *surroundingSurfCloudKeyFrames[i];
                *laserCloudSurfFromMap += *surroundingOutlierCloudKeyFrames[i];
            }
        }

        // 降低特征点云的采样数量
        downSizeFilterCorner.setInputCloud(laserCloudCornerFromMap);
        downSizeFilterCorner.filter(*laserCloudCornerFromMapDS);
        laserCloudCornerFromMapDSNum = laserCloudCornerFromMapDS->points.size();

        downSizeFilterSurf.setInputCloud(laserCloudSurfFromMap);
        downSizeFilterSurf.filter(*laserCloudSurfFromMapDS);
        laserCloudSurfFromMapDSNum = laserCloudSurfFromMapDS->points.size();
    }

    // 3.降采样
    void downsampleCurrentScan()
    {
        std::vector<int> mapping;
        pcl::removeNaNFromPointCloud(*laserCloudCornerLast, *laserCloudCornerLast, mapping); // 2024-10-30-ljx
        pcl::removeNaNFromPointCloud(*laserCloudSurfLast, *laserCloudSurfLast, mapping); // 2024-10-30-ljx
        pcl::removeNaNFromPointCloud(*laserCloudOutlierLast, *laserCloudOutlierLast, mapping); // 2024-10-30-ljx

        laserCloudCornerLastDS->clear();
        downSizeFilterCorner.setInputCloud(laserCloudCornerLast);
        downSizeFilterCorner.filter(*laserCloudCornerLastDS);
        laserCloudCornerLastDSNum = laserCloudCornerLastDS->points.size();

        laserCloudSurfLastDS->clear();
        downSizeFilterSurf.setInputCloud(laserCloudSurfLast);
        downSizeFilterSurf.filter(*laserCloudSurfLastDS);
        laserCloudSurfLastDSNum = laserCloudSurfLastDS->points.size();

        laserCloudOutlierLastDS->clear();
        downSizeFilterOutlier.setInputCloud(laserCloudOutlierLast);
        downSizeFilterOutlier.filter(*laserCloudOutlierLastDS);
        laserCloudOutlierLastDSNum = laserCloudOutlierLastDS->points.size();

        laserCloudSurfTotalLast->clear();
        laserCloudSurfTotalLastDS->clear();
        *laserCloudSurfTotalLast += *laserCloudSurfLastDS;
        *laserCloudSurfTotalLast += *laserCloudOutlierLastDS;
        downSizeFilterSurf.setInputCloud(laserCloudSurfTotalLast);
        downSizeFilterSurf.filter(*laserCloudSurfTotalLastDS);
        laserCloudSurfTotalLastDSNum = laserCloudSurfTotalLastDS->points.size();
    }

    // 4.scan -- map 之间的优化
    // 这个函数的作用主要是 根据现有地图与最新点云数据进行配准,从而更新机器人精确位姿与融合建图
    // 使用 scan --> map 的位姿匹配过程，机器人当前的位姿 transformTobeMapped 与之前的激光里程计构建的地图匹配，
    // 最后通过非线性优化，使得两者之间的误差最小，多次迭代之后，误差变得更小。在优化的同时，插入 IMU 信息然后对 roll 和 pitch 修正，
    // 对transformTobeMapped 进行中值滤波，最后获取最终的机器人位姿。
    void scan2MapOptimization()
    {
        // laserCloudCornerFromMapDSNum是extractSurroundingKeyFrames()函数最后降采样得到的coner点云数
        // laserCloudSurfFromMapDSNum是extractSurroundingKeyFrames()函数降采样得到的surface点云数
        if (laserCloudCornerFromMapDSNum > 10 && laserCloudSurfFromMapDSNum > 100)
        {
            // laserCloudCornerFromMapDS 与 laserCloudSurfFromMapDS 来源有两种情况
            // 第一种：来自 recentCornerCloudKeyFrames 此时有回环检测
            // 第二种：来自 surroundingCornerCloudKeyFrames 此时没有使用回环检测
            kdtreeCornerFromMap->setInputCloud(laserCloudCornerFromMapDS);
            kdtreeSurfFromMap->setInputCloud(laserCloudSurfFromMapDS);

            // 帧与地图匹配，一共10次
            for (int iterCount = 0; iterCount < 10; iterCount++)
            {
                laserCloudOri->clear();
                coeffSel->clear();

                cornerOptimization(iterCount);
                surfOptimization(iterCount);

                if (LMOptimization(iterCount) == true)
                    break;
            }

            // 此时迭代结束，更新转移矩阵
            transformUpdate();
        }
    }

    // 4.1 弱角点优化，scan -- map 之间的优化的一部分
    void cornerOptimization(int iterCount)
    {
        // 将 transformTobeMapped的：①本帧、调整后、需要送去优化的、全局位姿 进行sincos化
        updatePointAssociateToMapSinCos();

        // 针对每一个 本帧点（激光雷达坐标系）
        for (int i = 0; i < laserCloudCornerLastDSNum; i++)
        {
            pointOri = laserCloudCornerLastDS->points[i];

            // 将本帧点 对齐在 （上帧确定的精估计的）世界坐标系下，进行初步对齐
            pointAssociateToMap(&pointOri, &pointSel);

            if (!pcl_isfinite(pointSel.x) || !pcl_isfinite(pointSel.y) || !pcl_isfinite(pointSel.z) || !pcl_isfinite(pointSel.intensity)) // 2024-10-30-ljx necessary aft `pointAssociateToMap`, the point may be trans-ed to bad point
            {
                std::cout << "mO-Corner point value: " << pointSel.x << " " << pointSel.y << " " << pointSel.z << " " << pointSel.intensity << std::endl;
                continue;
            }    

            // 在已有的点云地图里，针对本帧点（世界系），找5个最近点
            kdtreeCornerFromMap->nearestKSearch(pointSel, 5, pointSearchInd, pointSearchSqDis);

            if (pointSearchSqDis[4] < 1.0)
            {
                float cx = 0, cy = 0, cz = 0; // 5个最近点的XYZ均值
                for (int j = 0; j < 5; j++)
                {
                    cx += laserCloudCornerFromMapDS->points[pointSearchInd[j]].x;
                    cy += laserCloudCornerFromMapDS->points[pointSearchInd[j]].y;
                    cz += laserCloudCornerFromMapDS->points[pointSearchInd[j]].z;
                }
                cx /= 5;
                cy /= 5;
                cz /= 5;

                float a11 = 0, a12 = 0, a13 = 0, a22 = 0, a23 = 0, a33 = 0; // 每5个最近点的 协方差/ 方差 的平均值
                for (int j = 0; j < 5; j++)
                {
                    float ax = laserCloudCornerFromMapDS->points[pointSearchInd[j]].x - cx;
                    float ay = laserCloudCornerFromMapDS->points[pointSearchInd[j]].y - cy;
                    float az = laserCloudCornerFromMapDS->points[pointSearchInd[j]].z - cz;

                    a11 += ax * ax;
                    a12 += ax * ay;
                    a13 += ax * az;
                    a22 += ay * ay;
                    a23 += ay * az;
                    a33 += az * az;
                }
                a11 /= 5;
                a12 /= 5;
                a13 /= 5;
                a22 /= 5;
                a23 /= 5;
                a33 /= 5;

                // matA1 = [ax,ay,az]^T * [ax,ay,az] ，协方差矩阵
                matA1.at<float>(0, 0) = a11;
                matA1.at<float>(0, 1) = a12;
                matA1.at<float>(0, 2) = a13;
                matA1.at<float>(1, 0) = a12;
                matA1.at<float>(1, 1) = a22;
                matA1.at<float>(1, 2) = a23;
                matA1.at<float>(2, 0) = a13;
                matA1.at<float>(2, 1) = a23;
                matA1.at<float>(2, 2) = a33;
 
                // 求正交阵的特征值和特征向量
                // 特征值：matD1，特征向量：matV1中
                cv::eigen(matA1, matD1, matV1);

                // 因为求取的特征值是按照降序排列的，所以根据论文里面提到的：
                // 1.如果这是一个边缘特征，则它的一个特征值远大于其余两个；
                // 2.如果这是一个平面特征，那么其中一个特征值远小于其余两个特征值；
                // 根据上面两个原则进行判断要不要进行优化。
                // 如果没有满足条件1，就不进行优化过程，因为这不是一个边缘特征。

                // 边缘：与较大特征值相对应的特征向量代表边缘线的方向（一大两小，大方向）
                // 以下这一大块是在计算点到边缘的距离，最后通过系数s来判断是否距离很近
                // 如果距离很近就认为这个点在边缘上，需要放到laserCloudOri中
                if (matD1.at<float>(0, 0) > 3 * matD1.at<float>(0, 1))
                {
                    // ljx温馨提示：最好画个图示意
                    //                     P1 ----------------------
                    //                      -                                -
                    //                  -                               -
                    //              ---------------------- 
                    //            P0                            P2

                    // 定义一个平行四边形，L01  L02是其临边，分别为向量a b
                    float x0 = pointSel.x;
                    float y0 = pointSel.y;
                    float z0 = pointSel.z;
                    float x1 = cx + 0.1 * matV1.at<float>(0, 0);
                    float y1 = cy + 0.1 * matV1.at<float>(0, 1);
                    float z1 = cz + 0.1 * matV1.at<float>(0, 2);
                    float x2 = cx - 0.1 * matV1.at<float>(0, 0);
                    float y2 = cy - 0.1 * matV1.at<float>(0, 1);
                    float z2 = cz - 0.1 * matV1.at<float>(0, 2);

 
                    // 向量a = [(x0-x1),(y0-y1),(z0-z1)]    向量b = [(x0-x2),(y0-y2),(z0-z2)]
                    // a012 = | a×b |
                    // 这个模长是求a、b临边构成的平行四边形的面积
                    float a012 = sqrt(((x0 - x1) * (y0 - y2) - (x0 - x2) * (y0 - y1)) * ((x0 - x1) * (y0 - y2) - (x0 - x2) * (y0 - y1)) + ((x0 - x1) * (z0 - z2) - (x0 - x2) * (z0 - z1)) * ((x0 - x1) * (z0 - z2) - (x0 - x2) * (z0 - z1)) + ((y0 - y1) * (z0 - z2) - (y0 - y2) * (z0 - z1)) * ((y0 - y1) * (z0 - z2) - (y0 - y2) * (z0 - z1)));

                    // 求平行四边形一个对角线 L12的长度
                    float l12 = sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2) + (z1 - z2) * (z1 - z2));

                    // 设向量c = [(x1-x2),(y1-y2),(z1-z2)] ，求 n = c×(a × b)  ÷ | a × b| ÷  | c|  = la*i + lb*j + lc*k
                    // 显然，a × b已经垂直于这个平行四边形了，然后  n = la*i + lb*j + lc*k  表示：L12的垂线的单位向量，方向指向P0
                    float la = ((y1 - y2) * ((x0 - x1) * (y0 - y2) - (x0 - x2) * (y0 - y1)) + (z1 - z2) * ((x0 - x1) * (z0 - z2) - (x0 - x2) * (z0 - z1))) / a012 / l12;
                    float lb = -((x1 - x2) * ((x0 - x1) * (y0 - y2) - (x0 - x2) * (y0 - y1)) - (z1 - z2) * ((y0 - y1) * (z0 - z2) - (y0 - y2) * (z0 - z1))) / a012 / l12;
                    float lc = -((x1 - x2) * ((x0 - x1) * (z0 - z2) - (x0 - x2) * (z0 - z1)) + (y1 - y2) * ((y0 - y1) * (z0 - z2) - (y0 - y2) * (z0 - z1))) / a012 / l12;

                    // 根据几何学，ljx发现 ld2 是 P0 到 L12的距离h，也就是：当前点距离目标直线还差多远才能完全匹配（目标距离）
                    float ld2 = a012 / l12;
                    
                    // 一个鲁棒核函数，作者简单地设计了这个核函数。
                    // 如果在最理想的状态的话，ld2应该为0，表示点在直线上
                    // 最理想状态s=1；
                    float s = 1 - 0.9 * fabs(ld2);

                    // coeff代表系数的意思
                    // coff用于保存距离的方向向量
                    coeff.x = s * la;
                    coeff.y = s * lb;
                    coeff.z = s * lc;

                    // intensity本质上构成了一个核函数，ld2越接近于1，增长越慢
                    // intensity=(1-0.9*ld2)*ld2=ld2-0.9*ld2*ld2
                    coeff.intensity = s * ld2;

                    // s>0.1 也就是要求点到直线的距离ld2要小于1m
                    // s越大说明ld2越小(离边缘线越近)，这样就说明点pointOri在直线上
                    if (s > 0.1)
                    {
                        laserCloudOri->push_back(pointOri);
                        coeffSel->push_back(coeff); // 希望 点 到 直线 近一点，里面存的有：目标直线's垂线 的 单位向量*比例、目标距离*比例
                    }
                }
            }
        }
    }

    // 4.2 弱面点优化，scan -- map 之间的优化的一部分
    void surfOptimization(int iterCount)
    {
        updatePointAssociateToMapSinCos();
        for (int i = 0; i < laserCloudSurfTotalLastDSNum; i++)
        {
            pointOri = laserCloudSurfTotalLastDS->points[i];
            pointAssociateToMap(&pointOri, &pointSel);

            if (!pcl_isfinite(pointSel.x) || !pcl_isfinite(pointSel.y) || !pcl_isfinite(pointSel.z) || !pcl_isfinite(pointSel.intensity)) // 2024-10-30-ljx necessary aft `pointAssociateToMap`, the point may be trans-ed to bad point
            {
                std::cout << "mO-Surf point value: " << pointSel.x << " " << pointSel.y << " " << pointSel.z << " " << pointSel.intensity << std::endl; 
                continue;
            }    

            kdtreeSurfFromMap->nearestKSearch(pointSel, 5, pointSearchInd, pointSearchSqDis);

            if (pointSearchSqDis[4] < 1.0)
            {
                for (int j = 0; j < 5; j++)
                {
                    // 搜索结果全部保存到matA0中，形成一个5x3的矩阵；
                    matA0.at<float>(j, 0) = laserCloudSurfFromMapDS->points[pointSearchInd[j]].x;
                    matA0.at<float>(j, 1) = laserCloudSurfFromMapDS->points[pointSearchInd[j]].y;
                    matA0.at<float>(j, 2) = laserCloudSurfFromMapDS->points[pointSearchInd[j]].z;
                }

                // matB0是一个5x1的矩阵，因为pd=1，所以在求解的时候设置了matB0全为-1。
                // matB0 = cv::Mat (5, 1, CV_32F, cv::Scalar::all(-1));
                // matB0=[-1,-1,-1,-1,-1]^T
                // matX0是3x1的矩阵
                // 求解方程matA0*matX0=matB0
                // 公式其实是在求由matA0中的点构成的平面的法向量matX0 
                // 空间平面的一般方程：Ax+By+Cz+D = 0
                // n_平面 = pa*i + pb*j + pc*k，n_平面为3点平面的法向量，pa pb pc是该法向量在XYZ轴的分量
                cv::solve(matA0, matB0, matX0, cv::DECOMP_QR);

                float pa = matX0.at<float>(0, 0);
                float pb = matX0.at<float>(1, 0);
                float pc = matX0.at<float>(2, 0);
                float pd = 1;

                // [matX0, pd]=[pa,pb,pc,pd]归一化
                float ps = sqrt(pa * pa + pb * pb + pc * pc);
                pa /= ps;
                pb /= ps;
                pc /= ps;
                pd /= ps;

                // 正常情况下（见后面planeValid判断条件），应该是
                // pa * laserCloudSurfFromMapDS->points[pointSearchInd[j]].x +
                // pb * laserCloudSurfFromMapDS->points[pointSearchInd[j]].y +
                // pc * laserCloudSurfFromMapDS->points[pointSearchInd[j]].z = -1
                // 所以pd设置为1，这样就可以使用fabs了，对称嘛。。不归0，fabs完了就不对称了，往哪进行 > 0.2的判断

                bool planeValid = true;
                for (int j = 0; j < 5; j++)
                {
                    // 刚刚用5个点拟合了一个平面
                    // 这里再次判断求解的方向向量和每个点相乘，看是不是近似在一个面上，否则就是无效平面，就拉倒了
                    if (fabs(pa * laserCloudSurfFromMapDS->points[pointSearchInd[j]].x +
                             pb * laserCloudSurfFromMapDS->points[pointSearchInd[j]].y +
                             pc * laserCloudSurfFromMapDS->points[pointSearchInd[j]].z + pd) > 0.2)
                    {
                        planeValid = false;
                        break;
                    }
                }

                if (planeValid)
                {
                    // pd2：本帧该点 到 刚刚建立的平面的 有符号距离（符号代表点在平面的哪一侧）
                    // d = | A*x0 + B*y0 + C*z0 + D| / (A² + B² + C²)，而上述A B C D已经归一化，所以可以简化为：
                    // d = | A*x0 + B*y0 + C*z0 + D|
                    float pd2 = pa * pointSel.x + pb * pointSel.y + pc * pointSel.z + pd;

                    float s = 1 - 0.9 * fabs(pd2) / sqrt(sqrt(pointSel.x * pointSel.x + pointSel.y * pointSel.y + pointSel.z * pointSel.z));

                    coeff.x = s * pa;
                    coeff.y = s * pb;
                    coeff.z = s * pc;
                    coeff.intensity = s * pd2;

                    if (s > 0.1)
                    {
                        laserCloudOri->push_back(pointOri);
                        coeffSel->push_back(coeff); // 希望 点 到 平面 近一点，里面存的有：目标平面's垂线 的 单位向量*比例、目标距离*比例
                    }
                }
            }
        }
    }

    // 4.3 这部分的代码是基于高斯牛顿法的优化，scan -- map 之间的优化的一部分，优化了transformTobeMapped
    // 虽然（作者论文+函数名）写了是LMOptimization，但其实是用的高斯牛顿的方法
    // 这部分的代码使用旋转矩阵对欧拉角求导，优化欧拉角，不是zhang ji论文中提到的使用angle-axis的优化
    bool LMOptimization(int iterCount)
    {
        // transformTobeMapped：取①的意思
        float srx = sin(transformTobeMapped[0]);
        float crx = cos(transformTobeMapped[0]);
        float sry = sin(transformTobeMapped[1]);
        float cry = cos(transformTobeMapped[1]);
        float srz = sin(transformTobeMapped[2]);
        float crz = cos(transformTobeMapped[2]);

        int laserCloudSelNum = laserCloudOri->points.size();
        if (laserCloudSelNum < 50)
        {
            return false;
        }

        cv::Mat matA(laserCloudSelNum, 6, CV_32F, cv::Scalar::all(0));
        cv::Mat matAt(6, laserCloudSelNum, CV_32F, cv::Scalar::all(0));
        cv::Mat matAtA(6, 6, CV_32F, cv::Scalar::all(0));
        cv::Mat matB(laserCloudSelNum, 1, CV_32F, cv::Scalar::all(0));
        cv::Mat matAtB(6, 1, CV_32F, cv::Scalar::all(0));
        cv::Mat matX(6, 1, CV_32F, cv::Scalar::all(0));

        for (int i = 0; i < laserCloudSelNum; i++)
        {
            // 求雅克比矩阵中的元素，距离d对roll角度的偏导量即d(d)/d(roll)
            // 更详细的数学推导参看wykxwyc.github.io
            pointOri = laserCloudOri->points[i];
            coeff = coeffSel->points[i];

            float arx = (crx * sry * srz * pointOri.x + crx * crz * sry * pointOri.y - srx * sry * pointOri.z) * coeff.x + (-srx * srz * pointOri.x - crz * srx * pointOri.y - crx * pointOri.z) * coeff.y + (crx * cry * srz * pointOri.x + crx * cry * crz * pointOri.y - cry * srx * pointOri.z) * coeff.z;

            float ary = ((cry * srx * srz - crz * sry) * pointOri.x + (sry * srz + cry * crz * srx) * pointOri.y + crx * cry * pointOri.z) * coeff.x + ((-cry * crz - srx * sry * srz) * pointOri.x + (cry * srz - crz * srx * sry) * pointOri.y - crx * sry * pointOri.z) * coeff.z;

            float arz = ((crz * srx * sry - cry * srz) * pointOri.x + (-cry * crz - srx * sry * srz) * pointOri.y) * coeff.x + (crx * crz * pointOri.x - crx * srz * pointOri.y) * coeff.y + ((sry * srz + cry * crz * srx) * pointOri.x + (crz * sry - cry * srx * srz) * pointOri.y) * coeff.z;

            /*
            在求点到直线的距离时，coeff表示的是如下内容
            [la,lb,lc]表示的是点到直线的垂直连线方向，s是长度
            coeff.x = s * la;
            coeff.y = s * lb;
            coeff.z = s * lc;
            coeff.intensity = s * ld2;

            在求点到平面的距离时，coeff表示的是
            [pa,pb,pc]表示过外点的平面的法向量，s是线的长度
            coeff.x = s * pa;
            coeff.y = s * pb;
            coeff.z = s * pc;
            coeff.intensity = s * pd2;
            */

            matA.at<float>(i, 0) = arx;
            matA.at<float>(i, 1) = ary;
            matA.at<float>(i, 2) = arz;

            // 这部分是雅克比矩阵中距离对平移的偏导
            matA.at<float>(i, 3) = coeff.x;
            matA.at<float>(i, 4) = coeff.y;
            matA.at<float>(i, 5) = coeff.z;

            // 残差项
            matB.at<float>(i, 0) = -coeff.intensity;
        }
        
        cv::transpose(matA, matAt);
        matAtA = matAt * matA;
        matAtB = matAt * matB;

        // --------------------------------------------------------ljx 20240822-学习笔记--------------------------------------------------------

        // 利用高斯牛顿法进行求解，其采用一阶泰勒来将非线性最小二乘转为线性问题进行求解，通过迭代求得残差最小时的目标参数。
        // 高斯牛顿法的原型是  针对未知的非线性模型  Y = f(X, β)，β = β1, β2, ... βi     有一系列观测值(Xm, Ym)
        // 构造残差为 ri = Yi - f(Xi, β)     目标函数   L(β) = ∑ri² 最小。

        // 该问题中，Y为点到目标的距离，残差构造为 ri = 每一个合法点到目标（线or面）的距离，即 ri = coeff.intensity - 0，目标是让点与目标重合
        // 该问题中，X为每一个所研究的合法点，即 laserCloudOri 中的点
        // 该问题中，βi为全局位姿，即 i=6 ； 
        // 该问题可以理解为：
        // 对于每一个研究的点X，当前其与目标仍存在距离，不重合。为了让他们重合，我们构造一个非线性函数Y=f(X, β)，希望对这个点X，经过f方法和β参数(β为全局位姿)
        // 可以把X转换，与目标重合，完成任务。
        // 目前，我们假定X在f与β帮助下确实与目标重合了，即 f(Xi, β) =0；但是实际上我们观测到X这个点与目标的距离为Yi(coeff.intensity)，因此构造残差 ri = Yi - f(Xi, β) 
        // 我们以目标函数   L(β) = ∑ri² 最小 为目标，反向求得β
        // 于是根据一系列数学演算，得到下面的公式：

        // △βk = -(JtT)^(-1)*Jt*r(βk)，转换为 JtJ * △βk= -Jt*r(βk)
        // J：雅克比矩阵，是f对β的偏导矩阵，即距离对6项全局位姿的偏导，这里是A。
        // r(βk)是优化目标-残差，这里是-B(符号在给B赋值时候就放进去了)
        // △βk是我们要求的量，是两次迭代之间，目标值β的增量，记matX
        // 因此上述公式的代码体现为：  matAtA * matX = matAtB
        // 通过QR分解的方式，求解matAtA*matX=matAtB，得到解matX

        // --------------------------------------------------------ljx 20240822-学习笔记--------------------------------------------------------

        cv::solve(matAtA, matAtB, matX, cv::DECOMP_QR);

        // 初次优化时，特征值门限设置为100，小于这个值认为是退化了，修改matX，matX=matP*matX2
        if (iterCount == 0)
        {
            cv::Mat matE(1, 6, CV_32F, cv::Scalar::all(0));
            cv::Mat matV(6, 6, CV_32F, cv::Scalar::all(0));
            cv::Mat matV2(6, 6, CV_32F, cv::Scalar::all(0));

            // 对近似的Hessian矩阵求特征值和特征向量
            cv::eigen(matAtA, matE, matV);
            matV.copyTo(matV2);

            isDegenerate = false;
            float eignThre[6] = {100, 100, 100, 100, 100, 100};
            for (int i = 5; i >= 0; i--)
            {
                if (matE.at<float>(0, i) < eignThre[i])
                { 
                    for (int j = 0; j < 6; j++)
                    {
                        matV2.at<float>(i, j) = 0;
                    }
                    isDegenerate = true;
                }
                else
                {
                    break;
                }
            }
            matP = matV.inv() * matV2;
        }

        if (isDegenerate)
        {
            cv::Mat matX2(6, 1, CV_32F, cv::Scalar::all(0));
            matX.copyTo(matX2);
            matX = matP * matX2;
        }

        transformTobeMapped[0] += matX.at<float>(0, 0);
        transformTobeMapped[1] += matX.at<float>(1, 0);
        transformTobeMapped[2] += matX.at<float>(2, 0);
        transformTobeMapped[3] += matX.at<float>(3, 0);
        transformTobeMapped[4] += matX.at<float>(4, 0);
        transformTobeMapped[5] += matX.at<float>(5, 0);

        float deltaR = sqrt(
            pow(pcl::rad2deg(matX.at<float>(0, 0)), 2) +
            pow(pcl::rad2deg(matX.at<float>(1, 0)), 2) +
            pow(pcl::rad2deg(matX.at<float>(2, 0)), 2));
        float deltaT = sqrt(
            pow(matX.at<float>(3, 0) * 100, 2) +
            pow(matX.at<float>(4, 0) * 100, 2) +
            pow(matX.at<float>(5, 0) * 100, 2));

        // 旋转或者平移量足够小就停止这次迭代过程
        if (deltaR < 0.05 && deltaT < 0.05)
        {
            return true;
        }
        return false;
    }

    // 4.4 利用IMU对刚刚得到的LM优化全局位姿进行矫正，并更新transformAftMapped等转移矩阵，scan -- map 之间的优化的一部分
    void transformUpdate()
    {
        if (imuPointerLast >= 0)
        {
            float imuRollLast = 0, imuPitchLast = 0;
            float imuMeanPitchLast = 0; // ljx
            while (imuPointerFront != imuPointerLast)
            {
                if (timeLaserOdometry + scanPeriod < imuTime[imuPointerFront])
                {
                    break;
                }
                imuPointerFront = (imuPointerFront + 1) % imuQueLength;
            }

            if (timeLaserOdometry + scanPeriod > imuTime[imuPointerFront])
            {
                imuRollLast = imuRoll[imuPointerFront];
                imuPitchLast = imuPitch[imuPointerFront];
                imuMeanPitchLast = imuMeanPitch[imuPointerFront];

            }
            else
            {
                int imuPointerBack = (imuPointerFront + imuQueLength - 1) % imuQueLength;
                float ratioFront = (timeLaserOdometry + scanPeriod - imuTime[imuPointerBack]) / (imuTime[imuPointerFront] - imuTime[imuPointerBack]);
                float ratioBack = (imuTime[imuPointerFront] - timeLaserOdometry - scanPeriod) / (imuTime[imuPointerFront] - imuTime[imuPointerBack]);

                imuRollLast = imuRoll[imuPointerFront] * ratioFront + imuRoll[imuPointerBack] * ratioBack;
                imuPitchLast = imuPitch[imuPointerFront] * ratioFront + imuPitch[imuPointerBack] * ratioBack;
                imuMeanPitchLast = imuMeanPitch[imuPointerFront] * ratioFront + imuMeanPitch[imuPointerBack] * ratioBack;
            }

            // 李季轩改进：
            // 1.可以在此进行角度的矫正，角度是连续的，不会导致Z断层。
            // 2.不要在此进行Z矫正，因为这会导致相邻2帧的map点云整体断层。因为点云是无所谓RPY的，它只和XYZ有关，直接在此改会断层。
            // 3.系数不能太小，IMU比较抖动，不能太依赖IMU的RPY，因为RPY和车辆实时位姿有关，车在运动。
            // 如果系数小于0.960，会导致在8教岔路口下跌的原因猜测：在八教附近，IMU的pitch抽了，显示其跳到+8°，这会强行把最终P下拉，迭代几次就是整体都下拉了。
            // 4.针对3，ljx展开了一维抖动检查，针对Pitch-PitchMean进行阈值过滤，防止异常IMU与算法融合，效果显著。
            // 检查算法：①P - Pmean  ②(P - Pmean) / stdd_P
            
            // TODO: 本检查是否可以在lio-sam进行适配，以进一步改善lio-sam的 Z飘？融合方法可不可以从权值求和变成kalman或者什么的
            // TODO: 需要进行标定，因为Pitch的真实值，会影响到矫正的量。

            // 分别是IMU抖动性检测、异常值检测
            if ( fabs(imuPitchLast-imuMeanPitchLast) >= pitchShakeThre1D || fabs(transformTobeMapped[0]-imuPitchLast)*180.0/M_PI >= pitchDataThre)
            { 
                std::cout<<"\033[33m[warn] Pitch(bef isam) is Shaking or Data is Unvalid!!"<<"\n"
                                  <<"[warn] Sharking Value:  "<<imuPitchLast-imuMeanPitchLast<<"\n"
                                  <<"[warn] Diff btw slam-imu :  "<<(transformTobeMapped[0]-imuPitchLast)*180.0/M_PI<<"\n"
                                  <<"[warn] Won't merge IMU data!\033[0m"<<std::endl;
            }
            else
            {
                std::cout<<"Pitch(bef isam) has been adjusted with : "<<(1-coeffP)*(imuPitchLast-transformTobeMapped[0])*180/M_PI<<"°"<<std::endl;
                std::cout<<"算法预测值 : "<<transformTobeMapped[0]*180/M_PI<<"°, 硬件观测值"<<imuPitchLast*180/M_PI<<"°"<<std::endl;
                transformTobeMapped[0] = coeffP * transformTobeMapped[0] +(1.0 - coeffP) * imuPitchLast;
                transformTobeMapped[2] = coeffR * transformTobeMapped[2] +(1.0 - coeffR) * imuRollLast;
            }

        }

        for (int i = 0; i < 6; i++)
        {
            transformBefMapped[i] = transformSum[i];
            transformAftMapped[i] = transformTobeMapped[i];
        }
    }

    // 5.关键帧保存
    //  saveKeyFramesAndFactor() 这个函数的主要作用就是选取关键帧。如果当前帧与上一帧之间的欧氏距离 大于 0.3 米，则认为是一个新的关键帧。
    // 此时需要计算出当前帧与与上一帧之间的约束情况。 这种约束可以认为是小回环，加入到后端中去优化。
    // 将优化后的结果作为关键帧的位姿与点云，然后同步到 scan --> map 过程中。
    void saveKeyFramesAndFactor()
    {
        currentRobotPosPoint.x = transformAftMapped[3];
        currentRobotPosPoint.y = transformAftMapped[4];
        currentRobotPosPoint.z = transformAftMapped[5];

        // 如果当前帧和前一帧的距离小于 0.3米 则不更新关键帧
        bool saveThisKeyFrame = true;
        if (sqrt((previousRobotPosPoint.x - currentRobotPosPoint.x) * (previousRobotPosPoint.x - currentRobotPosPoint.x) + (previousRobotPosPoint.y - currentRobotPosPoint.y) * (previousRobotPosPoint.y - currentRobotPosPoint.y) + (previousRobotPosPoint.z - currentRobotPosPoint.z) * (previousRobotPosPoint.z - currentRobotPosPoint.z)) < 0.3)
        {
            saveThisKeyFrame = false;
        }

        if (saveThisKeyFrame == false && !cloudKeyPoses3D->points.empty())
            return;

        previousRobotPosPoint = currentRobotPosPoint;

        // 把当前的 pose 加入到 grsam graph
        // update iSAM
        if (cloudKeyPoses3D->points.empty())
        {
            // 第一次初始化因子图，add1个先验因子PriorFactor：(key, Pose3, noise模型)，其中Pose3(Pot3, point3)中分别为初始第一帧旋转量、平移量，噪声协方差为priorNoise
            gtSAMgraph.add(PriorFactor<Pose3>(0, Pose3(Rot3::RzRyRx(transformTobeMapped[2], transformTobeMapped[0], transformTobeMapped[1]), Point3(transformTobeMapped[5], transformTobeMapped[3], transformTobeMapped[4])), priorNoise));
            // 第一次初始化，在0的key上插入一个Pose3类型的value作为估计初始值，在这里为第一帧旋转量、平移量
            initialEstimate.insert(0, Pose3(Rot3::RzRyRx(transformTobeMapped[2], transformTobeMapped[0], transformTobeMapped[1]),
                                            Point3(transformTobeMapped[5], transformTobeMapped[3], transformTobeMapped[4])));
            // 将 本帧需送入优化的全局位姿，抄送Last，以后用。
            for (int i = 0; i < 6; ++i)
                transformLast[i] = transformTobeMapped[i];
        }
        else
        {
            //poseFrom是上一帧的、完成 [3阶段-LM+IMU+因子图优化] 的、全局位姿（是最终的优化结果：精估计 全局位置），是一个车辆变量veh-variable
            gtsam::Pose3 poseFrom = Pose3(Rot3::RzRyRx(transformLast[2], transformLast[0], transformLast[1]),
                                          Point3(transformLast[5], transformLast[3], transformLast[4]));

            //poseFrom是本帧的、完成 [2阶段-LM+IMU优化] 的、全局位姿，是一个车辆变量veh-variable
            gtsam::Pose3 poseTo = Pose3(Rot3::RzRyRx(transformAftMapped[2], transformAftMapped[0], transformAftMapped[1]),
                                        Point3(transformAftMapped[5], transformAftMapped[3], transformAftMapped[4]));

            // 因子图add一个中间因子BetweenFactor：(key, Pose3, noise模型)；2个key分别为--上次末尾的1个&本次又新增的1个（研究对象）；Pose3是从poseFrom到poseTo的变换，噪声协方差为odometryNoise
            gtSAMgraph.add(BetweenFactor<Pose3>(cloudKeyPoses3D->points.size() - 1, cloudKeyPoses3D->points.size(), poseFrom.between(poseTo), odometryNoise));
            
            // 初始估计值：在新增的Key（研究对象）处定义估计值为：poseTo
            initialEstimate.insert(cloudKeyPoses3D->points.size(), Pose3(Rot3::RzRyRx(transformAftMapped[2], transformAftMapped[0], transformAftMapped[1]),
                                                                         Point3(transformAftMapped[5], transformAftMapped[3], transformAftMapped[4])));
        }

        // 更新iSAM：包括因子图、初始估计值
        isam->update(gtSAMgraph, initialEstimate);
        isam->update();

        gtSAMgraph.resize(0);
        initialEstimate.clear();

        // save key poses
        PointType thisPose3D;
        PointType thisPose2D;
        PointTypePose thisPose6D;
        Pose3 latestEstimate;

        // 得到因子图优化 的结果 ，并保存
        isamCurrentEstimate = isam->calculateEstimate();
        latestEstimate = isamCurrentEstimate.at<Pose3>(isamCurrentEstimate.size() - 1);

        double isamX, isamY, isamZ, isamRoll, isamPitch, isamYaw; // 均为车辆坐标系
        isamX = latestEstimate.translation().x();
        isamY = latestEstimate.translation().y();
        isamZ = latestEstimate.translation().z();
        isamRoll = latestEstimate.rotation().roll();
        isamPitch = latestEstimate.rotation().pitch();
        isamYaw = latestEstimate.rotation().yaw();


        ///////////////////////////李季轩改进开始////////////////////////////
        if (imuPointerLast >= 0)
        {
            float imuAltiLast = 0; // ljx
            while (imuPointerFront != imuPointerLast)
            {
                if (timeLaserOdometry + scanPeriod < imuTime[imuPointerFront])
                {
                    break;
                }
                imuPointerFront = (imuPointerFront + 1) % imuQueLength;
            }

            if (timeLaserOdometry + scanPeriod > imuTime[imuPointerFront])
            {

                imuAltiLast = imuAlti[imuPointerFront];
            }
            else
            {
                int imuPointerBack = (imuPointerFront + imuQueLength - 1) % imuQueLength;
                float ratioFront = (timeLaserOdometry + scanPeriod - imuTime[imuPointerBack]) / (imuTime[imuPointerFront] - imuTime[imuPointerBack]);
                float ratioBack = (imuTime[imuPointerFront] - timeLaserOdometry - scanPeriod) / (imuTime[imuPointerFront] - imuTime[imuPointerBack]);

                imuAltiLast = imuAlti[imuPointerFront] * ratioFront + imuAlti[imuPointerBack] * ratioBack;
            }

            // 这个地方改动RPY，似乎对Z漂移无影响。但是改动Z是可以的。例如，真值Z全程为0m，算法Z为0-100的一次函数，则Z的系数会让路径点Z变为0-100*coeffK。
            // ljx -- GPS的Z值相对而言更可靠一点，车辆运动时只要不翻车海拔基本上不咋变化，因此其系数可以小一些，可以多信任下GPS。
            // 但是话说回来，其实改这个Z是治标不治本，本质其实是“凑数”。

            if (coeffZ != 1.00)
            {
                std::cout<<"Z has been adjusted with : "<<(1-coeffZ)*(imuAltiLast-isamZ)<<" m"<<std::endl;
                isamZ = coeffZ * isamZ + (1-coeffZ) * imuAltiLast; 
            }
            std::cout<<"The diff bewteen Our Z & Gps Z is : "<<isamZ-imuAltiLast<<" m"<<std::endl;
        }
        ///////////////////////////李季轩改进结束////////////////////////////


        thisPose3D.x = isamY; // 左边：legoloam的坐标系，右边：正常的车辆/雷达坐标系
        thisPose3D.y = isamZ;
        thisPose3D.z = isamX;
        thisPose3D.intensity = cloudKeyPoses3D->points.size(); // this can be used as index
        cloudKeyPoses3D->push_back(thisPose3D);

        if (isLoopMode2D)
        {
            thisPose2D = thisPose3D;
            thisPose2D.y = 0;
            cloudKeyPoses2D->push_back(thisPose2D); // ljx改进
        }

        thisPose6D.x = thisPose3D.x;
        thisPose6D.y = thisPose3D.y;
        thisPose6D.z = thisPose3D.z;
        thisPose6D.intensity = thisPose3D.intensity; // this can be used as index
        thisPose6D.roll = isamPitch;
        thisPose6D.pitch = isamYaw;
        thisPose6D.yaw = isamRoll; // in camera frame
        thisPose6D.time = timeLaserOdometry;
        cloudKeyPoses6D->push_back(thisPose6D);

        // save updated transform
        if (cloudKeyPoses3D->points.size() > 1)
        {
            transformAftMapped[0] = isamPitch;
            transformAftMapped[1] = isamYaw;
            transformAftMapped[2] = isamRoll;
            transformAftMapped[3] = isamY;
            transformAftMapped[4] = isamZ;
            transformAftMapped[5] = isamX;

            for (int i = 0; i < 6; ++i)
            {
                transformLast[i] = transformAftMapped[i];
                transformTobeMapped[i] = transformAftMapped[i];
            }
        }

        pcl::PointCloud<PointType>::Ptr thisCornerKeyFrame(new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr thisSurfKeyFrame(new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr thisOutlierKeyFrame(new pcl::PointCloud<PointType>());

        pcl::copyPointCloud(*laserCloudCornerLastDS, *thisCornerKeyFrame);
        pcl::copyPointCloud(*laserCloudSurfLastDS, *thisSurfKeyFrame);
        pcl::copyPointCloud(*laserCloudOutlierLastDS, *thisOutlierKeyFrame);

        cornerCloudKeyFrames.push_back(thisCornerKeyFrame);
        surfCloudKeyFrames.push_back(thisSurfKeyFrame);
        outlierCloudKeyFrames.push_back(thisOutlierKeyFrame);
        const auto stamp = pcl_conversions::toPCL(cloudHeader.stamp);
        const auto scan = recentMapScans.find(stamp);
        forSlamCloudKeyFrames.push_back(scan == recentMapScans.end() ? nullptr : scan->second.cloud);
        if (stamp > mapScanBufferUs)
            pendingMapKeyFrames.erase(pendingMapKeyFrames.begin(), pendingMapKeyFrames.lower_bound(stamp - mapScanBufferUs));
        if (stamp != 0 && (scan == recentMapScans.end() || !scan->second.primary))
            pendingMapKeyFrames.emplace(stamp, forSlamCloudKeyFrames.size() - 1);
    }

    // 6.位姿矫正
    // 校正位姿的过程主要是将isamCurrentEstimate的x，y，z平移坐标更新到cloudKeyPoses3D中
    // 另外还需要更新cloudKeyPoses6D的姿态角。
    // 关于isamCurrentEstimate：isamCurrentEstimate是gtsam库中的Values类。
    void correctPoses()
    {
        if (aLoopIsClosed == true) // 只在回环为true，且回环结束时进行，此时回环里已经更新了isam
        {
            recentCornerCloudKeyFrames.clear(); // recent变量只有回环时采用
            recentSurfCloudKeyFrames.clear();
            recentOutlierCloudKeyFrames.clear();

            // isamCurrentEstimate里存储了所有的因子图的variable的数据，现在完整的给他重置一遍。
            int numPoses = isamCurrentEstimate.size();
            for (int i = 0; i < numPoses; ++i)
            {
                cloudKeyPoses3D->points[i].x = isamCurrentEstimate.at<Pose3>(i).translation().y();
                cloudKeyPoses3D->points[i].y = isamCurrentEstimate.at<Pose3>(i).translation().z();
                cloudKeyPoses3D->points[i].z = isamCurrentEstimate.at<Pose3>(i).translation().x();

                if ( isLoopMode2D )
                {
                    cloudKeyPoses2D->points[i].x = cloudKeyPoses3D->points[i].x; // ljx改进
                    cloudKeyPoses2D->points[i].y = 0;
                    cloudKeyPoses2D->points[i].z = cloudKeyPoses3D->points[i].y;
                }

                cloudKeyPoses6D->points[i].x = cloudKeyPoses3D->points[i].x;
                cloudKeyPoses6D->points[i].y = cloudKeyPoses3D->points[i].y;
                cloudKeyPoses6D->points[i].z = cloudKeyPoses3D->points[i].z;
                cloudKeyPoses6D->points[i].roll = isamCurrentEstimate.at<Pose3>(i).rotation().pitch();
                cloudKeyPoses6D->points[i].pitch = isamCurrentEstimate.at<Pose3>(i).rotation().yaw();
                cloudKeyPoses6D->points[i].yaw = isamCurrentEstimate.at<Pose3>(i).rotation().roll();
            }

            aLoopIsClosed = false;
        }
    }

    // 7.发布坐标变换
    void publishTF()
    {
        geometry_msgs::Quaternion geoQuat = tf::createQuaternionMsgFromRollPitchYaw(transformAftMapped[2], -transformAftMapped[0], -transformAftMapped[1]);

        odomAftMapped.header.stamp = cloudHeader.stamp;
        odomAftMapped.pose.pose.orientation.x = -geoQuat.y; // pose：存储优化后的精估计信息
        odomAftMapped.pose.pose.orientation.y = -geoQuat.z;
        odomAftMapped.pose.pose.orientation.z = geoQuat.x;
        odomAftMapped.pose.pose.orientation.w = geoQuat.w;
        odomAftMapped.pose.pose.position.x = transformAftMapped[3];
        odomAftMapped.pose.pose.position.y = transformAftMapped[4];
        odomAftMapped.pose.pose.position.z = transformAftMapped[5];
        odomAftMapped.twist.twist.angular.x = transformBefMapped[0]; // ljx：twist的内容 是粗估计的信息
        odomAftMapped.twist.twist.angular.y = transformBefMapped[1];
        odomAftMapped.twist.twist.angular.z = transformBefMapped[2];
        odomAftMapped.twist.twist.linear.x = transformBefMapped[3];
        odomAftMapped.twist.twist.linear.y = transformBefMapped[4];
        odomAftMapped.twist.twist.linear.z = transformBefMapped[5];
        pubOdomAftMapped.publish(odomAftMapped); // 发布精估计 odom

        // aftMappedTrans.stamp_ = cloudHeader.stamp;
        // aftMappedTrans.setRotation(tf::Quaternion(-geoQuat.y, -geoQuat.z, geoQuat.x, geoQuat.w));
        // aftMappedTrans.setOrigin(tf::Vector3(transformAftMapped[3], transformAftMapped[4], transformAftMapped[5]));
        // tfBroadcaster.sendTransform(aftMappedTrans);// 发布：优化后的机器人位姿距离原点的位姿变换
    }

    // 8.发布关键帧和姿态
    void publishKeyPosesAndFrames()
    {
        if (pubKeyPoses.getNumSubscribers() != 0)
        {
            sensor_msgs::PointCloud2 cloudMsgTemp;
            pcl::toROSMsg(*cloudKeyPoses3D, cloudMsgTemp);
            cloudMsgTemp.header.stamp = cloudHeader.stamp;
            cloudMsgTemp.header.frame_id = "vlidar_init"; // 原为/camera_init
            pubKeyPoses.publish(cloudMsgTemp);
        }

        if (pubRecentKeyFrames.getNumSubscribers() != 0)
        {
            sensor_msgs::PointCloud2 cloudMsgTemp;
            pcl::toROSMsg(*laserCloudSurfFromMapDS, cloudMsgTemp);
            cloudMsgTemp.header.stamp = cloudHeader.stamp;
            cloudMsgTemp.header.frame_id = "vlidar_init"; // 原为/camera_init
            pubRecentKeyFrames.publish(cloudMsgTemp);
        }

        if (pubRegisteredCloud.getNumSubscribers() != 0)
        {
            pcl::PointCloud<PointType>::Ptr cloudOut(new pcl::PointCloud<PointType>());
            PointTypePose thisPose6D = trans2PointTypePose(transformTobeMapped);
            *cloudOut += *transformPointCloud(laserCloudCornerLastDS, &thisPose6D);
            *cloudOut += *transformPointCloud(laserCloudSurfTotalLast, &thisPose6D);

            sensor_msgs::PointCloud2 cloudMsgTemp;
            pcl::toROSMsg(*cloudOut, cloudMsgTemp);
            cloudMsgTemp.header.stamp = cloudHeader.stamp;
            cloudMsgTemp.header.frame_id = "vlidar_init"; // 原为/camera_init
            pubRegisteredCloud.publish(cloudMsgTemp);
        }
    }

    // 9.点云清除
    void clearCloud()
    {
        laserCloudCornerFromMap->clear();
        laserCloudSurfFromMap->clear();
        laserCloudCornerFromMapDS->clear();
        laserCloudSurfFromMapDS->clear();
    }

    // 【功能函数】：

    pcl::PointCloud<PointType>::Ptr transformPointCloud(pcl::PointCloud<PointType>::Ptr cloudIn)
    {
        // 将激光雷达系的点云 转移到 世界坐标系
        // !!! DO NOT use pcl for point cloud transformation, results are not accurate
        // Reason: unkown
        pcl::PointCloud<PointType>::Ptr cloudOut(new pcl::PointCloud<PointType>());

        PointType *pointFrom;
        PointType pointTo;

        int cloudSize = cloudIn->points.size();
        cloudOut->resize(cloudSize);

        for (int i = 0; i < cloudSize; ++i)
        {
            pointFrom = &cloudIn->points[i];
            float x1 = ctYaw * pointFrom->x - stYaw * pointFrom->y;
            float y1 = stYaw * pointFrom->x + ctYaw * pointFrom->y;
            float z1 = pointFrom->z;

            float x2 = x1;
            float y2 = ctRoll * y1 - stRoll * z1;
            float z2 = stRoll * y1 + ctRoll * z1;

            pointTo.x = ctPitch * x2 + stPitch * z2 + tInX;
            pointTo.y = y2 + tInY;
            pointTo.z = -stPitch * x2 + ctPitch * z2 + tInZ;
            pointTo.intensity = pointFrom->intensity;

            cloudOut->points[i] = pointTo;
        }
        return cloudOut;
    }

    // 利用输入pose的RPY对点云进行坐标系变换，返回新的点云
    pcl::PointCloud<PointType>::Ptr transformPointCloud(pcl::PointCloud<PointType>::Ptr cloudIn, PointTypePose *transformIn)
    {
        // 将激光雷达系的点云 转移到 世界坐标系（如果transformIn是全局位姿）
        pcl::PointCloud<PointType>::Ptr cloudOut(new pcl::PointCloud<PointType>());

        PointType *pointFrom;
        PointType pointTo;

        int cloudSize = cloudIn->points.size();
        cloudOut->resize(cloudSize);

        for (int i = 0; i < cloudSize; ++i)
        {
            pointFrom = &cloudIn->points[i];
            float x1 = cos(transformIn->yaw) * pointFrom->x - sin(transformIn->yaw) * pointFrom->y;
            float y1 = sin(transformIn->yaw) * pointFrom->x + cos(transformIn->yaw) * pointFrom->y;
            float z1 = pointFrom->z;

            float x2 = x1;
            float y2 = cos(transformIn->roll) * y1 - sin(transformIn->roll) * z1;
            float z2 = sin(transformIn->roll) * y1 + cos(transformIn->roll) * z1;

            pointTo.x = cos(transformIn->pitch) * x2 + sin(transformIn->pitch) * z2 + transformIn->x;
            pointTo.y = y2 + transformIn->y;
            pointTo.z = -sin(transformIn->pitch) * x2 + cos(transformIn->pitch) * z2 + transformIn->z;
            pointTo.intensity = pointFrom->intensity;

            cloudOut->points[i] = pointTo;
        }
        return cloudOut;
    }

    void updateTransformPointCloudSinCos(PointTypePose *tIn)
    {
        ctRoll = cos(tIn->roll);
        stRoll = sin(tIn->roll);

        ctPitch = cos(tIn->pitch);
        stPitch = sin(tIn->pitch);

        ctYaw = cos(tIn->yaw);
        stYaw = sin(tIn->yaw);

        tInX = tIn->x;
        tInY = tIn->y;
        tInZ = tIn->z;
    }

    // 将  本帧、调整后、需要送去优化的、全局位姿  进行sincos化
    void updatePointAssociateToMapSinCos()
    {
        // 此时的transformTobeMapped是①的含义
        cRoll = cos(transformTobeMapped[0]);
        sRoll = sin(transformTobeMapped[0]);

        cPitch = cos(transformTobeMapped[1]);
        sPitch = sin(transformTobeMapped[1]);

        cYaw = cos(transformTobeMapped[2]);
        sYaw = sin(transformTobeMapped[2]);

        tX = transformTobeMapped[3];
        tY = transformTobeMapped[4];
        tZ = transformTobeMapped[5];
    }

    // 将本帧点 对齐在 （上帧确定的精估计的）世界坐标系下，进行初步对齐
    void pointAssociateToMap(PointType const *const pi, PointType *const po)
    {
        float x1 = cYaw * pi->x - sYaw * pi->y;
        float y1 = sYaw * pi->x + cYaw * pi->y;
        float z1 = pi->z;

        float x2 = x1;
        float y2 = cRoll * y1 - sRoll * z1;
        float z2 = sRoll * y1 + cRoll * z1;

        po->x = cPitch * x2 + sPitch * z2 + tX;
        po->y = y2 + tY;
        po->z = -sPitch * x2 + cPitch * z2 + tZ;
        po->intensity = pi->intensity;
    }

    PointTypePose trans2PointTypePose(float transformIn[])
    {
        PointTypePose thisPose6D;
        thisPose6D.x = transformIn[3];
        thisPose6D.y = transformIn[4];
        thisPose6D.z = transformIn[5];
        thisPose6D.roll = transformIn[0];
        thisPose6D.pitch = transformIn[1];
        thisPose6D.yaw = transformIn[2];
        return thisPose6D;
    }

    Pose3 pclPointTogtsamPose3(PointTypePose thisPoint)
    {
        // camera frame to lidar frame
        return Pose3(Rot3::RzRyRx(double(thisPoint.yaw), double(thisPoint.roll), double(thisPoint.pitch)),
                     Point3(double(thisPoint.z), double(thisPoint.x), double(thisPoint.y)));
    }

    Eigen::Affine3f pclPointToAffine3fCameraToLidar(PointTypePose thisPoint)
    {
        // camera frame to lidar frame
        return pcl::getTransformation(thisPoint.z, thisPoint.x, thisPoint.y, thisPoint.yaw, thisPoint.roll, thisPoint.pitch);
    }

    // 【C】main函数中的主线程
    void run()
    {
        if (newLaserCloudCornerLast && std::abs(timeLaserCloudCornerLast - timeLaserOdometry) < 0.005 &&
            newLaserCloudSurfLast && std::abs(timeLaserCloudSurfLast - timeLaserOdometry) < 0.005 &&
            newLaserCloudOutlierLast && std::abs(timeLaserCloudOutlierLast - timeLaserOdometry) < 0.005 &&
            newLaserOdometry)
        {
            newLaserCloudCornerLast = false;
            newLaserCloudSurfLast = false;
            newLaserCloudOutlierLast = false;
            newLaserOdometry = false;

            std::lock_guard<std::mutex> lock(mtx);

            // 全局姿态优化的时间判断条件：距离上次优化已经过去0.3s
            //mappingProcessInterval是0.3秒，以低频进行建图
            if (timeLaserOdometry - timeLastProcessing >= mappingProcessInterval)
            {
                std::cout<<std::endl;std::cout<<std::endl;
                timeLastProcessing = timeLaserOdometry;
                lastProcessedScanStamp = cloudHeader.stamp;

                // 1.转换到 map 坐标系下
                transformAssociateToMap();
                // 2.提取周围关键帧
                extractSurroundingKeyFrames();
                // 3.降采样
                downsampleCurrentScan();
                // 4.scan -- map 之间的优化
                scan2MapOptimization();
                // 5.关键帧保存
                saveKeyFramesAndFactor();
                // 6.位姿矫正
                correctPoses();
                // 7.发布坐标变换
                publishTF();
                // 8.发布关键帧和姿态
                publishKeyPosesAndFrames();
                // 9.点云清除
                clearCloud();
            }
        }
    }
};


int main(int argc, char **argv)
{
    ros::init(argc, argv, "lego_loam");

    ROS_INFO("\033[1;32m---->\033[0m Map Optimization Started.");

    mapOptimization MO;

    std::thread loopthread(&mapOptimization::loopClosureThread, &MO);
    std::thread visualizeMapThread(&mapOptimization::visualizeGlobalMapThread, &MO);

    ros::Rate rate(200);
    while (ros::ok())
    {
        ros::spinOnce();

        MO.run();

        rate.sleep();
    }

    loopthread.join();
    visualizeMapThread.join();

    return 0;
}
