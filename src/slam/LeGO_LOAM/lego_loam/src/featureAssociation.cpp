// IMU应用于：
// 1.对点云在一帧内的、由于车辆自身运动导致的畸变，进行矫正
// 2.对点云帧间匹配的结果（包括XYZ与PYR），再拿IMU进行优化
// 3.对本帧的特征点，在IMU帮助下，对齐到本帧end，方便下一帧拿这些“上帧”点云进行帧间匹配

#include "lego_loam/utility.h"

class FeatureAssociation
{
private:
    ros::NodeHandle nh;

    std::string imuTopic;

    ros::Subscriber subLaserCloud;
    ros::Subscriber subLaserCloudInfo;
    ros::Subscriber subOutlierCloud;
    ros::Subscriber subImu;

    ros::Publisher pubCornerPointsSharp;
    ros::Publisher pubCornerPointsLessSharp;
    ros::Publisher pubSurfPointsFlat;
    ros::Publisher pubSurfPointsLessFlat;

    // 回调函数的msg的header的time
    double timeScanCur;
    double timeNewSegmentedCloud;
    double timeNewSegmentedCloudInfo;
    double timeNewOutlierCloud;

    // 回调函数是否接收到的标志
    bool newSegmentedCloud;
    bool newSegmentedCloudInfo;
    bool newOutlierCloud;

    // 回调函数接收后msg数据的缓存
    std_msgs::Header cloudHeader;
    pcl::PointCloud<PointType>::Ptr segmentedCloud;
    pcl::PointCloud<PointType>::Ptr outlierCloud;
    cloud_msgs::cloud_info segInfo;

    pcl::PointCloud<PointType>::Ptr cornerPointsSharp;
    pcl::PointCloud<PointType>::Ptr cornerPointsLessSharp;
    pcl::PointCloud<PointType>::Ptr surfPointsFlat;
    pcl::PointCloud<PointType>::Ptr surfPointsLessFlat;

    pcl::PointCloud<PointType>::Ptr surfPointsLessFlatScan;
    pcl::PointCloud<PointType>::Ptr surfPointsLessFlatScanDS;

    pcl::VoxelGrid<PointType> downSizeFilter;

    int systemInitCount;
    bool systemInited;

    std::vector<smoothness_t> cloudSmoothness;
    float *cloudCurvature;
    int *cloudNeighborPicked;
    int *cloudLabel;

    // imu相关内容
    int imuPointerFront;
    int imuPointerLast;
    int imuPointerLastIteration;

    float imuRollStart, imuPitchStart, imuYawStart; // 本帧 第一个点时刻的 RPY(推测值)
    float cosImuRollStart, cosImuPitchStart, cosImuYawStart, sinImuRollStart, sinImuPitchStart, sinImuYawStart; // 本帧第一个点时刻的 RPY 的 cos sin
    float imuRollCur, imuPitchCur, imuYawCur; // 本帧 任一点时刻的 RPY(推测值)

    float imuVeloXStart, imuVeloYStart, imuVeloZStart; // 本帧 第一个点时刻的 、相对于程序初始时刻的（即world坐标系）、线速度
    float imuShiftXStart, imuShiftYStart, imuShiftZStart; // 本帧 第一个点时刻的、相对于程序初始时刻的（即world坐标系）、位移

    float imuVeloXCur, imuVeloYCur, imuVeloZCur; // 本帧 任一点时刻的 、相对于程序初始时刻（即world坐标系）的、线速度
    float imuShiftXCur, imuShiftYCur, imuShiftZCur; // 本帧 任一点时刻的、相对于程序初始时刻（即world坐标系）的、位移

    float imuShiftFromStartXCur, imuShiftFromStartYCur, imuShiftFromStartZCur; // 本帧 任一点相对于第一个点的（即start坐标系）、位移变化值
    float imuVeloFromStartXCur, imuVeloFromStartYCur, imuVeloFromStartZCur; // 本帧 任一点相对于第一个点的（即start坐标系）、线速度变化值

    float imuAngularRotationXCur, imuAngularRotationYCur, imuAngularRotationZCur; // 本帧第一个点的、相对于程序初始时刻的（即world坐标系）、RPY变化值
    float imuAngularRotationXLast, imuAngularRotationYLast, imuAngularRotationZLast; // 上帧第一个点的、相对于程序初始时刻的（即world坐标系）、RPY变化值
    float imuAngularFromStartX, imuAngularFromStartY, imuAngularFromStartZ; // 本帧第一点、相对于上帧第一点的（即上帧start坐标系） RPY变化值

    double imuTime[imuQueLength]; // 每一帧IMU信息的时刻
    float imuRoll[imuQueLength]; // 每一帧IMU信息的R
    float imuPitch[imuQueLength]; // 每一帧IMU信息的P
    float imuYaw[imuQueLength]; // 每一帧IMU信息的Y

    float imuAccX[imuQueLength]; // 车体坐标系下，以车辆左上前为XYZ轴，消除g影响后，记录车辆在3个方向 当前 的线加速度
    float imuAccY[imuQueLength]; // 车体坐标系下，以车辆左上前为XYZ轴，消除g影响后，记录车辆在3个方向 当前 的线加速度
    float imuAccZ[imuQueLength]; // 车体坐标系下，以车辆左上前为XYZ轴，消除g影响后，记录车辆在3个方向 当前 的线加速度

    float imuVeloX[imuQueLength]; // 东北天坐标系下，以车辆左上前LUF为XYZ轴，记录车辆在3个方向 当前时刻相对于起始时刻 的速度
    float imuVeloY[imuQueLength]; // 东北天坐标系下，以车辆左上前LUF为XYZ轴，记录车辆在3个方向 当前时刻相对于起始时刻 的速度
    float imuVeloZ[imuQueLength]; // 东北天坐标系下，以车辆左上前LUF为XYZ轴，记录车辆在3个方向 当前时刻相对于起始时刻 的速度

    float imuShiftX[imuQueLength]; // 东北天坐标系下，以车辆左上前LUF为XYZ轴，记录车辆在3个方向 当前距离起始时刻 的总位移
    float imuShiftY[imuQueLength]; // 东北天坐标系下，以车辆左上前LUF为XYZ轴，记录车辆在3个方向 当前距离起始时刻 的总位移
    float imuShiftZ[imuQueLength]; // 东北天坐标系下，以车辆左上前LUF为XYZ轴，记录车辆在3个方向 当前距离起始时刻 的总位移

    float imuAngularVeloX[imuQueLength]; // 车体坐标系下，以车辆RPY为XYZ，记录车辆在R P Y 三个角度方向的变化率，即RPY角速度
    float imuAngularVeloY[imuQueLength]; // 车体坐标系下，以车辆RPY为XYZ，记录车辆在R P Y 三个角度方向的变化率，即RPY角速度
    float imuAngularVeloZ[imuQueLength]; // 车体坐标系下，以车辆RPY为XYZ，记录车辆在R P Y 三个角度方向的变化率，即RPY角速度

    float imuAngularRotationX[imuQueLength]; // 车体坐标系下，以车辆RPY为XYZ，记录车辆在R P Y 三个方向的变化值，即 当前时刻相对于起始时刻（即world坐标系） 的RPY角度变化值
    float imuAngularRotationY[imuQueLength]; // 车体坐标系下，以车辆RPY为XYZ，记录车辆在R P Y 三个方向的变化值，即 当前时刻相对于起始时刻（即world坐标系） 的RPY角度变化值
    float imuAngularRotationZ[imuQueLength]; // 车体坐标系下，以车辆RPY为XYZ，记录车辆在R P Y 三个方向的变化值，即 当前时刻相对于起始时刻（即world坐标系） 的RPY角度变化值

    ros::Publisher pubLaserCloudCornerLast;
    ros::Publisher pubLaserCloudSurfLast;
    ros::Publisher pubLaserOdometry;
    ros::Publisher pubOutlierCloudLast;

    int skipFrameNum;
    bool systemInitedLM;

    int laserCloudCornerLastNum;
    int laserCloudSurfLastNum;

    int *pointSelCornerInd;
    float *pointSearchCornerInd1;
    float *pointSearchCornerInd2;

    int *pointSelSurfInd;
    float *pointSearchSurfInd1;
    float *pointSearchSurfInd2;
    float *pointSearchSurfInd3;

    float transformCur[6]; // 本帧start坐标系下，上一帧start的P、Y、R旋转角差值（此时[0]存储P，即LeGO-LOAM的X轴旋转量，[1]存储Y轴旋转量，[2]存储Z轴），以及本帧end坐标系下，world坐标系的平移估计（通过不断减掉（其实是反向增加）本帧1个周期的XYZ平移量差值来实现）。作用：后三位是本帧末尾到初始的平移向量，但是这个平移向量不能直接作为本帧的位姿估计，还需要通过前三位的 本帧与上帧的 旋转向量 进行坐标变换
    float transformSum[6];// 0-2：本帧末尾 到 起始位置 的PYR旋转角累计值；3-5：上帧末尾/本帧起始（ljx再三研判他是本帧起始，而非本帧末尾，与0-2不一致？？ljx迷惑） 到 起始位置 的XYZ的平移累计值

    float imuRollLast, imuPitchLast, imuYawLast;  // 本帧 任一点时刻的 RPY(推测值)。其实就是imuPitchCur的完全复制
    float imuShiftFromStartX, imuShiftFromStartY, imuShiftFromStartZ; // 本帧 任一点相对于第一个点的（即start坐标系）、位移变化值。其实就是imuShiftFromStartXCur的完全复制
    float imuVeloFromStartX, imuVeloFromStartY, imuVeloFromStartZ; // 本帧 任一点相对于第一个点的（即start坐标系）、线速度变化值。其实就是imuVeloFromStartXCur的完全复制

    pcl::PointCloud<PointType>::Ptr laserCloudCornerLast;
    pcl::PointCloud<PointType>::Ptr laserCloudSurfLast;
    pcl::PointCloud<PointType>::Ptr laserCloudOri;
    pcl::PointCloud<PointType>::Ptr coeffSel;

    pcl::KdTreeFLANN<PointType>::Ptr kdtreeCornerLast;
    pcl::KdTreeFLANN<PointType>::Ptr kdtreeSurfLast;

    std::vector<int> pointSearchInd;
    std::vector<float> pointSearchSqDis;

    PointType pointOri, pointSel, tripod1, tripod2, tripod3, pointProj, coeff;

    nav_msgs::Odometry laserOdometry;

    // tf::TransformBroadcaster tfBroadcaster;
    // tf::StampedTransform laserOdometryTrans;

    bool isDegenerate;
    cv::Mat matP;

    int frameCount;

public:
    FeatureAssociation() : nh("~")
    {
        imuTopic = nh.param<std::string>("imu_topic", "/imu");

        subLaserCloud = nh.subscribe<sensor_msgs::PointCloud2>("/segmented_cloud", 1, &FeatureAssociation::laserCloudHandler, this);            // 订阅分割之后的点云
        subLaserCloudInfo = nh.subscribe<cloud_msgs::cloud_info>("/segmented_cloud_info", 1, &FeatureAssociation::laserCloudInfoHandler, this); // 订阅的分割点云含有图像的深度信息
        subOutlierCloud = nh.subscribe<sensor_msgs::PointCloud2>("/outlier_cloud", 1, &FeatureAssociation::outlierCloudHandler, this);          // 非聚类的点
        subImu = nh.subscribe<sensor_msgs::Imu>(imuTopic, 50, &FeatureAssociation::imuHandler, this);                                           // IMU传感器的消息

        // 发布面特征点 和 边特征点
        pubCornerPointsSharp = nh.advertise<sensor_msgs::PointCloud2>("/laser_cloud_sharp", 1);
        pubCornerPointsLessSharp = nh.advertise<sensor_msgs::PointCloud2>("/laser_cloud_less_sharp", 1);
        pubSurfPointsFlat = nh.advertise<sensor_msgs::PointCloud2>("/laser_cloud_flat", 1);
        pubSurfPointsLessFlat = nh.advertise<sensor_msgs::PointCloud2>("/laser_cloud_less_flat", 1);

        pubLaserCloudCornerLast = nh.advertise<sensor_msgs::PointCloud2>("/laser_cloud_corner_last", 2);
        pubLaserCloudSurfLast = nh.advertise<sensor_msgs::PointCloud2>("/laser_cloud_surf_last", 2);
        pubOutlierCloudLast = nh.advertise<sensor_msgs::PointCloud2>("/outlier_cloud_last", 2);
        pubLaserOdometry = nh.advertise<nav_msgs::Odometry>("/laser_to_init", 5); // 原为laser_odom_to_init

        initializationValue();
    }

    void initializationValue()
    {
        cloudCurvature = new float[N_SCAN * Horizon_SCAN];
        cloudNeighborPicked = new int[N_SCAN * Horizon_SCAN];
        cloudLabel = new int[N_SCAN * Horizon_SCAN];

        pointSelCornerInd = new int[N_SCAN * Horizon_SCAN];
        pointSearchCornerInd1 = new float[N_SCAN * Horizon_SCAN];
        pointSearchCornerInd2 = new float[N_SCAN * Horizon_SCAN];

        pointSelSurfInd = new int[N_SCAN * Horizon_SCAN];
        pointSearchSurfInd1 = new float[N_SCAN * Horizon_SCAN];
        pointSearchSurfInd2 = new float[N_SCAN * Horizon_SCAN];
        pointSearchSurfInd3 = new float[N_SCAN * Horizon_SCAN];

        cloudSmoothness.resize(N_SCAN * Horizon_SCAN);

        downSizeFilter.setLeafSize(0.2, 0.2, 0.2);

        segmentedCloud.reset(new pcl::PointCloud<PointType>());
        outlierCloud.reset(new pcl::PointCloud<PointType>());

        cornerPointsSharp.reset(new pcl::PointCloud<PointType>());
        cornerPointsLessSharp.reset(new pcl::PointCloud<PointType>());
        surfPointsFlat.reset(new pcl::PointCloud<PointType>());
        surfPointsLessFlat.reset(new pcl::PointCloud<PointType>());

        surfPointsLessFlatScan.reset(new pcl::PointCloud<PointType>());
        surfPointsLessFlatScanDS.reset(new pcl::PointCloud<PointType>());

        timeScanCur = 0;
        timeNewSegmentedCloud = 0;
        timeNewSegmentedCloudInfo = 0;
        timeNewOutlierCloud = 0;

        newSegmentedCloud = false;
        newSegmentedCloudInfo = false;
        newOutlierCloud = false;

        systemInitCount = 0;
        systemInited = false;

        imuPointerFront = 0;
        imuPointerLast = -1;
        imuPointerLastIteration = 0;

        imuRollStart = 0;
        imuPitchStart = 0;
        imuYawStart = 0;
        cosImuRollStart = 0;
        cosImuPitchStart = 0;
        cosImuYawStart = 0;
        sinImuRollStart = 0;
        sinImuPitchStart = 0;
        sinImuYawStart = 0;
        imuRollCur = 0;
        imuPitchCur = 0;
        imuYawCur = 0;

        imuVeloXStart = 0;
        imuVeloYStart = 0;
        imuVeloZStart = 0;
        imuShiftXStart = 0;
        imuShiftYStart = 0;
        imuShiftZStart = 0;

        imuVeloXCur = 0;
        imuVeloYCur = 0;
        imuVeloZCur = 0;
        imuShiftXCur = 0;
        imuShiftYCur = 0;
        imuShiftZCur = 0;

        imuShiftFromStartXCur = 0;
        imuShiftFromStartYCur = 0;
        imuShiftFromStartZCur = 0;
        imuVeloFromStartXCur = 0;
        imuVeloFromStartYCur = 0;
        imuVeloFromStartZCur = 0;

        imuAngularRotationXCur = 0;
        imuAngularRotationYCur = 0;
        imuAngularRotationZCur = 0;
        imuAngularRotationXLast = 0;
        imuAngularRotationYLast = 0;
        imuAngularRotationZLast = 0;
        imuAngularFromStartX = 0;
        imuAngularFromStartY = 0;
        imuAngularFromStartZ = 0;

        for (int i = 0; i < imuQueLength; ++i)
        {
            imuTime[i] = 0;
            imuRoll[i] = 0;
            imuPitch[i] = 0;
            imuYaw[i] = 0;
            imuAccX[i] = 0;
            imuAccY[i] = 0;
            imuAccZ[i] = 0;
            imuVeloX[i] = 0;
            imuVeloY[i] = 0;
            imuVeloZ[i] = 0;
            imuShiftX[i] = 0;
            imuShiftY[i] = 0;
            imuShiftZ[i] = 0;
            imuAngularVeloX[i] = 0;
            imuAngularVeloY[i] = 0;
            imuAngularVeloZ[i] = 0;
            imuAngularRotationX[i] = 0;
            imuAngularRotationY[i] = 0;
            imuAngularRotationZ[i] = 0;
        }

        skipFrameNum = 1;

        for (int i = 0; i < 6; ++i)
        {
            transformCur[i] = 0;
            transformSum[i] = 0;
        }

        systemInitedLM = false;

        imuRollLast = 0;
        imuPitchLast = 0;
        imuYawLast = 0;
        imuShiftFromStartX = 0;
        imuShiftFromStartY = 0;
        imuShiftFromStartZ = 0;
        imuVeloFromStartX = 0;
        imuVeloFromStartY = 0;
        imuVeloFromStartZ = 0;

        laserCloudCornerLast.reset(new pcl::PointCloud<PointType>());
        laserCloudSurfLast.reset(new pcl::PointCloud<PointType>());
        laserCloudOri.reset(new pcl::PointCloud<PointType>());
        coeffSel.reset(new pcl::PointCloud<PointType>());

        kdtreeCornerLast.reset(new pcl::KdTreeFLANN<PointType>());
        kdtreeSurfLast.reset(new pcl::KdTreeFLANN<PointType>());

        laserOdometry.header.frame_id = "vodom"; // 原为camera_init
        laserOdometry.child_frame_id =  "vveh";   // 原为laser_odom

        // 粗估计的完全可以不发tf变换，尤其是在需要改成odom->veh的情况下。
        // laserOdometryTrans.frame_id_ = "vodom";      // 原为camera_init
        // laserOdometryTrans.child_frame_id_ = "vveh";// 原为laser_odom

        isDegenerate = false;
        matP = cv::Mat(6, 6, CV_32F, cv::Scalar::all(0));

        frameCount = skipFrameNum;
    }

    // 是imu回调函数里部分内容的封装
    // 将原始的在车身坐标系下的线加速度xyz通过rpy旋转，得到了在相对于东北天坐标系下LUF（这个坐标系是rpy为0的坐标系）的线加速度xyz
    void AccumulateIMUShiftAndRotation()
    {
        float roll = imuRoll[imuPointerLast];
        float pitch = imuPitch[imuPointerLast];
        float yaw = imuYaw[imuPointerLast];
        float accX = imuAccX[imuPointerLast];
        float accY = imuAccY[imuPointerLast];
        float accZ = imuAccZ[imuPointerLast];

        float x1 = cos(roll) * accX - sin(roll) * accY;
        float y1 = sin(roll) * accX + cos(roll) * accY;
        float z1 = accZ;

        float x2 = x1;
        float y2 = cos(pitch) * y1 - sin(pitch) * z1;
        float z2 = sin(pitch) * y1 + cos(pitch) * z1;

        accX = cos(yaw) * x2 + sin(yaw) * z2;
        accY = y2;
        accZ = -sin(yaw) * x2 + cos(yaw) * z2;

        const int imuPointerBack = (imuPointerLast + imuQueLength - 1) % imuQueLength;
        const double timeDiff = imuTime[imuPointerLast] - imuTime[imuPointerBack];

        // 小于时间阈值后，更新偏移量与旋转。更新imu的偏移量、速度、角速度引起的旋转
        if (timeDiff > 0.0 && timeDiff < scanPeriod)
        {
            // X = X0 + V*t + 1/2*a*t²
            imuShiftX[imuPointerLast] = imuShiftX[imuPointerBack] + imuVeloX[imuPointerBack] * timeDiff + accX * timeDiff * timeDiff / 2;
            imuShiftY[imuPointerLast] = imuShiftY[imuPointerBack] + imuVeloY[imuPointerBack] * timeDiff + accY * timeDiff * timeDiff / 2;
            imuShiftZ[imuPointerLast] = imuShiftZ[imuPointerBack] + imuVeloZ[imuPointerBack] * timeDiff + accZ * timeDiff * timeDiff / 2;

            // V = V0 + a*t
            imuVeloX[imuPointerLast] = imuVeloX[imuPointerBack] + accX * timeDiff;
            imuVeloY[imuPointerLast] = imuVeloY[imuPointerBack] + accY * timeDiff;
            imuVeloZ[imuPointerLast] = imuVeloZ[imuPointerBack] + accZ * timeDiff;

            // θ = θ0 + w*t
            imuAngularRotationX[imuPointerLast] = imuAngularRotationX[imuPointerBack] + imuAngularVeloX[imuPointerBack] * timeDiff;
            imuAngularRotationY[imuPointerLast] = imuAngularRotationY[imuPointerBack] + imuAngularVeloY[imuPointerBack] * timeDiff;
            imuAngularRotationZ[imuPointerLast] = imuAngularRotationZ[imuPointerBack] + imuAngularVeloZ[imuPointerBack] * timeDiff;
        }
        else
        {
            // 跳过不连续的时间间隔，沿用上一帧的积分状态，覆盖环形缓冲槽的旧值。
            imuShiftX[imuPointerLast] = imuShiftX[imuPointerBack];
            imuShiftY[imuPointerLast] = imuShiftY[imuPointerBack];
            imuShiftZ[imuPointerLast] = imuShiftZ[imuPointerBack];
            imuVeloX[imuPointerLast] = imuVeloX[imuPointerBack];
            imuVeloY[imuPointerLast] = imuVeloY[imuPointerBack];
            imuVeloZ[imuPointerLast] = imuVeloZ[imuPointerBack];
            imuAngularRotationX[imuPointerLast] = imuAngularRotationX[imuPointerBack];
            imuAngularRotationY[imuPointerLast] = imuAngularRotationY[imuPointerBack];
            imuAngularRotationZ[imuPointerLast] = imuAngularRotationZ[imuPointerBack];
        }
    }

    // 以下是四个回调函数，其中imu的回调函数用到了以上AccumulateIMUShiftAndRotation函数
    // 回调函数都是暂时将输出存到缓存中，imu除外
    void imuHandler(const sensor_msgs::Imu::ConstPtr &imuIn)
    {
        // 使用的IMU硬件信息：四元数/RPY姿态角+车体自身加速度信息(含g)+车体角速度

        double roll, pitch, yaw;
        tf::Quaternion orientation;
        tf::quaternionMsgToTF(imuIn->orientation, orientation); // 将 ROS的四元数 变成 tf的四元数
        tf::Matrix3x3(orientation).getRPY(roll, pitch, yaw);

        // 把FLU坐标系换成了LUF坐标系，消除了g对加速度的影响，使得acc只与车辆自身的物理加速度有关，该acc均是相对于车体的坐标系
        float accX = imuIn->linear_acceleration.y - sin(roll) * cos(pitch) * 9.81; // 向车体实际左侧的加速度，消除g对原始accY的影响。
        float accY = imuIn->linear_acceleration.z - cos(roll) * cos(pitch) * 9.81; // 向车体实际上方（而不是垂直地面向上）的加速度，消除g对原始accZ的影响。
        float accZ = imuIn->linear_acceleration.x + sin(pitch) * 9.81; // 向车头实际前方（而不是水平路面前方）的加速度，消除g对原始accX的影响。g的影响只会通过车体俯仰来实现

        imuPointerLast = (imuPointerLast + 1) % imuQueLength;

        imuTime[imuPointerLast] = ros::Time(imuIn->header.stamp).toSec();

        imuRoll[imuPointerLast] = roll;
        imuPitch[imuPointerLast] = pitch;
        imuYaw[imuPointerLast] = yaw;

        imuAccX[imuPointerLast] = accX;
        imuAccY[imuPointerLast] = accY;
        imuAccZ[imuPointerLast] = accZ;

        imuAngularVeloX[imuPointerLast] = imuIn->angular_velocity.x; // roll'
        imuAngularVeloY[imuPointerLast] = imuIn->angular_velocity.y; // pitch'
        imuAngularVeloZ[imuPointerLast] = imuIn->angular_velocity.z; // yaw的一阶导yaw'

        AccumulateIMUShiftAndRotation();
    }

    void laserCloudHandler(const sensor_msgs::PointCloud2ConstPtr &laserCloudMsg)
    {
        cloudHeader = laserCloudMsg->header;

        timeScanCur = ros::Time(cloudHeader.stamp).toSec();
        timeNewSegmentedCloud = timeScanCur;

        segmentedCloud->clear();
        pcl::fromROSMsg(*laserCloudMsg, *segmentedCloud);

        newSegmentedCloud = true;
    }

    void outlierCloudHandler(const sensor_msgs::PointCloud2ConstPtr &msgIn)
    {
        timeNewOutlierCloud = ros::Time(msgIn->header.stamp).toSec();

        outlierCloud->clear();
        pcl::fromROSMsg(*msgIn, *outlierCloud);

        newOutlierCloud = true;
    }

    void laserCloudInfoHandler(const cloud_msgs::cloud_infoConstPtr &msgIn)
    {
        timeNewSegmentedCloudInfo = ros::Time(msgIn->header.stamp).toSec();
        segInfo = *msgIn;
        newSegmentedCloudInfo = true;
    }

    // 以下是辅助函数，用于实现特定的小功能
    void updateImuRollPitchYawStartSinCos()
    {
        cosImuRollStart = cos(imuRollStart);
        cosImuPitchStart = cos(imuPitchStart);
        cosImuYawStart = cos(imuYawStart);
        sinImuRollStart = sin(imuRollStart);
        sinImuPitchStart = sin(imuPitchStart);
        sinImuYawStart = sin(imuYawStart);
    }

    
    // lego-loam源码没有启用
    void ShiftToStartIMU(float pointTime)
    {
        // 先在世界坐标系（以东北天为基准，以车辆启动时刻的左上前LUF为XYZ轴）下计算 本帧任一点 到本帧起始点 的位移差
        imuShiftFromStartXCur = imuShiftXCur - imuShiftXStart - imuVeloXStart * pointTime;
        imuShiftFromStartYCur = imuShiftYCur - imuShiftYStart - imuVeloYStart * pointTime;
        imuShiftFromStartZCur = imuShiftZCur - imuShiftZStart - imuVeloZStart * pointTime;

        float x1 = cosImuYawStart * imuShiftFromStartXCur - sinImuYawStart * imuShiftFromStartZCur;
        float y1 = imuShiftFromStartYCur;
        float z1 = sinImuYawStart * imuShiftFromStartXCur + cosImuYawStart * imuShiftFromStartZCur;

        float x2 = x1;
        float y2 = cosImuPitchStart * y1 + sinImuPitchStart * z1;
        float z2 = -sinImuPitchStart * y1 + cosImuPitchStart * z1;

        imuShiftFromStartXCur = cosImuRollStart * x2 + sinImuRollStart * y2;
        imuShiftFromStartYCur = -sinImuRollStart * x2 + cosImuRollStart * y2;
        imuShiftFromStartZCur = z2;
    }

    void VeloToStartIMU()
    {
        // 先在世界坐标系（以东北天为基准，以车辆启动时刻的左上前LUF为XYZ轴）下计算 本帧任一点 到本帧起始点 的速度差
        imuVeloFromStartXCur = imuVeloXCur - imuVeloXStart;
        imuVeloFromStartYCur = imuVeloYCur - imuVeloYStart;
        imuVeloFromStartZCur = imuVeloZCur - imuVeloZStart;

        // 然后再把速度差，对齐在 本帧第一点的 坐标系 下
            // 首先绕y轴进行旋转
            //            |cosry   0   sinry|
            // Ry =  |0           1            0|         , V = [Vx_world, Vy_world, Vz_world]           计算V*Ry*Rx*Rz
            //            |-sinry  0   cosry|
        float x1 = cosImuYawStart * imuVeloFromStartXCur - sinImuYawStart * imuVeloFromStartZCur;
        float y1 = imuVeloFromStartYCur;
        float z1 = sinImuYawStart * imuVeloFromStartXCur + cosImuYawStart * imuVeloFromStartZCur;

            // 绕当前x轴旋转(-pitch)的角度
            //           |1          0           0|
            // Rx = |0   cosrx -sinrx|
            //           |0   sinrx  cosrx|
        float x2 = x1;
        float y2 = cosImuPitchStart * y1 + sinImuPitchStart * z1;
        float z2 = -sinImuPitchStart * y1 + cosImuPitchStart * z1;
            
            // 绕当前z轴旋转(-roll)的角度
            //            |cosrz  -sinrz  0|
            //  Rz = |sinrz  cosrz    0|
            //            |0           0          1|
        imuVeloFromStartXCur = cosImuRollStart * x2 + sinImuRollStart * y2;
        imuVeloFromStartYCur = -sinImuRollStart * x2 + cosImuRollStart * y2;
        imuVeloFromStartZCur = z2;
    }

    void TransformToStartIMU(PointType *p)
    {
        // 先把任一点 从其时刻的IMU坐标系，变换到 程序启动时的IMU坐标系（即世界坐标系）
        float x1 = cos(imuRollCur) * p->x - sin(imuRollCur) * p->y;
        float y1 = sin(imuRollCur) * p->x + cos(imuRollCur) * p->y;
        float z1 = p->z;

        float x2 = x1;
        float y2 = cos(imuPitchCur) * y1 - sin(imuPitchCur) * z1;
        float z2 = sin(imuPitchCur) * y1 + cos(imuPitchCur) * z1;

        float x3 = cos(imuYawCur) * x2 + sin(imuYawCur) * z2;
        float y3 = y2;
        float z3 = -sin(imuYawCur) * x2 + cos(imuYawCur) * z2;

        // 再把该任一点，从世界坐标系，变换到 本帧第一个点的 IMU坐标系，完成点云畸变矫正
        float x4 = cosImuYawStart * x3 - sinImuYawStart * z3;
        float y4 = y3;
        float z4 = sinImuYawStart * x3 + cosImuYawStart * z3;

        float x5 = x4;
        float y5 = cosImuPitchStart * y4 + sinImuPitchStart * z4;
        float z5 = -sinImuPitchStart * y4 + cosImuPitchStart * z4;

        p->x = cosImuRollStart * x5 + sinImuRollStart * y5 + imuShiftFromStartXCur; // 首先，基础的坐标变换是因为考虑到本帧内车辆会摇晃旋转导致点云畸变
        p->y = -sinImuRollStart * x5 + cosImuRollStart * y5 + imuShiftFromStartYCur; // 其次，再额外加上位移差值是因为考虑到本帧内车辆会运动
        p->z = z5 + imuShiftFromStartZCur;
    }

    //当前点云中的点相对第一个点去除因匀速运动产生的畸变，效果相当于得到在点云扫描开始位置静止扫描得到的
    // 将本帧的 任一点 的xyz 先平移到世界坐标系（初始帧）下，然后再根据该任一点 与 本帧第一点的 旋转向量，将该任一点 扭正到 与 上帧（中，与该本帧任一点相同序列比例的 上帧该任一点处） 一致的 角度
    void TransformToStart(PointType const *const pi, PointType *const po)
    {
        // s就是relTime，为当前点云时间减去初始点云相对于帧点云时间差的比例，表示该点是该帧点云中所在序列的比例, 10就是scan周期0.1s的反补
        float s = 10 * (pi->intensity - int(pi->intensity));

        float rx = s * transformCur[0];
        float ry = s * transformCur[1];
        float rz = s * transformCur[2];
        float tx = s * transformCur[3];
        float ty = s * transformCur[4];
        float tz = s * transformCur[5];

        float x1 = cos(rz) * (pi->x - tx) + sin(rz) * (pi->y - ty);
        float y1 = -sin(rz) * (pi->x - tx) + cos(rz) * (pi->y - ty);
        float z1 = (pi->z - tz);

        float x2 = x1;
        float y2 = cos(rx) * y1 + sin(rx) * z1;
        float z2 = -sin(rx) * y1 + cos(rx) * z1;

        po->x = cos(ry) * x2 - sin(ry) * z2;
        po->y = y2;
        po->z = sin(ry) * x2 + cos(ry) * z2;
        po->intensity = pi->intensity;
    }

    // 将当前帧激光点转换至当前帧末尾时刻的、以世界（初始）为原点的、并去除imu偏差的、坐标系下
    // 函数首先根据当前激光点的相对时刻插值位姿矩阵函数首先根据当前激光点的相对时刻，将激光点转换至当前帧初始点坐标系，然后再转换至末尾点坐标系。
    // 接着再补偿imu位置误差，由于imu位置误差是当前帧终止点在初始时刻坐标系，因此先旋转到世界坐标系，再旋转至终止时刻imu坐标系。
    void TransformToEnd(PointType const *const pi, PointType *const po)
    {
        // pi里的点云是最原始的，以激光雷达扫描帧中间某时刻为坐标系的点
        float s = 10 * (pi->intensity - int(pi->intensity));

        float rx = s * transformCur[0];
        float ry = s * transformCur[1];
        float rz = s * transformCur[2];
        float tx = s * transformCur[3];
        float ty = s * transformCur[4];
        float tz = s * transformCur[5];

        // 旋转没看懂，但是平移维度的话，下面三坨变换，把点云变换到世界原点了（初始时刻的激光雷达位置就是原点）
        float x1 = cos(rz) * (pi->x - tx) + sin(rz) * (pi->y - ty);
        float y1 = -sin(rz) * (pi->x - tx) + cos(rz) * (pi->y - ty);
        float z1 = (pi->z - tz);

        float x2 = x1;
        float y2 = cos(rx) * y1 + sin(rx) * z1;
        float z2 = -sin(rx) * y1 + cos(rx) * z1;

        float x3 = cos(ry) * x2 - sin(ry) * z2;
        float y3 = y2;
        float z3 = sin(ry) * x2 + cos(ry) * z2;

        rx = transformCur[0];
        ry = transformCur[1];
        rz = transformCur[2];
        tx = transformCur[3];
        ty = transformCur[4];
        tz = transformCur[5];

        // 通过下面3行，点云原点从世界又回到了激光雷达
        float x4 = cos(ry) * x3 + sin(ry) * z3;
        float y4 = y3;
        float z4 = -sin(ry) * x3 + cos(ry) * z3;

        float x5 = x4;
        float y5 = cos(rx) * y4 - sin(rx) * z4;
        float z5 = sin(rx) * y4 + cos(rx) * z4;

        float x6 = cos(rz) * x5 - sin(rz) * y5 + tx;
        float y6 = sin(rz) * x5 + cos(rz) * y5 + ty;
        float z6 = z5 + tz;

        // 下面是用IMU来修正该点云  一帧内  的畸变（类似这个维度的修正，ljx没完全懂）
        float x7 = cosImuRollStart * (x6 - imuShiftFromStartX) - sinImuRollStart * (y6 - imuShiftFromStartY);
        float y7 = sinImuRollStart * (x6 - imuShiftFromStartX) + cosImuRollStart * (y6 - imuShiftFromStartY);
        float z7 = z6 - imuShiftFromStartZ;

        float x8 = x7;
        float y8 = cosImuPitchStart * y7 - sinImuPitchStart * z7;
        float z8 = sinImuPitchStart * y7 + cosImuPitchStart * z7;

        float x9 = cosImuYawStart * x8 + sinImuYawStart * z8;
        float y9 = y8;
        float z9 = -sinImuYawStart * x8 + cosImuYawStart * z8;

        float x10 = cos(imuYawLast) * x9 - sin(imuYawLast) * z9;
        float y10 = y9;
        float z10 = sin(imuYawLast) * x9 + cos(imuYawLast) * z9;

        float x11 = x10;
        float y11 = cos(imuPitchLast) * y10 + sin(imuPitchLast) * z10;
        float z11 = -sin(imuPitchLast) * y10 + cos(imuPitchLast) * z10;

        // 最终的点对齐在本帧的末尾的激光雷达坐标系下
        po->x = cos(imuRollLast) * x11 + sin(imuRollLast) * y11;
        po->y = -sin(imuRollLast) * x11 + cos(imuRollLast) * y11;
        po->z = z11;
        po->intensity = int(pi->intensity);
    }

    void PluginIMURotation(float bcx, float bcy, float bcz, float blx, float bly, float blz,
                           float alx, float aly, float alz, float &acx, float &acy, float &acz)
    {
        // 全局累积欧拉角
        float sbcx = sin(bcx);
        float cbcx = cos(bcx);
        float sbcy = sin(bcy);
        float cbcy = cos(bcy);
        float sbcz = sin(bcz);
        float cbcz = cos(bcz);

        // 本帧起始IMU读出的欧拉角
        float sblx = sin(blx);
        float cblx = cos(blx);
        float sbly = sin(bly);
        float cbly = cos(bly);
        float sblz = sin(blz);
        float cblz = cos(blz);

        // 本帧末尾IMU读出的欧拉角
        float salx = sin(alx);
        float calx = cos(alx);
        float saly = sin(aly);
        float caly = cos(aly);
        float salz = sin(alz);
        float calz = cos(alz);

        // 全局欧拉角*本帧起始IMU读出的欧拉角的T*本帧末尾IMU读出的欧拉角 = 最终得到 本帧终点相对于世界坐标系的欧拉角
        float srx = -sbcx * (salx * sblx + calx * caly * cblx * cbly + calx * cblx * saly * sbly) - cbcx * cbcz * (calx * saly * (cbly * sblz - cblz * sblx * sbly) - calx * caly * (sbly * sblz + cbly * cblz * sblx) + cblx * cblz * salx) - cbcx * sbcz * (calx * caly * (cblz * sbly - cbly * sblx * sblz) - calx * saly * (cbly * cblz + sblx * sbly * sblz) + cblx * salx * sblz);
        acx = -asin(srx);

        float srycrx = (cbcy * sbcz - cbcz * sbcx * sbcy) * (calx * saly * (cbly * sblz - cblz * sblx * sbly) - calx * caly * (sbly * sblz + cbly * cblz * sblx) + cblx * cblz * salx) - (cbcy * cbcz + sbcx * sbcy * sbcz) * (calx * caly * (cblz * sbly - cbly * sblx * sblz) - calx * saly * (cbly * cblz + sblx * sbly * sblz) + cblx * salx * sblz) + cbcx * sbcy * (salx * sblx + calx * caly * cblx * cbly + calx * cblx * saly * sbly);
        float crycrx = (cbcz * sbcy - cbcy * sbcx * sbcz) * (calx * caly * (cblz * sbly - cbly * sblx * sblz) - calx * saly * (cbly * cblz + sblx * sbly * sblz) + cblx * salx * sblz) - (sbcy * sbcz + cbcy * cbcz * sbcx) * (calx * saly * (cbly * sblz - cblz * sblx * sbly) - calx * caly * (sbly * sblz + cbly * cblz * sblx) + cblx * cblz * salx) + cbcx * cbcy * (salx * sblx + calx * caly * cblx * cbly + calx * cblx * saly * sbly);
        acy = atan2(srycrx / cos(acx), crycrx / cos(acx));

        float srzcrx = sbcx * (cblx * cbly * (calz * saly - caly * salx * salz) - cblx * sbly * (caly * calz + salx * saly * salz) + calx * salz * sblx) - cbcx * cbcz * ((caly * calz + salx * saly * salz) * (cbly * sblz - cblz * sblx * sbly) + (calz * saly - caly * salx * salz) * (sbly * sblz + cbly * cblz * sblx) - calx * cblx * cblz * salz) + cbcx * sbcz * ((caly * calz + salx * saly * salz) * (cbly * cblz + sblx * sbly * sblz) + (calz * saly - caly * salx * salz) * (cblz * sbly - cbly * sblx * sblz) + calx * cblx * salz * sblz);
        float crzcrx = sbcx * (cblx * sbly * (caly * salz - calz * salx * saly) - cblx * cbly * (saly * salz + caly * calz * salx) + calx * calz * sblx) + cbcx * cbcz * ((saly * salz + caly * calz * salx) * (sbly * sblz + cbly * cblz * sblx) + (caly * salz - calz * salx * saly) * (cbly * sblz - cblz * sblx * sbly) + calx * calz * cblx * cblz) - cbcx * sbcz * ((saly * salz + caly * calz * salx) * (cblz * sbly - cbly * sblx * sblz) + (caly * salz - calz * salx * saly) * (cbly * cblz + sblx * sbly * sblz) - calx * calz * cblx * sblz);
        acz = atan2(srzcrx / cos(acx), crzcrx / cos(acx));
    }

    void AccumulateRotation(float cx, float cy, float cz, float lx, float ly, float lz,
                            float &ox, float &oy, float &oz)
    {
        float srx = cos(lx) * cos(cx) * sin(ly) * sin(cz) - cos(cx) * cos(cz) * sin(lx) - cos(lx) * cos(ly) * sin(cx);
        ox = -asin(srx);

        float srycrx = sin(lx) * (cos(cy) * sin(cz) - cos(cz) * sin(cx) * sin(cy)) + cos(lx) * sin(ly) * (cos(cy) * cos(cz) + sin(cx) * sin(cy) * sin(cz)) + cos(lx) * cos(ly) * cos(cx) * sin(cy);
        float crycrx = cos(lx) * cos(ly) * cos(cx) * cos(cy) - cos(lx) * sin(ly) * (cos(cz) * sin(cy) - cos(cy) * sin(cx) * sin(cz)) - sin(lx) * (sin(cy) * sin(cz) + cos(cy) * cos(cz) * sin(cx));
        oy = atan2(srycrx / cos(ox), crycrx / cos(ox));

        float srzcrx = sin(cx) * (cos(lz) * sin(ly) - cos(ly) * sin(lx) * sin(lz)) + cos(cx) * sin(cz) * (cos(ly) * cos(lz) + sin(lx) * sin(ly) * sin(lz)) + cos(lx) * cos(cx) * cos(cz) * sin(lz);
        float crzcrx = cos(lx) * cos(lz) * cos(cx) * cos(cz) - cos(cx) * sin(cz) * (cos(ly) * sin(lz) - cos(lz) * sin(lx) * sin(ly)) - sin(cx) * (sin(ly) * sin(lz) + cos(ly) * cos(lz) * sin(lx));
        oz = atan2(srzcrx / cos(ox), crzcrx / cos(ox));
    }

    double rad2deg(double radians)
    {
        return radians * 180.0 / M_PI;
    }

    double deg2rad(double degrees)
    {
        return degrees * M_PI / 180.0;
    }

    void findCorrespondingCornerFeatures(int iterCount)
    {
        std::vector<int> mapping;
        pcl::removeNaNFromPointCloud(*cornerPointsSharp, *cornerPointsSharp, mapping); // 2024-10-30-ljx

        int cornerPointsSharpNum = cornerPointsSharp->points.size();

        for (int i = 0; i < cornerPointsSharpNum; i++)
        {
            TransformToStart(&cornerPointsSharp->points[i], &pointSel);

            if (!pcl_isfinite(pointSel.x) || !pcl_isfinite(pointSel.y) || !pcl_isfinite(pointSel.z) || !pcl_isfinite(pointSel.intensity)) // 2024-10-30-ljx necessary aft `TransformToStart`, the point may be trans-ed to bad point
            {
                // 实测确实检测到了一些NaN点
                std::cout << "fA-Corner point value: " << pointSel.x << " " << pointSel.y << " " << pointSel.z << " " << pointSel.intensity << std::endl;
                continue;
            }    

            if (iterCount % 5 == 0)
            {
                kdtreeCornerLast->nearestKSearch(pointSel, 1, pointSearchInd, pointSearchSqDis);
                int closestPointInd = -1, minPointInd2 = -1;

                if (pointSearchSqDis[0] < nearestFeatureSearchSqDist)
                {
                    closestPointInd = pointSearchInd[0];
                    int closestPointScan = int(laserCloudCornerLast->points[closestPointInd].intensity);

                    float pointSqDis, minPointSqDis2 = nearestFeatureSearchSqDist;
                    for (int j = closestPointInd + 1; j < cornerPointsSharpNum; j++)
                    {
                        if (int(laserCloudCornerLast->points[j].intensity) > closestPointScan + 2.5)
                        {
                            break;
                        }

                        pointSqDis = (laserCloudCornerLast->points[j].x - pointSel.x) *
                                         (laserCloudCornerLast->points[j].x - pointSel.x) +
                                     (laserCloudCornerLast->points[j].y - pointSel.y) *
                                         (laserCloudCornerLast->points[j].y - pointSel.y) +
                                     (laserCloudCornerLast->points[j].z - pointSel.z) *
                                         (laserCloudCornerLast->points[j].z - pointSel.z);

                        if (int(laserCloudCornerLast->points[j].intensity) > closestPointScan)
                        {
                            if (pointSqDis < minPointSqDis2)
                            {
                                minPointSqDis2 = pointSqDis;
                                minPointInd2 = j;
                            }
                        }
                    }
                    for (int j = closestPointInd - 1; j >= 0; j--)
                    {
                        if (int(laserCloudCornerLast->points[j].intensity) < closestPointScan - 2.5)
                        {
                            break;
                        }

                        pointSqDis = (laserCloudCornerLast->points[j].x - pointSel.x) *
                                         (laserCloudCornerLast->points[j].x - pointSel.x) +
                                     (laserCloudCornerLast->points[j].y - pointSel.y) *
                                         (laserCloudCornerLast->points[j].y - pointSel.y) +
                                     (laserCloudCornerLast->points[j].z - pointSel.z) *
                                         (laserCloudCornerLast->points[j].z - pointSel.z);

                        if (int(laserCloudCornerLast->points[j].intensity) < closestPointScan)
                        {
                            if (pointSqDis < minPointSqDis2)
                            {
                                minPointSqDis2 = pointSqDis;
                                minPointInd2 = j;
                            }
                        }
                    }
                }

                pointSearchCornerInd1[i] = closestPointInd;
                pointSearchCornerInd2[i] = minPointInd2;
            }

            if (pointSearchCornerInd2[i] >= 0)
            {
                tripod1 = laserCloudCornerLast->points[pointSearchCornerInd1[i]];
                tripod2 = laserCloudCornerLast->points[pointSearchCornerInd2[i]];

                // 2个点 P1(x1, y1, z1) P2(x2, y2, z2)，这2个点每5次迭代才换一次。
                float x0 = pointSel.x;
                float y0 = pointSel.y;
                float z0 = pointSel.z;
                float x1 = tripod1.x;
                float y1 = tripod1.y;
                float z1 = tripod1.z;
                float x2 = tripod2.x;
                float y2 = tripod2.y;
                float z2 = tripod2.z;

                // 先得到2点到本帧点的2个向量：n1 = (x1-x0, y1-y0, z1-z0)   n2 = (x2-x0, y2-y0, z2-z0)
                // 根据三角形公式，对△012：S = 0.5 * Dis0_12 * Length12
                // 且 S = 0.5 * | n1 × n2 |
                //                      |      i            j           k     |
                // n1×n2 =  | x1-x0   y1-y0   z1-z0  |这个3*3矩阵的行列式（工科数学分析-下-P11-向量积的坐标表示）
                //                      | x2-x0   y2-y0  z2-z0  |
                // 得 n1 × n2 = m33*i + m22*j + m11*k ，（同时也是012三点平面的法向量）
                // 即| n1 × n2 | = (m11² + m22² + m33²)^0.5 = a012
                // 由此
                // Dis0_12 = | n1 × n2 | / Length12 = a012 / l12

                float m11 = ((x0 - x1) * (y0 - y2) - (x0 - x2) * (y0 - y1));
                float m22 = ((x0 - x1) * (z0 - z2) - (x0 - x2) * (z0 - z1));
                float m33 = ((y0 - y1) * (z0 - z2) - (y0 - y2) * (z0 - z1));

                float a012 = sqrt(m11 * m11 + m22 * m22 + m33 * m33);

                float l12 = sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2) + (z1 - z2) * (z1 - z2));

                // 设向量n3 = (x1-x2, y1-y2, z1-z2)，求 n3×(n1 × n2)   = la*i + lb*j + lc*k
                float la = ((y1 - y2) * m11 + (z1 - z2) * m22) / a012 / l12;
                float lb = -((x1 - x2) * m11 - (z1 - z2) * m33) / a012 / l12;
                float lc = -((x1 - x2) * m22 + (y1 - y2) * m33) / a012 / l12;

                float ld2 = a012 / l12;  // 参考mapOptmization.cpp的 line 1126附近

                float s = 1;
                if (iterCount >= 5)
                {
                    s = 1 - 1.8 * fabs(ld2);
                }

                if (s > 0.1 && ld2 != 0)
                {
                    coeff.x = s * la;
                    coeff.y = s * lb;
                    coeff.z = s * lc;
                    coeff.intensity = s * ld2;

                    laserCloudOri->push_back(cornerPointsSharp->points[i]);
                    coeffSel->push_back(coeff); // 希望 点 到 直线 近一点，里面存的有：目标直线's垂线 的 单位向量*比例、目标距离*比例
                }
            }
        }
    }

    void findCorrespondingSurfFeatures(int iterCount)
    {
        std::vector<int> mapping;
        pcl::removeNaNFromPointCloud(*surfPointsFlat, *surfPointsFlat, mapping); // 2024-10-30-ljx

        int surfPointsFlatNum = surfPointsFlat->points.size();

        // 每一次迭代，都要遍历所有本帧面点。一共迭代25次
        for (int i = 0; i < surfPointsFlatNum; i++)
        {
            TransformToStart(&surfPointsFlat->points[i], &pointSel);

            if (!pcl_isfinite(pointSel.x) || !pcl_isfinite(pointSel.y) || !pcl_isfinite(pointSel.z) || !pcl_isfinite(pointSel.intensity)) // 2024-10-30-ljx necessary aft `TransformToStart`, the point may be trans-ed to bad point
            {
                std::cout << "fA-Surf point value: " << pointSel.x << " " << pointSel.y << " " << pointSel.z << " " << pointSel.intensity << std::endl;
                continue;
            }

            // 每隔5次才会重新找一遍最近点、次近点
            if (iterCount % 5 == 0)
            {
                // 将本帧面点任一点（变换坐标后）在上帧弱面点中找最近点。之所以用本帧面点而不是本帧弱面点，可能是考虑到算力损耗，面点∈弱面点，因此等价于本帧的弱面点降了采样去寻找最近点（ljx推测）
                kdtreeSurfLast->nearestKSearch(pointSel, 1, pointSearchInd, pointSearchSqDis);
                int closestPointInd = -1, minPointInd2 = -1, minPointInd3 = -1;

                if (pointSearchSqDis[0] < nearestFeatureSearchSqDist)
                {
                    closestPointInd = pointSearchInd[0]; // 该本帧任一点（变换坐标后）所找到的上帧中的最近点的ID。
                    int closestPointScan = int(laserCloudSurfLast->points[closestPointInd].intensity);

                    float pointSqDis, minPointSqDis2 = nearestFeatureSearchSqDist, minPointSqDis3 = nearestFeatureSearchSqDist;
                    for (int j = closestPointInd + 1; j < surfPointsFlatNum; j++) // 从最近点往后找，不超过2根线以内
                    {
                        if (int(laserCloudSurfLast->points[j].intensity) > closestPointScan + 2.5)
                        {
                            break;
                        }

                        pointSqDis = (laserCloudSurfLast->points[j].x - pointSel.x) *
                                         (laserCloudSurfLast->points[j].x - pointSel.x) +
                                     (laserCloudSurfLast->points[j].y - pointSel.y) *
                                         (laserCloudSurfLast->points[j].y - pointSel.y) +
                                     (laserCloudSurfLast->points[j].z - pointSel.z) *
                                         (laserCloudSurfLast->points[j].z - pointSel.z);

                        if (int(laserCloudSurfLast->points[j].intensity) <= closestPointScan) // 在本根线上找一个次近点
                        {
                            if (pointSqDis < minPointSqDis2)
                            {
                                minPointSqDis2 = pointSqDis;
                                minPointInd2 = j;
                            }
                        }
                        else
                        {
                            if (pointSqDis < minPointSqDis3) // 在临近线束上找第二个次近点
                            {
                                minPointSqDis3 = pointSqDis;
                                minPointInd3 = j;
                            }
                        }
                    }

                    for (int j = closestPointInd - 1; j >= 0; j--)
                    {
                        if (int(laserCloudSurfLast->points[j].intensity) < closestPointScan - 2.5)
                        {
                            break;
                        }

                        pointSqDis = (laserCloudSurfLast->points[j].x - pointSel.x) *
                                         (laserCloudSurfLast->points[j].x - pointSel.x) +
                                     (laserCloudSurfLast->points[j].y - pointSel.y) *
                                         (laserCloudSurfLast->points[j].y - pointSel.y) +
                                     (laserCloudSurfLast->points[j].z - pointSel.z) *
                                         (laserCloudSurfLast->points[j].z - pointSel.z);

                        if (int(laserCloudSurfLast->points[j].intensity) >= closestPointScan)
                        {
                            if (pointSqDis < minPointSqDis2)
                            {
                                minPointSqDis2 = pointSqDis;
                                minPointInd2 = j;
                            }
                        }
                        else
                        {
                            if (pointSqDis < minPointSqDis3)
                            {
                                minPointSqDis3 = pointSqDis;
                                minPointInd3 = j;
                            }
                        }
                    }
                }

                pointSearchSurfInd1[i] = closestPointInd; // 最近点
                pointSearchSurfInd2[i] = minPointInd2; // 同线束次近点
                pointSearchSurfInd3[i] = minPointInd3; // 相邻线束次近点
            }

            // 每一次都会执行下述if
            if (pointSearchSurfInd2[i] >= 0 && pointSearchSurfInd3[i] >= 0) // 如果次近点们都找到了
            {
                // 三个点 P1(x1, y1, z1) P2(x2, y2, z2)  P3(x3, y3, z3)，这3个点每5次迭代才换一次。
                tripod1 = laserCloudSurfLast->points[pointSearchSurfInd1[i]];
                tripod2 = laserCloudSurfLast->points[pointSearchSurfInd2[i]];
                tripod3 = laserCloudSurfLast->points[pointSearchSurfInd3[i]];

                // 先得到3点间任意2个向量：n1 = (x2-x1, y2-y1, z2-z1)   n2 = (x3-x1, y3-y1, z3-z1)
                //                                                              |      i            j           k     |
                // n1×n2=n_平面，即 n_平面 =  | x2-x1  y2-y1  z2-z1 |这个3*3矩阵的行列式（工科数学分析-下-P11-向量积的坐标表示）
                //                                                              | x3-x1  y3-y1  z3-z1 |
                // n_平面 = pa*i + pb*j + pc*k，n_平面为3点平面的法向量，pa pb pc是该法向量在XYZ轴的分量
                // 根据空间平面的一般方程：Ax+By+Cz+D = 0，此时还差一个常数项D。因此直接将P1带入，求得常数项pd。
                float pa = (tripod2.y - tripod1.y) * (tripod3.z - tripod1.z) - (tripod3.y - tripod1.y) * (tripod2.z - tripod1.z);
                float pb = (tripod2.z - tripod1.z) * (tripod3.x - tripod1.x) - (tripod3.z - tripod1.z) * (tripod2.x - tripod1.x);
                float pc = (tripod2.x - tripod1.x) * (tripod3.y - tripod1.y) - (tripod3.x - tripod1.x) * (tripod2.y - tripod1.y);
                float pd = -(pa * tripod1.x + pb * tripod1.y + pc * tripod1.z);

                float ps = sqrt(pa * pa + pb * pb + pc * pc);

                // 归一化
                pa /= ps;
                pb /= ps;
                pc /= ps;
                pd /= ps;

                // 求本帧面点 到 上帧3弱面点平面 的 有符号距离 pd2
                // 点P0(x0, y0, z0)到平面Ax+By+Cz+D = 0的距离公式：
                // d = | A*x0 + B*y0 + C*z0 + D| / (A² + B² + C²)，而上述A B C D已经归一化，所以可以简化为：
                // d = | A*x0 + B*y0 + C*z0 + D|
                float pd2 = pa * pointSel.x + pb * pointSel.y + pc * pointSel.z + pd;

                float s = 1;
                // 保护前5帧，前5帧直接保送进行pushback
                if (iterCount >= 5)
                {
                    s = 1 - 1.8 * fabs(pd2) / sqrt(sqrt(pointSel.x * pointSel.x + pointSel.y * pointSel.y + pointSel.z * pointSel.z));
                }

                if (s > 0.1 && pd2 != 0) // s足够大（pd2够小） 且 点在平面外
                {
                    coeff.x = s * pa;
                    coeff.y = s * pb;
                    coeff.z = s * pc;
                    coeff.intensity = s * pd2;

                    laserCloudOri->push_back(surfPointsFlat->points[i]); // 生成了可用系数 的 本帧面点
                    coeffSel->push_back(coeff);  // 希望 点 到 平面 近一点，里面存的有：目标平面's垂线 的 单位向量*比例、目标距离*比例
                }
            }
        }
    }

    bool calculateTransformationSurf(int iterCount)
    {
        // 20240820：ljx决定先不看这一部分的优化细节。
        // 面点基本是地面点，因此只优化俯仰角，横滚角以及高度，优化yaw、x、y没有意义。
        int pointSelNum = laserCloudOri->points.size();

        cv::Mat matA(pointSelNum, 3, CV_32F, cv::Scalar::all(0));
        cv::Mat matAt(3, pointSelNum, CV_32F, cv::Scalar::all(0));
        cv::Mat matAtA(3, 3, CV_32F, cv::Scalar::all(0));
        cv::Mat matB(pointSelNum, 1, CV_32F, cv::Scalar::all(0));
        cv::Mat matAtB(3, 1, CV_32F, cv::Scalar::all(0));
        cv::Mat matX(3, 1, CV_32F, cv::Scalar::all(0));

        float srx = sin(transformCur[0]);
        float crx = cos(transformCur[0]);
        float sry = sin(transformCur[1]);
        float cry = cos(transformCur[1]);
        float srz = sin(transformCur[2]);
        float crz = cos(transformCur[2]);
        float tx = transformCur[3];
        float ty = transformCur[4];
        float tz = transformCur[5];

        float a1 = crx * sry * srz;
        float a2 = crx * crz * sry;
        float a3 = srx * sry;
        float a4 = tx * a1 - ty * a2 - tz * a3;
        float a5 = srx * srz;
        float a6 = crz * srx;
        float a7 = ty * a6 - tz * crx - tx * a5;
        float a8 = crx * cry * srz;
        float a9 = crx * cry * crz;
        float a10 = cry * srx;
        float a11 = tz * a10 + ty * a9 - tx * a8;

        float b1 = -crz * sry - cry * srx * srz;
        float b2 = cry * crz * srx - sry * srz;
        float b5 = cry * crz - srx * sry * srz;
        float b6 = cry * srz + crz * srx * sry;

        float c1 = -b6;
        float c2 = b5;
        float c3 = tx * b6 - ty * b5;
        float c4 = -crx * crz;
        float c5 = crx * srz;
        float c6 = ty * c5 + tx * -c4;
        float c7 = b2;
        float c8 = -b1;
        float c9 = tx * -b2 - ty * -b1;

        for (int i = 0; i < pointSelNum; i++)
        {

            pointOri = laserCloudOri->points[i];
            coeff = coeffSel->points[i];

            float arx = (-a1 * pointOri.x + a2 * pointOri.y + a3 * pointOri.z + a4) * coeff.x + (a5 * pointOri.x - a6 * pointOri.y + crx * pointOri.z + a7) * coeff.y + (a8 * pointOri.x - a9 * pointOri.y - a10 * pointOri.z + a11) * coeff.z;

            float arz = (c1 * pointOri.x + c2 * pointOri.y + c3) * coeff.x + (c4 * pointOri.x - c5 * pointOri.y + c6) * coeff.y + (c7 * pointOri.x + c8 * pointOri.y + c9) * coeff.z;

            float aty = -b6 * coeff.x + c4 * coeff.y + b2 * coeff.z;

            float d2 = coeff.intensity;

            matA.at<float>(i, 0) = arx;
            matA.at<float>(i, 1) = arz;
            matA.at<float>(i, 2) = aty;
            matB.at<float>(i, 0) = -0.05 * d2;
        }

        cv::transpose(matA, matAt);
        matAtA = matAt * matA;
        matAtB = matAt * matB;
        cv::solve(matAtA, matAtB, matX, cv::DECOMP_QR);

        if (iterCount == 0)
        {
            cv::Mat matE(1, 3, CV_32F, cv::Scalar::all(0));
            cv::Mat matV(3, 3, CV_32F, cv::Scalar::all(0));
            cv::Mat matV2(3, 3, CV_32F, cv::Scalar::all(0));

            cv::eigen(matAtA, matE, matV);
            matV.copyTo(matV2);

            isDegenerate = false;
            float eignThre[3] = {10, 10, 10};
            for (int i = 2; i >= 0; i--)
            {
                if (matE.at<float>(0, i) < eignThre[i])
                {
                    for (int j = 0; j < 3; j++)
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
            cv::Mat matX2(3, 1, CV_32F, cv::Scalar::all(0));
            matX.copyTo(matX2);
            matX = matP * matX2;
        }

        transformCur[0] += matX.at<float>(0, 0);
        transformCur[2] += matX.at<float>(1, 0);
        transformCur[4] += matX.at<float>(2, 0);

        for (int i = 0; i < 6; i++)
        {
            if (isnan(transformCur[i]))
                transformCur[i] = 0;
        }

        float deltaR = sqrt(
            pow(rad2deg(matX.at<float>(0, 0)), 2) +
            pow(rad2deg(matX.at<float>(1, 0)), 2));
        float deltaT = sqrt(
            pow(matX.at<float>(2, 0) * 100, 2));

        if (deltaR < 0.1 && deltaT < 0.1)
        {
            return false;
        }
        return true;
    }

    bool calculateTransformationCorner(int iterCount)
    {

        int pointSelNum = laserCloudOri->points.size();

        cv::Mat matA(pointSelNum, 3, CV_32F, cv::Scalar::all(0));
        cv::Mat matAt(3, pointSelNum, CV_32F, cv::Scalar::all(0));
        cv::Mat matAtA(3, 3, CV_32F, cv::Scalar::all(0));
        cv::Mat matB(pointSelNum, 1, CV_32F, cv::Scalar::all(0));
        cv::Mat matAtB(3, 1, CV_32F, cv::Scalar::all(0));
        cv::Mat matX(3, 1, CV_32F, cv::Scalar::all(0));

        float srx = sin(transformCur[0]);
        float crx = cos(transformCur[0]);
        float sry = sin(transformCur[1]);
        float cry = cos(transformCur[1]);
        float srz = sin(transformCur[2]);
        float crz = cos(transformCur[2]);
        float tx = transformCur[3];
        float ty = transformCur[4];
        float tz = transformCur[5];

        float b1 = -crz * sry - cry * srx * srz;
        float b2 = cry * crz * srx - sry * srz;
        float b3 = crx * cry;
        float b4 = tx * -b1 + ty * -b2 + tz * b3;
        float b5 = cry * crz - srx * sry * srz;
        float b6 = cry * srz + crz * srx * sry;
        float b7 = crx * sry;
        float b8 = tz * b7 - ty * b6 - tx * b5;

        float c5 = crx * srz;

        for (int i = 0; i < pointSelNum; i++)
        {

            pointOri = laserCloudOri->points[i];
            coeff = coeffSel->points[i];

            float ary = (b1 * pointOri.x + b2 * pointOri.y - b3 * pointOri.z + b4) * coeff.x + (b5 * pointOri.x + b6 * pointOri.y - b7 * pointOri.z + b8) * coeff.z;

            float atx = -b5 * coeff.x + c5 * coeff.y + b1 * coeff.z;

            float atz = b7 * coeff.x - srx * coeff.y - b3 * coeff.z;

            float d2 = coeff.intensity;

            matA.at<float>(i, 0) = ary;
            matA.at<float>(i, 1) = atx;
            matA.at<float>(i, 2) = atz;
            matB.at<float>(i, 0) = -0.05 * d2;
        }

        cv::transpose(matA, matAt);
        matAtA = matAt * matA;
        matAtB = matAt * matB;
        cv::solve(matAtA, matAtB, matX, cv::DECOMP_QR);

        if (iterCount == 0)
        {
            cv::Mat matE(1, 3, CV_32F, cv::Scalar::all(0));
            cv::Mat matV(3, 3, CV_32F, cv::Scalar::all(0));
            cv::Mat matV2(3, 3, CV_32F, cv::Scalar::all(0));

            cv::eigen(matAtA, matE, matV);
            matV.copyTo(matV2);

            isDegenerate = false;
            float eignThre[3] = {10, 10, 10};
            for (int i = 2; i >= 0; i--)
            {
                if (matE.at<float>(0, i) < eignThre[i])
                {
                    for (int j = 0; j < 3; j++)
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
            cv::Mat matX2(3, 1, CV_32F, cv::Scalar::all(0));
            matX.copyTo(matX2);
            matX = matP * matX2;
        }

        transformCur[1] += matX.at<float>(0, 0);
        transformCur[3] += matX.at<float>(1, 0);
        transformCur[5] += matX.at<float>(2, 0);

        for (int i = 0; i < 6; i++)
        {
            if (isnan(transformCur[i]))
                transformCur[i] = 0;
        }

        float deltaR = sqrt(
            pow(rad2deg(matX.at<float>(0, 0)), 2));
        float deltaT = sqrt(
            pow(matX.at<float>(1, 0) * 100, 2) +
            pow(matX.at<float>(2, 0) * 100, 2));

        if (deltaR < 0.1 && deltaT < 0.1)
        {
            return false;
        }
        return true;
    }

    // 没用到!
    bool calculateTransformation(int iterCount)
    {

        int pointSelNum = laserCloudOri->points.size();

        cv::Mat matA(pointSelNum, 6, CV_32F, cv::Scalar::all(0));
        cv::Mat matAt(6, pointSelNum, CV_32F, cv::Scalar::all(0));
        cv::Mat matAtA(6, 6, CV_32F, cv::Scalar::all(0));
        cv::Mat matB(pointSelNum, 1, CV_32F, cv::Scalar::all(0));
        cv::Mat matAtB(6, 1, CV_32F, cv::Scalar::all(0));
        cv::Mat matX(6, 1, CV_32F, cv::Scalar::all(0));

        float srx = sin(transformCur[0]);
        float crx = cos(transformCur[0]);
        float sry = sin(transformCur[1]);
        float cry = cos(transformCur[1]);
        float srz = sin(transformCur[2]);
        float crz = cos(transformCur[2]);
        float tx = transformCur[3];
        float ty = transformCur[4];
        float tz = transformCur[5];

        float a1 = crx * sry * srz;
        float a2 = crx * crz * sry;
        float a3 = srx * sry;
        float a4 = tx * a1 - ty * a2 - tz * a3;
        float a5 = srx * srz;
        float a6 = crz * srx;
        float a7 = ty * a6 - tz * crx - tx * a5;
        float a8 = crx * cry * srz;
        float a9 = crx * cry * crz;
        float a10 = cry * srx;
        float a11 = tz * a10 + ty * a9 - tx * a8;

        float b1 = -crz * sry - cry * srx * srz;
        float b2 = cry * crz * srx - sry * srz;
        float b3 = crx * cry;
        float b4 = tx * -b1 + ty * -b2 + tz * b3;
        float b5 = cry * crz - srx * sry * srz;
        float b6 = cry * srz + crz * srx * sry;
        float b7 = crx * sry;
        float b8 = tz * b7 - ty * b6 - tx * b5;

        float c1 = -b6;
        float c2 = b5;
        float c3 = tx * b6 - ty * b5;
        float c4 = -crx * crz;
        float c5 = crx * srz;
        float c6 = ty * c5 + tx * -c4;
        float c7 = b2;
        float c8 = -b1;
        float c9 = tx * -b2 - ty * -b1;

        for (int i = 0; i < pointSelNum; i++)
        {

            pointOri = laserCloudOri->points[i];
            coeff = coeffSel->points[i];

            float arx = (-a1 * pointOri.x + a2 * pointOri.y + a3 * pointOri.z + a4) * coeff.x + (a5 * pointOri.x - a6 * pointOri.y + crx * pointOri.z + a7) * coeff.y + (a8 * pointOri.x - a9 * pointOri.y - a10 * pointOri.z + a11) * coeff.z;

            float ary = (b1 * pointOri.x + b2 * pointOri.y - b3 * pointOri.z + b4) * coeff.x + (b5 * pointOri.x + b6 * pointOri.y - b7 * pointOri.z + b8) * coeff.z;

            float arz = (c1 * pointOri.x + c2 * pointOri.y + c3) * coeff.x + (c4 * pointOri.x - c5 * pointOri.y + c6) * coeff.y + (c7 * pointOri.x + c8 * pointOri.y + c9) * coeff.z;

            float atx = -b5 * coeff.x + c5 * coeff.y + b1 * coeff.z;

            float aty = -b6 * coeff.x + c4 * coeff.y + b2 * coeff.z;

            float atz = b7 * coeff.x - srx * coeff.y - b3 * coeff.z;

            float d2 = coeff.intensity;

            matA.at<float>(i, 0) = arx;
            matA.at<float>(i, 1) = ary;
            matA.at<float>(i, 2) = arz;
            matA.at<float>(i, 3) = atx;
            matA.at<float>(i, 4) = aty;
            matA.at<float>(i, 5) = atz;
            matB.at<float>(i, 0) = -0.05 * d2;
        }

        cv::transpose(matA, matAt);
        matAtA = matAt * matA;
        matAtB = matAt * matB;
        cv::solve(matAtA, matAtB, matX, cv::DECOMP_QR);

        if (iterCount == 0)
        {
            cv::Mat matE(1, 6, CV_32F, cv::Scalar::all(0));
            cv::Mat matV(6, 6, CV_32F, cv::Scalar::all(0));
            cv::Mat matV2(6, 6, CV_32F, cv::Scalar::all(0));

            cv::eigen(matAtA, matE, matV);
            matV.copyTo(matV2);

            isDegenerate = false;
            float eignThre[6] = {10, 10, 10, 10, 10, 10};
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

        transformCur[0] += matX.at<float>(0, 0);
        transformCur[1] += matX.at<float>(1, 0);
        transformCur[2] += matX.at<float>(2, 0);
        transformCur[3] += matX.at<float>(3, 0);
        transformCur[4] += matX.at<float>(4, 0);
        transformCur[5] += matX.at<float>(5, 0);

        for (int i = 0; i < 6; i++)
        {
            if (isnan(transformCur[i]))
                transformCur[i] = 0;
        }

        float deltaR = sqrt(
            pow(rad2deg(matX.at<float>(0, 0)), 2) +
            pow(rad2deg(matX.at<float>(1, 0)), 2) +
            pow(rad2deg(matX.at<float>(2, 0)), 2));
        float deltaT = sqrt(
            pow(matX.at<float>(3, 0) * 100, 2) +
            pow(matX.at<float>(4, 0) * 100, 2) +
            pow(matX.at<float>(5, 0) * 100, 2));

        if (deltaR < 0.1 && deltaT < 0.1)
        {
            return false;
        }
        return true;
    }

    // 1.1 去除运动畸变
    // 其实是把(k，k+1)时刻扫描到的激光雷达点投影(统一)至k时刻，就是那个间隔为0.1s的扫描的起始时刻，
    // 但是是否应该投影至起始时刻有待商榷，所有校正的点都放到了segmentedCloud中，之后计算粗糙度，标记阻塞点，提取特征三步操作等都是使用其中的数据
    void adjustDistortion()
    {
        bool halfPassed = false;
        int cloudSize = segmentedCloud->points.size();

        PointType point;

        for (int i = 0; i < cloudSize; i++)
        {
            point.x = segmentedCloud->points[i].y; // 旋转xyz -> yzx
            point.y = segmentedCloud->points[i].z;
            point.z = segmentedCloud->points[i].x;

            float ori = -atan2(point.x, point.z);
            if (!halfPassed)
            {
                if (ori < segInfo.start_orientation - M_PI / 2)
                    ori += 2 * M_PI;
                else if (ori > segInfo.start_orientation + M_PI * 3 / 2)
                    ori -= 2 * M_PI;

                if (ori - segInfo.start_orientation > M_PI)
                    halfPassed = true;
            }
            else
            {
                ori += 2 * M_PI;

                if (ori < segInfo.end_orientation - M_PI * 3 / 2)
                    ori += 2 * M_PI;
                else if (ori > segInfo.end_orientation + M_PI / 2)
                    ori -= 2 * M_PI;
            }

            float relTime = (ori - segInfo.start_orientation) / segInfo.orientation_diff; // 当前点在本帧扫描的一圈点里，排位的比例
            point.intensity = int(segmentedCloud->points[i].intensity) + scanPeriod * relTime; // 前者：整数为第几根线，小数∈[0,0.1800)为这根线第几个点；后者：本帧扫描到该点的时间∈[0,0.100)

            if (imuPointerLast >= 0)
            {
                float pointTime = relTime * scanPeriod;
                imuPointerFront = imuPointerLastIteration;
                while (imuPointerFront != imuPointerLast)
                { 
                    // 想找到IMU时间 比 该点扫描的世界时间 刚刚大 的第一个IMU数据，即想要寻得：比该点 新 的第一个IMU数据。
                    if (timeScanCur + pointTime < imuTime[imuPointerFront])
                        break;
                    imuPointerFront = (imuPointerFront + 1) % imuQueLength;
                }

                // 不幸的，没找到略新的IMU数据，该点比所有的IMU数据都要新，没法插值精确了，只好用最新的IMU将就一下
                if (timeScanCur + pointTime > imuTime[imuPointerFront])
                {
                    imuRollCur = imuRoll[imuPointerFront];
                    imuPitchCur = imuPitch[imuPointerFront];
                    imuYawCur = imuYaw[imuPointerFront];

                    imuVeloXCur = imuVeloX[imuPointerFront];
                    imuVeloYCur = imuVeloY[imuPointerFront];
                    imuVeloZCur = imuVeloZ[imuPointerFront];

                    imuShiftXCur = imuShiftX[imuPointerFront];
                    imuShiftYCur = imuShiftY[imuPointerFront];
                    imuShiftZCur = imuShiftZ[imuPointerFront];
                }
                // 幸运的，找到了，那么说明该点是在2帧IMU之间采集的，可以用该点的时间前后2帧的IMU数据插值出较为精确的、可以代表该点时刻的 IMU数据
                else
                {
                    int imuPointerBack = (imuPointerFront + imuQueLength - 1) % imuQueLength;  // front的上一个IMU数据点
                    float ratioFront = (timeScanCur + pointTime - imuTime[imuPointerBack]) / (imuTime[imuPointerFront] - imuTime[imuPointerBack]);
                    float ratioBack = (imuTime[imuPointerFront] - timeScanCur - pointTime) / (imuTime[imuPointerFront] - imuTime[imuPointerBack]);

                    imuRollCur = imuRoll[imuPointerFront] * ratioFront + imuRoll[imuPointerBack] * ratioBack;
                    imuPitchCur = imuPitch[imuPointerFront] * ratioFront + imuPitch[imuPointerBack] * ratioBack;
                    if (imuYaw[imuPointerFront] - imuYaw[imuPointerBack] > M_PI)
                    {
                        imuYawCur = imuYaw[imuPointerFront] * ratioFront + (imuYaw[imuPointerBack] + 2 * M_PI) * ratioBack;
                    }
                    else if (imuYaw[imuPointerFront] - imuYaw[imuPointerBack] < -M_PI)
                    {
                        imuYawCur = imuYaw[imuPointerFront] * ratioFront + (imuYaw[imuPointerBack] - 2 * M_PI) * ratioBack;
                    }
                    else
                    {
                        imuYawCur = imuYaw[imuPointerFront] * ratioFront + imuYaw[imuPointerBack] * ratioBack;
                    }

                    imuVeloXCur = imuVeloX[imuPointerFront] * ratioFront + imuVeloX[imuPointerBack] * ratioBack;
                    imuVeloYCur = imuVeloY[imuPointerFront] * ratioFront + imuVeloY[imuPointerBack] * ratioBack;
                    imuVeloZCur = imuVeloZ[imuPointerFront] * ratioFront + imuVeloZ[imuPointerBack] * ratioBack;

                    imuShiftXCur = imuShiftX[imuPointerFront] * ratioFront + imuShiftX[imuPointerBack] * ratioBack;
                    imuShiftYCur = imuShiftY[imuPointerFront] * ratioFront + imuShiftY[imuPointerBack] * ratioBack;
                    imuShiftZCur = imuShiftZ[imuPointerFront] * ratioFront + imuShiftZ[imuPointerBack] * ratioBack;
                }

                // 
                // 对于本帧第一个点
                if (i == 0)
                {
                    // 记录本帧第一个点时刻的 RPY、相对于程序初始时刻的线速度、相对于程序初始时刻的位移、相对于程序初始时刻的RPY变化值
                    imuRollStart = imuRollCur;
                    imuPitchStart = imuPitchCur;
                    imuYawStart = imuYawCur;

                    imuVeloXStart = imuVeloXCur;
                    imuVeloYStart = imuVeloYCur;
                    imuVeloZStart = imuVeloZCur;

                    imuShiftXStart = imuShiftXCur;
                    imuShiftYStart = imuShiftYCur;
                    imuShiftZStart = imuShiftZCur;

                    if (timeScanCur + pointTime > imuTime[imuPointerFront])
                    {
                        imuAngularRotationXCur = imuAngularRotationX[imuPointerFront];
                        imuAngularRotationYCur = imuAngularRotationY[imuPointerFront];
                        imuAngularRotationZCur = imuAngularRotationZ[imuPointerFront];
                    }
                    else
                    {
                        int imuPointerBack = (imuPointerFront + imuQueLength - 1) % imuQueLength;
                        float ratioFront = (timeScanCur + pointTime - imuTime[imuPointerBack]) / (imuTime[imuPointerFront] - imuTime[imuPointerBack]);
                        float ratioBack = (imuTime[imuPointerFront] - timeScanCur - pointTime) / (imuTime[imuPointerFront] - imuTime[imuPointerBack]);
                        imuAngularRotationXCur = imuAngularRotationX[imuPointerFront] * ratioFront + imuAngularRotationX[imuPointerBack] * ratioBack;
                        imuAngularRotationYCur = imuAngularRotationY[imuPointerFront] * ratioFront + imuAngularRotationY[imuPointerBack] * ratioBack;
                        imuAngularRotationZCur = imuAngularRotationZ[imuPointerFront] * ratioFront + imuAngularRotationZ[imuPointerBack] * ratioBack;
                    }

                    imuAngularFromStartX = imuAngularRotationXCur - imuAngularRotationXLast; 
                    imuAngularFromStartY = imuAngularRotationYCur - imuAngularRotationYLast;
                    imuAngularFromStartZ = imuAngularRotationZCur - imuAngularRotationZLast;

                    imuAngularRotationXLast = imuAngularRotationXCur;
                    imuAngularRotationYLast = imuAngularRotationYCur;
                    imuAngularRotationZLast = imuAngularRotationZCur;

                    updateImuRollPitchYawStartSinCos();
                }
                else
                {
                    // ShiftToStartIMU(pointTime);  // lego-loam源码没有启用该函数，为什么？
                    VeloToStartIMU();
                    TransformToStartIMU(&point); // 执行点云畸变矫正
                }
            }
            segmentedCloud->points[i] = point;
        }

        imuPointerLastIteration = imuPointerLast;
    }

    // 1.2 计算曲率
    void calculateSmoothness()
    {
        int cloudSize = segmentedCloud->points.size();
        for (int i = 5; i < cloudSize - 5; i++)
        {
            // segmented_cloud_range是对应的点到激光雷达原点的距离
            float diffRange = segInfo.segmented_cloud_range[i - 5] + segInfo.segmented_cloud_range[i - 4] + segInfo.segmented_cloud_range[i - 3] + segInfo.segmented_cloud_range[i - 2] + segInfo.segmented_cloud_range[i - 1] - segInfo.segmented_cloud_range[i] * 10 + segInfo.segmented_cloud_range[i + 1] + segInfo.segmented_cloud_range[i + 2] + segInfo.segmented_cloud_range[i + 3] + segInfo.segmented_cloud_range[i + 4] + segInfo.segmented_cloud_range[i + 5];

            cloudCurvature[i] = diffRange * diffRange;

            cloudNeighborPicked[i] = 0;
            cloudLabel[i] = 0;

            cloudSmoothness[i].value = cloudCurvature[i];
            cloudSmoothness[i].ind = i;
        }
    }

    // 1.3 标记出远点和离散点
    // 此处标记的瑕疵点，更多就是遮挡点了，而在此处被标记的点将不会被纳入到特征点的提取中。
    void markOccludedPoints()
    {
        int cloudSize = segmentedCloud->points.size();

        for (int i = 5; i < cloudSize - 6; ++i)
        {
            float depth1 = segInfo.segmented_cloud_range[i];
            float depth2 = segInfo.segmented_cloud_range[i + 1];
            int columnDiff = std::abs(int(segInfo.segmented_cloud_col_ind[i + 1] - segInfo.segmented_cloud_col_ind[i]));

            if (columnDiff < 10)
            {
                // 如果当前点和周围点的距离过大 就标记为 1
                if (depth1 - depth2 > 0.3)
                {
                    cloudNeighborPicked[i - 5] = 1;
                    cloudNeighborPicked[i - 4] = 1;
                    cloudNeighborPicked[i - 3] = 1;
                    cloudNeighborPicked[i - 2] = 1;
                    cloudNeighborPicked[i - 1] = 1;
                    cloudNeighborPicked[i] = 1;
                }
                else if (depth2 - depth1 > 0.3)
                {
                    cloudNeighborPicked[i + 1] = 1;
                    cloudNeighborPicked[i + 2] = 1;
                    cloudNeighborPicked[i + 3] = 1;
                    cloudNeighborPicked[i + 4] = 1;
                    cloudNeighborPicked[i + 5] = 1;
                    cloudNeighborPicked[i + 6] = 1;
                }
            }

            float diff1 = std::abs(float(segInfo.segmented_cloud_range[i - 1] - segInfo.segmented_cloud_range[i]));
            float diff2 = std::abs(float(segInfo.segmented_cloud_range[i + 1] - segInfo.segmented_cloud_range[i]));

            // 如果一个点突变很远，则也被标记成 1
            if (diff1 > 0.02 * segInfo.segmented_cloud_range[i] && diff2 > 0.02 * segInfo.segmented_cloud_range[i])
                cloudNeighborPicked[i] = 1;
        }
    }

    // 1.4 特征提取
    // ​ 特征点的提取过程和loam 一样。提取曲率最大的两个点作为边特征点，然后在剩下的里面找到 20个作为备选的20个边特征点。
    // 但是面特征点选取不同，此处的面特征点选取放在了被标记的地面点中，在里面选取了曲率最小的4个点作为面特征点，剩下的作为备选点，
    // 如果在某处点云过于密集，则会降采样处理，这样就保证了选取的特征点不在过于密集的地方。
    void extractFeatures()
    {
        cornerPointsSharp->clear();
        cornerPointsLessSharp->clear();
        surfPointsFlat->clear();
        surfPointsLessFlat->clear();

        for (int i = 0; i < N_SCAN; i++)
        {
            surfPointsLessFlatScan->clear();

            // 将一帧激光图像分成 6个子图 提取的特征点相对均匀
            for (int j = 0; j < 6; j++)
            {
                int sp = (segInfo.start_ring_index[i] * (6 - j) + segInfo.end_ring_index[i] * j) / 6;
                int ep = (segInfo.start_ring_index[i] * (5 - j) + segInfo.end_ring_index[i] * (j + 1)) / 6 - 1;

                if (sp >= ep)
                    continue;

                // 按照曲率的大小排序，从小到大
                std::sort(cloudSmoothness.begin() + sp, cloudSmoothness.begin() + ep, by_value());

                // 边特征点的选择
                int largestPickedNum = 0;
                for (int k = ep; k >= sp; k--)
                {
                    int ind = cloudSmoothness[k].ind;
                    if (cloudNeighborPicked[ind] == 0 &&
                        cloudCurvature[ind] > edgeThreshold &&
                        segInfo.segmented_cloud_ground_flag[ind] == false)
                    {
                        largestPickedNum++;
                        // 挑选出曲率最大的点
                        if (largestPickedNum <= 2)
                        {
                            cloudLabel[ind] = 2;
                            cornerPointsSharp->push_back(segmentedCloud->points[ind]);
                            cornerPointsLessSharp->push_back(segmentedCloud->points[ind]);
                        }
                        // 把剩下的 20 个备选的边特征点选取出来
                        else if (largestPickedNum <= 20)
                        {
                            cloudLabel[ind] = 1;
                            cornerPointsLessSharp->push_back(segmentedCloud->points[ind]);
                        }
                        else
                        {
                            break;
                        }

                        // 将已经选取的边特征点标记，这些点不会被纳入特征点的选取。并且把临近的点也标记，后续不纳入特征点选取
                        cloudNeighborPicked[ind] = 1;
                        for (int l = 1; l <= 5; l++)
                        {
                            int columnDiff = std::abs(int(segInfo.segmented_cloud_col_ind[ind + l] - segInfo.segmented_cloud_col_ind[ind + l - 1]));
                            if (columnDiff > 10)
                                break;
                            cloudNeighborPicked[ind + l] = 1;
                        }
                        for (int l = -1; l >= -5; l--)
                        {
                            int columnDiff = std::abs(int(segInfo.segmented_cloud_col_ind[ind + l] - segInfo.segmented_cloud_col_ind[ind + l + 1]));
                            if (columnDiff > 10)
                                break;
                            cloudNeighborPicked[ind + l] = 1;
                        }
                    }
                }

                // 面特征点的选取 在已经标记过的地面点中选取
                int smallestPickedNum = 0;
                for (int k = sp; k <= ep; k++)
                {
                    int ind = cloudSmoothness[k].ind;
                    if (cloudNeighborPicked[ind] == 0 &&
                        cloudCurvature[ind] < surfThreshold &&
                        segInfo.segmented_cloud_ground_flag[ind] == true)
                    {
                        cloudLabel[ind] = -1;
                        surfPointsFlat->push_back(segmentedCloud->points[ind]);

                        smallestPickedNum++;

                        // 选取超过4个之后 跳出 只选4个点
                        if (smallestPickedNum >= 4)
                        {
                            break;
                        }

                        // 标记出边缘点，以及周围临近的点也标记
                        cloudNeighborPicked[ind] = 1;
                        for (int l = 1; l <= 5; l++)
                        {
                            int columnDiff = std::abs(int(segInfo.segmented_cloud_col_ind[ind + l] - segInfo.segmented_cloud_col_ind[ind + l - 1]));
                            if (columnDiff > 10)
                                break;

                            cloudNeighborPicked[ind + l] = 1;
                        }
                        for (int l = -1; l >= -5; l--)
                        {
                            int columnDiff = std::abs(int(segInfo.segmented_cloud_col_ind[ind + l] - segInfo.segmented_cloud_col_ind[ind + l + 1]));
                            if (columnDiff > 10)
                                break;

                            cloudNeighborPicked[ind + l] = 1;
                        }
                    }
                }

                for (int k = sp; k <= ep; k++)
                {
                    if (cloudLabel[k] <= 0)
                    {
                        surfPointsLessFlatScan->push_back(segmentedCloud->points[k]);
                    }
                }
            }

            surfPointsLessFlatScanDS->clear();
            downSizeFilter.setInputCloud(surfPointsLessFlatScan);
            downSizeFilter.filter(*surfPointsLessFlatScanDS);

            *surfPointsLessFlat += *surfPointsLessFlatScanDS;
        }
    }

    // 1.5 发布提取的特征点云消息
    void publishCloud()
    {
        sensor_msgs::PointCloud2 laserCloudOutMsg;

        if (pubCornerPointsSharp.getNumSubscribers() != 0)
        {
            pcl::toROSMsg(*cornerPointsSharp, laserCloudOutMsg);
            laserCloudOutMsg.header.stamp = cloudHeader.stamp;
            laserCloudOutMsg.header.frame_id = "vrslidar_link"; // 原始为“camera”
            pubCornerPointsSharp.publish(laserCloudOutMsg);
        }

        if (pubCornerPointsLessSharp.getNumSubscribers() != 0)
        {
            pcl::toROSMsg(*cornerPointsLessSharp, laserCloudOutMsg);
            laserCloudOutMsg.header.stamp = cloudHeader.stamp;
            laserCloudOutMsg.header.frame_id = "vrslidar_link"; // 原始为“camera”
            pubCornerPointsLessSharp.publish(laserCloudOutMsg);
        }

        if (pubSurfPointsFlat.getNumSubscribers() != 0)
        {
            pcl::toROSMsg(*surfPointsFlat, laserCloudOutMsg);
            laserCloudOutMsg.header.stamp = cloudHeader.stamp;
            laserCloudOutMsg.header.frame_id = "vrslidar_link"; // 原始为“camera”
            pubSurfPointsFlat.publish(laserCloudOutMsg);
        }

        if (pubSurfPointsLessFlat.getNumSubscribers() != 0)
        {
            pcl::toROSMsg(*surfPointsLessFlat, laserCloudOutMsg);
            laserCloudOutMsg.header.stamp = cloudHeader.stamp;
            laserCloudOutMsg.header.frame_id = "vrslidar_link"; // 原始为“camera”
            pubSurfPointsLessFlat.publish(laserCloudOutMsg);
        }
    }

    // 2.0 初始化检查
    void checkSystemInitialization()
    {
        pcl::PointCloud<PointType>::Ptr laserCloudTemp = cornerPointsLessSharp;
        cornerPointsLessSharp = laserCloudCornerLast;
        laserCloudCornerLast = laserCloudTemp;

        laserCloudTemp = surfPointsLessFlat;
        surfPointsLessFlat = laserCloudSurfLast;
        laserCloudSurfLast = laserCloudTemp;

        kdtreeCornerLast->setInputCloud(laserCloudCornerLast);
        kdtreeSurfLast->setInputCloud(laserCloudSurfLast);

        laserCloudCornerLastNum = laserCloudCornerLast->points.size();
        laserCloudSurfLastNum = laserCloudSurfLast->points.size();

        sensor_msgs::PointCloud2 laserCloudCornerLast2;
        pcl::toROSMsg(*laserCloudCornerLast, laserCloudCornerLast2);
        laserCloudCornerLast2.header.stamp = cloudHeader.stamp;
        laserCloudCornerLast2.header.frame_id = "vrslidar_link"; // 原始为“camera”
        pubLaserCloudCornerLast.publish(laserCloudCornerLast2);

        sensor_msgs::PointCloud2 laserCloudSurfLast2;
        pcl::toROSMsg(*laserCloudSurfLast, laserCloudSurfLast2);
        laserCloudSurfLast2.header.stamp = cloudHeader.stamp;
        laserCloudSurfLast2.header.frame_id = "vrslidar_link"; // 原始为“camera”
        pubLaserCloudSurfLast.publish(laserCloudSurfLast2);

        transformSum[0] += imuPitchStart;
        transformSum[2] += imuRollStart;

        systemInitedLM = true;
    }

    // 2.1 更新初始位姿
    // 保存当前点云中：①本帧与上帧之间的旋转角、②本帧相对于初始帧的位移
    void updateInitialGuess()
    {
        // 该函数，每一帧触发一次
        imuPitchLast = imuPitchCur;
        imuYawLast = imuYawCur;
        imuRollLast = imuRollCur;

        imuShiftFromStartX = imuShiftFromStartXCur;
        imuShiftFromStartY = imuShiftFromStartYCur;
        imuShiftFromStartZ = imuShiftFromStartZCur;

        imuVeloFromStartX = imuVeloFromStartXCur;
        imuVeloFromStartY = imuVeloFromStartYCur;
        imuVeloFromStartZ = imuVeloFromStartZCur;

        // 如果IMU有旋转，则更新
        if (imuAngularFromStartX != 0 || imuAngularFromStartY != 0 || imuAngularFromStartZ != 0)
        {
            transformCur[0] = -imuAngularFromStartY; 
            transformCur[1] = -imuAngularFromStartZ;
            transformCur[2] = -imuAngularFromStartX;
        }

        // 如果IMU有平移，则更新
        if (imuVeloFromStartX != 0 || imuVeloFromStartY != 0 || imuVeloFromStartZ != 0)
        {
            // ljx理解：①所谓-=，实际上方向反一下就是+=，是个累加器；②这里为什么要用本帧首尾速差？这样得到的不是“因为速差产生的、比匀速额外产生的运动位移”了吗，意义是啥？
            transformCur[3] -= imuVeloFromStartX * scanPeriod; // 根据X轴移动更新变换矩阵的第四个元素
            transformCur[4] -= imuVeloFromStartY * scanPeriod;
            transformCur[5] -= imuVeloFromStartZ * scanPeriod;
        }
    }

    // 2.2 特征点匹配
    // 边特征点和面特征点之间的匹配，这个过程和 LOAM 一致。
    void updateTransformation()
    {
        if (laserCloudCornerLastNum < 10 || laserCloudSurfLastNum < 100)
            return;

        for (int iterCount1 = 0; iterCount1 < 25; iterCount1++)
        {
            laserCloudOri->clear();
            coeffSel->clear();

            findCorrespondingSurfFeatures(iterCount1);

            if (laserCloudOri->points.size() < 10)
                continue;
            if (calculateTransformationSurf(iterCount1) == false)
                break;
        }

        for (int iterCount2 = 0; iterCount2 < 25; iterCount2++)
        {
            laserCloudOri->clear();
            coeffSel->clear();

            findCorrespondingCornerFeatures(iterCount2);

            if (laserCloudOri->points.size() < 10)
                continue;
            if (calculateTransformationCorner(iterCount2) == false)
                break;
        }
    }

    // 2.3 更新累积变化矩阵
    void integrateTransformation()
    {
        // 假设：匀速运动
        float rx, ry, rz, tx, ty, tz;

        // AccumulateRotation作用
        // 将计算的两帧之间的位姿“累加”起来，获得相对于初始时刻的旋转矩阵
        // transformSum + (-transformCur) =(rx,ry,rz) = (PYR)
        AccumulateRotation(transformSum[0], transformSum[1], transformSum[2],
                           -transformCur[0], -transformCur[1], -transformCur[2], rx, ry, rz);

        // imuShiftFromStartX经过ljx20240820追溯：当前使用的值，是本帧最后一个点No.1799到首点No.0的位移变换，也就是这里的平移累积值，消去了本帧的影响
        // 但是吧，lego-loam原作者没有用shift***函数，所以imuShiftFromStartX这个值本质是0
        float x1 = cos(rz) * (transformCur[3] - imuShiftFromStartX) - sin(rz) * (transformCur[4] - imuShiftFromStartY);
        float y1 = sin(rz) * (transformCur[3] - imuShiftFromStartX) + cos(rz) * (transformCur[4] - imuShiftFromStartY);
        float z1 = transformCur[5] - imuShiftFromStartZ;

        float x2 = x1;
        float y2 = cos(rx) * y1 - sin(rx) * z1;
        float z2 = sin(rx) * y1 + cos(rx) * z1;

        tx = transformSum[3] - (cos(ry) * x2 + sin(ry) * z2);
        ty = transformSum[4] - y2;
        tz = transformSum[5] - (-sin(ry) * x2 + cos(ry) * z2);

        // 加入 imu 当前数据 更新位姿——与IMU的融合部分！
        // 理论上本帧首末时刻姿态应该不变，这样这个函数算出来的rx,ry,rz也不变。实际上肯定有姿态的变化，所以通过imu进行补偿
        // 1-3：本帧起始~初始位置的全局PYR累计值、4~6：本帧起始的实际IMU的PYR、7~9：本帧末尾的实际IMU的PYR
        // 10~12：输出：IMU融合后的、本帧末尾~初始位置 的PYR累计值
        PluginIMURotation(rx, ry, rz, imuPitchStart, imuYawStart, imuRollStart,
                          imuPitchLast, imuYawLast, imuRollLast, rx, ry, rz);

        transformSum[0] = rx;//下面3个旋转的，是本帧末尾-起始的累积PYR
        transformSum[1] = ry;
        transformSum[2] = rz;
        transformSum[3] = tx;//下面3个平移的，是本帧起始-起始的累积XYZ-------ljx20240820迷了：为啥还不统一
        transformSum[4] = ty;
        transformSum[5] = tz;
    }

    // 2.4 发布雷达里程计消息
    // 发布激光里程计位姿和 TF 变换。这里的坐标变换实际上是 odom 相对于地图原点的，所以会有累计误差出现。
    void publishOdometry()
    {
        geometry_msgs::Quaternion geoQuat = tf::createQuaternionMsgFromRollPitchYaw(transformSum[2], -transformSum[0], -transformSum[1]);

        // 需要注意的是，由于ROS和TF库之间的坐标系约定可能不同，对于四元数的正负号可能需要调整。
        laserOdometry.header.stamp = cloudHeader.stamp;
        laserOdometry.pose.pose.orientation.x = -geoQuat.y;
        laserOdometry.pose.pose.orientation.y = -geoQuat.z;
        laserOdometry.pose.pose.orientation.z = geoQuat.x;
        laserOdometry.pose.pose.orientation.w = geoQuat.w;
        laserOdometry.pose.pose.position.x = transformSum[3];
        laserOdometry.pose.pose.position.y = transformSum[4];
        laserOdometry.pose.pose.position.z = transformSum[5];
        pubLaserOdometry.publish(laserOdometry);

        // laserOdometryTrans.stamp_ = cloudHeader.stamp;
        // laserOdometryTrans.setRotation(tf::Quaternion(-geoQuat.y, -geoQuat.z, geoQuat.x, geoQuat.w));
        // laserOdometryTrans.setOrigin(tf::Vector3(transformSum[3], transformSum[4], transformSum[5]));
        // tfBroadcaster.sendTransform(laserOdometryTrans);
    }

    // 是2.5中部分内容的封装
    void adjustOutlierCloud()
    {
        PointType point;
        int cloudSize = outlierCloud->points.size();
        for (int i = 0; i < cloudSize; ++i)
        {
            point.x = outlierCloud->points[i].y; // 旋转xyz -> yzx
            point.y = outlierCloud->points[i].z;
            point.z = outlierCloud->points[i].x;
            point.intensity = outlierCloud->points[i].intensity;
            outlierCloud->points[i] = point;
        }
    }

    // 2.5 发布用于图优化的点云
    // 由于上一帧的点云已经被统一到了当前帧的起始时刻，匹配的是当前帧的终止位姿相对于起始位姿的转换，此处的内容是按照优化后的结果，
    // 把本帧的点云统一到终止时刻，然后将特征点云发布出去，这样下一帧进行匹配时，只需：下一帧的点对齐到下一帧初始，即可与目前的本帧、已经在本帧末尾的点  直接进行匹配估计位姿
    void publishCloudsLast()
    {
        updateImuRollPitchYawStartSinCos();

        int cornerPointsLessSharpNum = cornerPointsLessSharp->points.size();
        for (int i = 0; i < cornerPointsLessSharpNum; i++)
        {
            //这是是本帧弱角点，将本帧的任一弱角点，变到本帧末尾end的激光雷达系，并通过IMU去除偏差
            TransformToEnd(&cornerPointsLessSharp->points[i], &cornerPointsLessSharp->points[i]);
        }

        int surfPointsLessFlatNum = surfPointsLessFlat->points.size();
        for (int i = 0; i < surfPointsLessFlatNum; i++)
        {
            //这是是本帧弱面点，将本帧的任一弱角点，变到本帧末尾end的激光雷达系，并通过IMU去除偏差
            TransformToEnd(&surfPointsLessFlat->points[i], &surfPointsLessFlat->points[i]);
        }

        // 将本帧 弱*点 ，存为下一帧的“上帧”特征点
        pcl::PointCloud<PointType>::Ptr laserCloudTemp = cornerPointsLessSharp;
        cornerPointsLessSharp = laserCloudCornerLast;
        laserCloudCornerLast = laserCloudTemp;

        laserCloudTemp = surfPointsLessFlat;
        surfPointsLessFlat = laserCloudSurfLast;
        laserCloudSurfLast = laserCloudTemp;

        laserCloudCornerLastNum = laserCloudCornerLast->points.size();
        laserCloudSurfLastNum = laserCloudSurfLast->points.size();

        // 若“上帧”特征点够多，重置KDtree
        if (laserCloudCornerLastNum > 10 && laserCloudSurfLastNum > 100)
        {
            kdtreeCornerLast->setInputCloud(laserCloudCornerLast);
            kdtreeSurfLast->setInputCloud(laserCloudSurfLast);
        }

        frameCount++;

        // frameCount的变化：1（第一次执行程序）2-0-pub（程序）1（程序）2-0-pub（程序）1（程序）2-0-pub（程序）1，即：将频率降低为之前的1/2
        if (frameCount >= skipFrameNum + 1) 
        {
            frameCount = 0;

            // 只把 非聚类点云 进行了简单的坐标系变换之后进行数据转发
            adjustOutlierCloud();
            sensor_msgs::PointCloud2 outlierCloudLast2;
            pcl::toROSMsg(*outlierCloud, outlierCloudLast2);
            outlierCloudLast2.header.stamp = cloudHeader.stamp;
            outlierCloudLast2.header.frame_id = "vrslidar_link"; // 原为"/camera"
            pubOutlierCloudLast.publish(outlierCloudLast2);

            // 本帧弱角点 -对齐到本帧末尾的激光雷达系
            sensor_msgs::PointCloud2 laserCloudCornerLast2;
            pcl::toROSMsg(*laserCloudCornerLast, laserCloudCornerLast2);
            laserCloudCornerLast2.header.stamp = cloudHeader.stamp;
            laserCloudCornerLast2.header.frame_id = "vrslidar_link"; // 原为"/camera"
            pubLaserCloudCornerLast.publish(laserCloudCornerLast2);

            // 本帧弱面点- 对齐到本帧末尾的激光雷达系
            sensor_msgs::PointCloud2 laserCloudSurfLast2;
            pcl::toROSMsg(*laserCloudSurfLast, laserCloudSurfLast2);
            laserCloudSurfLast2.header.stamp = cloudHeader.stamp;
            laserCloudSurfLast2.header.frame_id = "vrslidar_link"; // 原为"/camera"
            pubLaserCloudSurfLast.publish(laserCloudSurfLast2);
        }
    }

    // 主体工作
    void runFeatureAssociation()
    {
        // 0. 准备工作
        if (newSegmentedCloud && newSegmentedCloudInfo && newOutlierCloud && // 三个主要的回调函数是否均接收到
            std::abs(timeNewSegmentedCloudInfo - timeNewSegmentedCloud) < 0.05 &&
            std::abs(timeNewOutlierCloud - timeNewSegmentedCloud) < 0.05) // 三个回调函数的时间差不能超过0.05s，保证信息同步
        {
            // 满足正常工作的条件后清空标志位
            newSegmentedCloud = false;
            newSegmentedCloudInfo = false;
            newOutlierCloud = false;
        }
        else
        {
            // 否则说明当前这组回调函数不满足需求，直接return
            return;
        }

        // 1. 特征提取
        // 1.1 去除运动畸变
        adjustDistortion();
        // 1.2 计算曲率
        calculateSmoothness();
        // 1.3 标记出远点和离散点
        markOccludedPoints();
        // 1.4 特征提取
        extractFeatures();
        // 1.5 发布提取的特征点云消息
        publishCloud(); // cloud for visualization

        // 2. 特征关联/匹配
        // 2.0 初始化
        if (!systemInitedLM)
        {
            checkSystemInitialization();
            return;
        }
        // 2.1 更新初始位姿
        updateInitialGuess();
        // 2.2 特征点匹配
        updateTransformation();
        // 2.3 坐标变换
        integrateTransformation();
        // 2.4 发布雷达里程计消息
        publishOdometry();
        // 2.5 发布用于图优化的点云
        publishCloudsLast(); // cloud to mapOptimization
    }
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "lego_loam");

    ROS_INFO("\033[1;32m---->\033[0m Feature Association Started.");

    FeatureAssociation FA;

    ros::Rate rate(200);
    while (ros::ok())
    {
        ros::spinOnce();

        FA.runFeatureAssociation();

        rate.sleep();
    }

    return 0;
}
