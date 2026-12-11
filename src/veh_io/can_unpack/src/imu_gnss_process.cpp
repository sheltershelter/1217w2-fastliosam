#include "can_unpack/imu_gnss_process.h"

#include <algorithm>
#include <functional>

namespace
{
geometry_msgs::msg::Quaternion createQuaternionMsgFromRollPitchYaw(double roll, double pitch, double yaw)
{
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    return tf2::toMsg(q);
}

geometry_msgs::msg::Quaternion createQuaternionMsgFromYaw(double yaw)
{
    return createQuaternionMsgFromRollPitchYaw(0.0, 0.0, yaw);
}
} // namespace

// 将经纬度转为相对的XY
void GPStoXY(double lon, double lat, double ref_lon, double ref_lat, double & X, double & Y)
{
    const double CONSTANTS_RADIUS_OF_EARTH = 6371000.0;

    lon = lon / 180 * M_PI;
    lat = lat / 180 * M_PI;
    ref_lon = ref_lon / 180 * M_PI;
    ref_lat = ref_lat / 180 * M_PI;

    double sin_lat = std::sin(lat);
    double cos_lat = std::cos(lat);
    double ref_sin_lat = std::sin(ref_lat);
    double ref_cos_lat = std::cos(ref_lat);
    double cos_d_lon = std::cos(lon - ref_lon);
    double sin_d_lon = std::sin(lon - ref_lon);

    double arg = std::max(1.0, std::min(-1.0, ref_sin_lat * sin_lat + ref_cos_lat * cos_lat * cos_d_lon));
    double c = std::acos(arg);

    double k = 1.0;
    if (std::abs(c) > 1e-3)
        k = (c / std::sin(c));

    X = float(k * cos_lat * sin_d_lon * CONSTANTS_RADIUS_OF_EARTH);
    Y = float(k * (ref_cos_lat * sin_lat - ref_sin_lat * cos_lat * cos_d_lon) * CONSTANTS_RADIUS_OF_EARTH);
}

// 计算一组数据的平均值与标准差
void getMeanStdd(const std::deque<float>& deq, double& mean, double& stdd)
{
    size_t n = deq.size();
    if (n == 0) {
        mean = 0;
        stdd = 0;
        return;
    }

    double sum = std::accumulate(deq.begin(), deq.end(), 0.0);
    mean = sum / n;

    double sum_of_squares = std::accumulate(deq.begin(), deq.end(), 0.0,
        [mean](double acc, float val) {
            return acc + (val - mean) * (val - mean);
        });

    stdd = std::sqrt(sum_of_squares / (n - 1));
}

ImuGNSSProcess::ImuGNSSProcess(const rclcpp::Node::SharedPtr & node)
: node_(node), buffer_(node_->get_clock()), listener_(std::make_shared<tf2_ros::TransformListener>(buffer_, node_))
{
    flag_init = false;
    deque_size = 10;
    deque_filtered_size = 10;
    // init_imu_adjust_matrix();

    // 订阅解包出来的组合惯导数据
    imu_gnss_sub_ = node_->create_subscription<can_unpack::msg::ImuGnss>(
        "/imu_gnss", 10, std::bind(&ImuGNSSProcess::imuGNSSCallback, this, std::placeholders::_1));
    // 发布odom数据： 原点是起始时刻的gps位置，X+方向为大地正东，数据xy为veh在该坐标系下的xy
    odom_gnss_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odom_by_imu_gnss", 10);
    // 发布odom数据： veh在veh起始(odom)坐标系下的里程计
    odom_gnss_init_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odom_by_imu_gnss_init", 10);
    // 发布GPS数据
    gnss_pub_ = node_->create_publisher<sensor_msgs::msg::NavSatFix>("/gnss", 10);
    // 发布IMU数据
    imu_raw_data_pub_ = node_->create_publisher<sensor_msgs::msg::Imu>("/imu/raw_data", 10);

    node_->declare_parameter<double>("gnss.yaw", 0.0);
    node_->declare_parameter<double>("gnss.longitude", 0.0);
    node_->declare_parameter<double>("gnss.latitude", 0.0);
    node_->declare_parameter<double>("gnss.altitude", 0.0);

    // imuAdjustedDataPub = node_->create_publisher<sensor_msgs::msg::Imu>("/imu/adjusted_data", 10);
}

ImuGNSSProcess::~ImuGNSSProcess()
{
}

// void ImuGNSSProcess::init_imu_adjust_matrix()
// {
//     std::string yaml_path = ".../config/imu.yaml";
//     YAML::Node config = YAML::LoadFile(yaml_path);

//     try
//     {
//         double scale = config["acceleration_scale"].as<double>();
//         scaleMatrix = Eigen::Matrix3d::Identity() * scale;
//     }
//     catch(const YAML::Exception &e)
//     {
//         RCLCPP_WARN(node_->get_logger(), "acceleration_scale get error! set scale = 1");
//         scaleMatrix = Eigen::Matrix3d::Identity();
//     }
    
//     try
//     {
//         for (int i = 0; i < 9; i++)
//         {
//             misalignmentMatrix(i / 3, i % 3) = config["rotation_matrix"][i].as<double>();
//         }
//     }
//     catch(const YAML::Exception &e)
//     {
//         RCLCPP_WARN(node_->get_logger(), "rotation_matrix get error! set Identity Matrix");
//         misalignmentMatrix = Eigen::Matrix3d::Identity();
//     }

//     // std::cout << scaleMatrix << std::endl << std::endl;
//     // std::cout << misalignmentMatrix << std::endl << std::endl;
// }

void ImuGNSSProcess::imuGNSSCallback(const can_unpack::msg::ImuGnss::SharedPtr msg)
{
    // auto start = node_->now();

    // 检测组合惯导的信号状态
    if (msg->status[0] != 0 || msg->status[1] != 0 || msg->status[2] != 0 || msg->status[3] != 6)
    {
        if (msg->status[0] != 0)
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "gnss works incorrectly!");
        if (msg->status[1] != 0)
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "imu works incorrectly!");
        if (msg->status[2] != 0)
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "RTK works incorrectly!");
        if (msg->status[3] != 6)
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "waiting for location ...");
        return;
    }
    
    // 向整个ROS空间发布初始时刻的位姿信息，本节点与其他节点会使用
    if (flag_init == false)
    {
        yaw_init = (90 - msg->head) / 180 * M_PI;
        if (yaw_init < -M_PI)
            yaw_init += 2 * M_PI;

        // imu_gnss2veh_tfs = buffer_.lookupTransform("imu_gnss", "veh", rclcpp::Time(0));
        try
        {
            veh2imu_gnss_tfs = buffer_.lookupTransform("veh", "imu_gnss", rclcpp::Time(0));
        }
        catch (const tf2::TransformException & ex)
        {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "waiting for transform veh <- imu_gnss: %s", ex.what());
            return;
        }
        imu_gnss_dis_to_veh = std::sqrt(veh2imu_gnss_tfs.transform.translation.x * veh2imu_gnss_tfs.transform.translation.x + veh2imu_gnss_tfs.transform.translation.y + veh2imu_gnss_tfs.transform.translation.y);
        imu_gnss_angle_to_veh = std::atan2(veh2imu_gnss_tfs.transform.translation.y, veh2imu_gnss_tfs.transform.translation.x);

        longitude_init = msg->longitude;
        latitude_init = msg->latitude;
        // X_init = msg->pose.position.x + imu_gnss2veh_tfs.transform.translation.x * cos(yaw_init) - imu_gnss2veh_tfs.transform.translation.y * sin(yaw_init);
        // Y_init = msg->pose.position.y + imu_gnss2veh_tfs.transform.translation.x * sin(yaw_init) + imu_gnss2veh_tfs.transform.translation.y * cos(yaw_init);
        altitude_init = msg->altitude;

        // 存放用于保存地图时的基本配置信息
        // node_->set_parameter(rclcpp::Parameter("gnss.x_to_base", X_init));
        // node_->set_parameter(rclcpp::Parameter("gnss.y_to_base", Y_init));
        node_->set_parameter(rclcpp::Parameter("gnss.yaw", yaw_init));
        node_->set_parameter(rclcpp::Parameter("gnss.longitude", longitude_init));
        node_->set_parameter(rclcpp::Parameter("gnss.latitude", latitude_init));
        node_->set_parameter(rclcpp::Parameter("gnss.altitude", altitude_init));

        RCLCPP_INFO(node_->get_logger(), "location initialization success!");
        flag_init = true;
    }

    // 捕获实时数据并处理

    // position
    // point_deque.push_back(msg.pose.position);
    // orientation
    double temp_yaw = (90 - msg->head) / 180 * M_PI;
    if (temp_yaw < -M_PI)
        temp_yaw += 2 * M_PI;

    // 从 IMU 读取的RPY
    roll_deque.push_back(msg->euler[0]); // 不能拿四元数的xyzw做滑窗滤波。因为xyzw相关，滤波完再合并到一起是错误的。RPY是不相关正交变量，可以分别独立滤波。
    pitch_deque.push_back(msg->euler[1]+0.04); // 需要标定，这个0.04是猜测值。
    yaw_deque.push_back(msg->euler[2]);

    // twist
    twist_deque.push_back(msg->twist);

    // 线加速度linear_acceleration
    linear_acceleration_deque.push_back(msg->acceleration.linear);

    // 角速度angular_velocity
    angular_velocity_deque.push_back(msg->twist.angular);

    // 经纬度海拔
    altitude_deque.push_back(msg->altitude);

    // 限制数量
    if (twist_deque.size() > deque_size)
    {
        // point_deque.pop_front();
        twist_deque.pop_front();
        altitude_deque.pop_front();
        roll_deque.pop_front();
        pitch_deque.pop_front();
        yaw_deque.pop_front();
        linear_acceleration_deque.pop_front();
        angular_velocity_deque.pop_front();
    }
    int now_size = twist_deque.size();

    // 计算均值
    // double sum_x = 0;
    // double sum_y = 0;
    double sum_linear_x = 0;
    double sum_linear_y = 0;
    double sum_linear_z = 0;
    double sum_altitude = 0;
    double sum_roll = 0;
    double sum_pitch = 0;
    double sum_yaw = 0;
    double sum_linear_acceleration_x = 0;
    double sum_linear_acceleration_y = 0;
    double sum_linear_acceleration_z = 0;
    double sum_angular_velocity_x = 0;
    double sum_angular_velocity_y = 0;
    double sum_angular_velocity_z = 0;
    for(int i = 0; i < now_size; ++i) 
    {
        // sum_x += point_deque[i].x;
        // sum_y += point_deque[i].y;
        sum_linear_x += twist_deque[i].linear.x;
        sum_linear_y += twist_deque[i].linear.y;
        sum_linear_z += twist_deque[i].linear.z;
        sum_altitude += altitude_deque[i];
        sum_roll += roll_deque[i];
        sum_pitch += pitch_deque[i];
        sum_yaw += yaw_deque[i];
        sum_linear_acceleration_x += linear_acceleration_deque[i].x;
        sum_linear_acceleration_y += linear_acceleration_deque[i].y;
        sum_linear_acceleration_z += linear_acceleration_deque[i].z;
        sum_angular_velocity_x += angular_velocity_deque[i].x;
        sum_angular_velocity_y += angular_velocity_deque[i].y;
        sum_angular_velocity_z += angular_velocity_deque[i].z;
    }

    // msg数据
    // 1.odom里程计信息 原点是起始时刻的gps位置，X+方向为大地正东，数据xy为veh在该坐标系下的xy。
    odom_gnss_msg.header.frame_id = "odom";
    odom_gnss_msg.child_frame_id = "veh";
    odom_gnss_msg.header.stamp = msg->header.stamp;
    double X, Y;
    GPStoXY(msg->longitude, msg->latitude, longitude_init, latitude_init, X, Y);
    odom_gnss_msg.pose.pose.position.x = X + (std::cos(imu_gnss_angle_to_veh + yaw_init) - std::cos(imu_gnss_angle_to_veh + temp_yaw)) * imu_gnss_dis_to_veh;
    odom_gnss_msg.pose.pose.position.y = Y + (std::sin(imu_gnss_angle_to_veh + yaw_init) - std::sin(imu_gnss_angle_to_veh + temp_yaw)) * imu_gnss_dis_to_veh;
    // odom_gnss_msg.pose.pose.position.x = sum_x / now_size + imu_gnss2veh_tfs.transform.translation.x * cos(temp_yaw) - imu_gnss2veh_tfs.transform.translation.y * sin(temp_yaw) - X_init;
    // odom_gnss_msg.pose.pose.position.y = sum_y / now_size + imu_gnss2veh_tfs.transform.translation.x * sin(temp_yaw) + imu_gnss2veh_tfs.transform.translation.y * cos(temp_yaw) - Y_init;
    odom_gnss_msg.pose.pose.position.z = sum_altitude / now_size - altitude_init;
    odom_gnss_msg.pose.pose.orientation = createQuaternionMsgFromYaw(temp_yaw);
    odom_gnss_msg.twist.twist.linear.x = std::sqrt(std::pow(sum_linear_x / now_size, 2) + std::pow(sum_linear_y / now_size, 2));
    odom_gnss_msg.twist.twist.linear.y = 0;
    odom_gnss_msg.twist.twist.linear.z = sum_linear_z / now_size;
    odom_gnss_msg.twist.twist.angular = msg->twist.angular;//imu的数据
    odom_gnss_pub_->publish(odom_gnss_msg);

    // 2. 把veh的启动位姿(包括朝向)作为odom系，然后进行veh的里程计硬件数据获取，即获得：veh在veh起始(odom)坐标系下的里程计，应该：
    odom_gnss_init_msg.header.frame_id = "odom";
    odom_gnss_init_msg.child_frame_id = "veh";
    odom_gnss_init_msg.header.stamp = msg->header.stamp;
    GPStoXY(msg->longitude, msg->latitude, longitude_init, latitude_init, X, Y);
    // 在方向上，将XY从world东北天坐标系变到车辆启动时的odom坐标系
    // 再额外减去veh与gnss不重合的bias，最后再将odom系的原点，从gnss起始位置转移到veh起始位置
    odom_gnss_init_msg.pose.pose.position.x = X*cos(yaw_init) + Y*sin(yaw_init) - imu_gnss_dis_to_veh*cos(temp_yaw-yaw_init) + veh2imu_gnss_tfs.transform.translation.x; 
    odom_gnss_init_msg.pose.pose.position.y = -X*sin(yaw_init) + Y*cos(yaw_init) - imu_gnss_dis_to_veh*sin(temp_yaw-yaw_init) +veh2imu_gnss_tfs.transform.translation.y; 
    odom_gnss_init_msg.pose.pose.position.z = sum_altitude / now_size - altitude_init - veh2imu_gnss_tfs.transform.translation.z;
    odom_gnss_init_msg.pose.pose.orientation = createQuaternionMsgFromYaw(temp_yaw-yaw_init); // 使用head转换的yaw作为方向角
    odom_gnss_init_pub_->publish(odom_gnss_init_msg);

    // 3.gnss定位信息
    gnss_msg.header.frame_id = "ENU";
    gnss_msg.header.stamp = msg->header.stamp;
    gnss_msg.status.status = (msg->status[0]==0 && msg->status[2]==0 && msg->status[3]==6) ? sensor_msgs::msg::NavSatStatus::STATUS_FIX : sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
    gnss_msg.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_COMPASS;
    gnss_msg.longitude = msg->longitude;
    gnss_msg.latitude = msg->latitude;
    gnss_msg.altitude = sum_altitude / now_size;
    gnss_msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
    gnss_pub_->publish(gnss_msg);


    // 4.IMU惯性导航数据
    // 下方的XYZ，最终需要满足以车头前方为X正方向的右手坐标系，即XYZ对应FLU方向
    imu_raw_data_msg.header.frame_id = "imu";
    imu_raw_data_msg.header.stamp = msg->header.stamp;
    imu_raw_data_msg.orientation = createQuaternionMsgFromRollPitchYaw(sum_roll/now_size, sum_pitch/now_size, sum_yaw/now_size); // 四元数，等价于RPY
    imu_raw_data_msg.linear_acceleration.x = sum_linear_acceleration_x / now_size; // 线加速度
    imu_raw_data_msg.linear_acceleration.y = -1 * sum_linear_acceleration_y / now_size; // 20241018罗总改XG管道之后仍方向错误而改
    imu_raw_data_msg.linear_acceleration.z = -1 * sum_linear_acceleration_z / now_size; // 20241018罗总改XG管道之后仍方向错误而改
    imu_raw_data_msg.angular_velocity.x = sum_angular_velocity_x / now_size; // 角速度
    imu_raw_data_msg.angular_velocity.y = sum_angular_velocity_y / now_size;
    imu_raw_data_msg.angular_velocity.z = sum_angular_velocity_z / now_size;

    tf2::Quaternion orientation_TF;
    tf2::fromMsg(imu_raw_data_msg.orientation, orientation_TF);
    double rr, pp ,yy;
    tf2::Matrix3x3(orientation_TF).getRPY(rr, pp, yy);

    double mean_r, mean_p, mean_y, stdd_r, stdd_p, stdd_y;
    roll_filtered_deque.push_back(sum_roll/now_size);
    pitch_filtered_deque.push_back(sum_pitch/now_size);
    yaw_filtered_deque.push_back(sum_yaw/now_size);
    if (roll_filtered_deque.size()>deque_filtered_size)
    {
        roll_filtered_deque.pop_front();
        pitch_filtered_deque.pop_front();
        yaw_filtered_deque.pop_front();
    }
    getMeanStdd(roll_filtered_deque, mean_r, stdd_r);
    getMeanStdd(pitch_filtered_deque, mean_p, stdd_p);
    getMeanStdd(yaw_filtered_deque, mean_y, stdd_y);
    imu_raw_data_msg.orientation_covariance[0] = stdd_r * stdd_r; // RPY的方差
    imu_raw_data_msg.orientation_covariance[4] = stdd_p * stdd_p;
    imu_raw_data_msg.orientation_covariance[8] = stdd_y * stdd_y;

    // 以下为自定义数据填充
    imu_raw_data_msg.angular_velocity_covariance[0] = sum_altitude / now_size - altitude_init; // 存储odom的海拔高度，米
    imu_raw_data_msg.angular_velocity_covariance[1] = rr * 180.0 / M_PI; // 存储 角度值R
    imu_raw_data_msg.angular_velocity_covariance[2] = pp * 180.0 / M_PI; // 存储 角度值P
    imu_raw_data_msg.angular_velocity_covariance[3] = yy * 180.0 / M_PI; // 存储 角度值Y
    imu_raw_data_msg.angular_velocity_covariance[4] = mean_r; // 存储 弧度值R的均值
    imu_raw_data_msg.angular_velocity_covariance[5] = mean_p; // 存储 弧度值P的均值
    imu_raw_data_msg.angular_velocity_covariance[6] = mean_y; // 存储 弧度值Y的均值

    imu_raw_data_pub_->publish(imu_raw_data_msg);
    

    // 通过校正后的imu_adjusted_data
    // imu_adjusted_data_msg.header.frame_id = "imu";
    // imu_adjusted_data_msg.header.stamp = msg.header.stamp;
    // imu_adjusted_data_msg.orientation = msg.pose.orientation;
    // // double roll_, pitch_, yaw_;
    // // tf::Quaternion orientation;
    // // tf::quaternionMsgToTF(msg.pose.orientation, orientation);
    // // tf::Matrix3x3(orientation).getRPY(roll_, pitch_, yaw_);
    // // std::cout << roll_ << "\t" << pitch_ << "\t" << yaw_ << "\n";
    // imu_adjusted_data_msg.angular_velocity = msg.twist.angular;
    // Eigen::Matrix<double, 3, 1> raw_acc;
    // raw_acc << msg.acceleration.linear.x, msg.acceleration.linear.y, msg.acceleration.linear.z;
    // Eigen::Matrix<double, 3, 1> adjusted_acc = misalignmentMatrix * scaleMatrix * raw_acc;
    // imu_adjusted_data_msg.linear_acceleration.x = adjusted_acc.x();
    // imu_adjusted_data_msg.linear_acceleration.y = adjusted_acc.y();
    // imu_adjusted_data_msg.linear_acceleration.z = adjusted_acc.z();
    // imuAdjustedDataPub.publish(imu_adjusted_data_msg);

    //***** 以下为面向验收40km/h添加的内容，作用是根据当前位置距离某个手动指定的位置距离给出比例增益系数 *****//
    // 用BatteryState数据格式套个皮，临时用一下就好。
    // double test_point_x;
    // double test_point_y;
    // GPStoXY(msg.longitude, msg.latitude, test_point_longitude, test_point_latitude, test_point_x, test_point_y);
    // double dis = std::sqrt(test_point_x * test_point_x + test_point_y * test_point_y);
    // // 0 —— 低速，此时增益系数为1，也就是不放大
    // // 1 —— 高速，此时增益系数线性插值
    // if (dis > test_dis_radius)
    // {
    //     veh_status_msg.present = 0;     // 低速模式
    //     veh_status_msg.percentage = 1;  // 系数为1，不放大
    // }
    // else
    // {
    //     veh_status_msg.present = 1;     // 高速模式
    //     veh_status_msg.percentage = test_slope * dis + test_k_max; // y = kx + b, 根据离选定点中心距离线性插值
    // }
    // vehStatusPub.publish(veh_status_msg);


    // 坐标变换 不在解包中进行坐标变化的发布，在定位中所需要的地方，订阅话题后再发布
    // auto end = node_->now();
    // printf("\033[1;32m========= process time cost: %.4f ms =========\033[m\n", (end - start).toNSec() * 1e-3);
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("imu_gnss_process");
    
    ImuGNSSProcess imu_gnss_process(node);

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
