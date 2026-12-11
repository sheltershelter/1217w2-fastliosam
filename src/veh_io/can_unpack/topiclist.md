# 话题列表：     

## 1.订阅话题
话题                 | 数据类型                       | 作用
----                | -----                         | ------  
/cmd_XUV25B         | geometry_msgs::Twist          | 获得处理过的cmd数据，封包后在can中发布  
/brake              | std_msgs::Bool                | 获得刹车信号，控制车辆的急停，封包后在can中发布  
/imu_gnss           | can_unpack::Imu_gnss(自定义)   | 将原始的组合惯导数据进行滤波、分类发布


## 2.发布话题
话题                 | 数据类型                       | 作用
----                | -----                         | ------  
/follow_enable      | std_msgs::Bool                | 解包can数据，获得是否需要进行follow功能。在未受到follow的信号下，不进行follow操作，也不会向can总线发送数据，避免总线繁忙
/imu_gnss           | can_unpack::Imu_gnss(自定义)   | 将can1口中的解包的组合惯导数据以自定义数据类型发布
/odom_by_imu_gnss   | nav_msgs::Odometry            | 以千寻基站为原点，左侧差分天线的odom信息，东北天坐标系
/gnss               | sensor_msgs::NavSatFix        | 包含经纬度、海拔信息
/imu                | sensor_msgs::Imu              | 包含姿态、角速度、线加速度信息。姿态为GNSS的head转换成的四元数