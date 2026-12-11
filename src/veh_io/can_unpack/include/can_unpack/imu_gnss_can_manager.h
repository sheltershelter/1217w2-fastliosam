#pragma once

#include <iostream>
#include <cstring>
#include <cmath>

#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "can_unpack/socket_can.h"
#include "can_unpack/msg/imu_gnss.hpp"

namespace ImuGnss
{
/* ======================  Frame0x182001  ====================== */
class Frame0x182001
{
public:
    Frame0x182001(): data{0} {}
    ~Frame0x182001() = default;

    /// @brief 计数器，每次数据+1
    uint32_t get_counter() const { return static_cast<uint32_t>(data.counter1 | data.counter2 << 8 | data.counter3 << 16 | data.counter4 << 24); }

    /// @brief 差分时间，意义不明，目前输出恒为0
    uint32_t get_rtk_time() const { return static_cast<uint32_t>(data.rtk_time1 | data.rtk_time2 << 8 | data.rtk_time3 << 16 | data.rtk_time4 << 24); }

    void clear() { data = {0}; }

    void set_frame_0x182001(can_frame & frame) 
    {
        frame.can_id = 0x182001;
        frame.can_dlc = 8;
        memcpy(&data, frame.data, 8);
    }

private:
    struct _Frame0x182001
    {
        uint64_t counter1:8;
        uint64_t counter2:8;
        uint64_t counter3:8;
        uint64_t counter4:8;

        uint64_t rtk_time1:8;
        uint64_t rtk_time2:8;
        uint64_t rtk_time3:8;
        uint64_t rtk_time4:8;
    };

    _Frame0x182001 data;
};

/* ======================  Frame0x182002  ====================== */
class Frame0x182002
{
public:
    Frame0x182002() : data{0} {}
    ~Frame0x182002() = default;

    /** @brief gnss_status  0：正常
                            1：模块配置错误
                            2：天线1异常
                            3：天线2异常
                            6：自带惯组异常
                            10：无信号，通信异常
                            11：信号差
                            255：未知错误*/
    uint8_t get_gps_status() const { return static_cast<uint8_t>(data.gps_status); }

    /** @brief imu_status   0：正常
                            10：无信号，通信异常
                            11：信号差
                            255：未知错误*/
    uint8_t get_imu_status() const { return static_cast<uint8_t>(data.imu_status); }

    /** @brief rtk_status   0：正常
                            10：无信号，通信异常
                            11：信号差
                            255：未知错误*/
    uint8_t get_rtk_status() const { return static_cast<uint8_t>(data.rtk_status); }

    /** @brief fix_type     3：无差分
                            4：DGNSS
                            5：浮动解，float
                            6：固定解，fix*/        // 6的时候代表输出数据稳定
    uint8_t get_fix_type() const { return static_cast<uint8_t>(data.fix_type); }

    /// @brief 使用卫星数目
    uint8_t get_satellites_used() const { return static_cast<uint8_t>(data.satellites_used); }

    /** @brief rtk_type   差分站类型
                            0：无差分
                            10：移动基站
                            11：自建固定基站
                            12：千寻基站*/
    uint8_t get_rtk_type() const { return static_cast<uint8_t>(data.rtk_type); }

    void clear() { data = {0}; }

    void set_frame_0x182002(can_frame & frame)
    {
        frame.can_id = 0x182002;
        frame.can_dlc = 8;
        memcpy(&data, frame.data, 8);
    }

private:
    struct _Frame0x182002
    {
        uint64_t gps_status:8;
        uint64_t imu_status:8;
        uint64_t rtk_status:8;
        uint64_t fix_type:8;
        uint64_t satellites_used:8;
        uint64_t rtk_type:8;
        uint64_t reserved:8;
        uint64_t reserved2:8;
    };

    _Frame0x182002 data;
};

/* ======================  Frame0x182003  ====================== */
class Frame0x182003
{
public:
    Frame0x182003() : data{0} {}
    ~Frame0x182003() = default;

    /// @brief 年
    uint16_t get_year() const { return static_cast<uint16_t>(data.year1 | data.year2 << 8); }

    /// @brief 月
    uint8_t get_month() const { return static_cast<uint8_t>(data.month); }

    /// @brief 日
    uint8_t get_day() const { return static_cast<uint8_t>(data.day); }

    /// @brief 小时
    uint8_t get_hour() const { return static_cast<uint8_t>(data.hour); }

    /// @brief 分钟
    uint8_t get_min() const { return static_cast<uint8_t>(data.min); }

    /// @brief 秒
    uint8_t get_sec() const { return static_cast<uint8_t>(data.sec); }

    /** @brief 星期，目前输出恒为0
                0：星期天
                1：星期一
                2：星期二
                3：星期三
                4：星期四
                5：星期五
                6：星期六 */
    uint8_t get_week() const { return static_cast<uint8_t>(data.week); }

    void clear() { data = {0}; }

    void set_frame_0x182003(can_frame & frame)
    {
        frame.can_id = 0x182003;
        frame.can_dlc = 8;
        memcpy(&data, frame.data, 8);
    }

private:
    struct _Frame0x182003
    {
        uint64_t year1:8;
        uint64_t year2:8;
        uint64_t month:8;
        uint64_t day:8;
        uint64_t hour:8;
        uint64_t min:8;
        uint64_t sec:8;
        uint64_t week:8;
    };

    _Frame0x182003 data;
};

/* ======================  Frame0x182004  ====================== */
class Frame0x182004
{
public:
    Frame0x182004(): data{0} {}
    ~Frame0x182004() = default;

    /// @brief 纬度 单位：度 目前大概：34.4019372
    double get_lat() const { return static_cast<int32_t>(data.lat1 | data.lat2 << 8 | data.lat3 << 16 | data.lat4 << 24) * 1e-7; }

    /// @brief 经度 单位：度 目前大概：117.4706340
    double get_lon() const { return static_cast<int32_t>(data.lon1 | data.lon2 << 8 | data.lon3 << 16 | data.lon4 << 24) * 1e-7; }

    void clear() { data = {0}; }

    void set_frame_0x182004(can_frame & frame)
    {
        frame.can_id = 0x182004;
        frame.can_dlc = 8;
        memcpy(&data, frame.data, 8);
    }

private:
    struct _Frame0x182004
    {
        uint64_t lat1:8;
        uint64_t lat2:8;
        uint64_t lat3:8;
        uint64_t lat4:8;

        uint64_t lon1:8;
        uint64_t lon2:8;
        uint64_t lon3:8;
        uint64_t lon4:8;
    };

    _Frame0x182004 data;
};

/* ======================  Frame0x182005  ====================== */
class Frame0x182005
{
public:
    Frame0x182005() : data{0} {}
    ~Frame0x182005() = default;

    /// @brief 海拔 单位：m 目前大概：48m
    double get_alt() const { return static_cast<int32_t>(data.alt1 | data.alt2 << 8 | data.alt3 << 16 | data.alt4 << 24) * 1e-3; }

    /// @brief 也是海拔，但目前没用，也不知道怎么用
    double get_h_alt() const { return static_cast<uint8_t>(data.A_h_alt); }

    /// @brief 纬度的高精度小数点后8～9位，其实只有第8位，第9位恒为0
    double get_h_lat() const { return static_cast<uint8_t>(data.A_h_lat) * 1e-9; }

    /// @brief 经度的高精度小数点后8～9位，其实只有第8位，第9位恒为0
    double get_h_lon() const { return static_cast<uint8_t>(data.A_h_lon) * 1e-9; }

    void clear() { data = {0}; }

    void set_frame_0x182005(can_frame & frame)
    {
        frame.can_id = 0x182005;
        frame.can_dlc = 8;
        memcpy(&data, frame.data, 8);
    }

private:
    struct _Frame0x182005
    {
        uint64_t alt1:8;
        uint64_t alt2:8;
        uint64_t alt3:8;
        uint64_t alt4:8;

        uint64_t A_h_alt:8;
        uint64_t A_h_lat:8;
        uint64_t A_h_lon:8;
        uint64_t A_h_res:8;
    };

    _Frame0x182005 data;
};

/* ======================  Frame0x182006  ====================== */
class Frame0x182006
{
public:
    Frame0x182006(): data{0} {}
    ~Frame0x182006() = default;

    /// @brief 东北天坐标系中，距离基站东向距离，单位m
    double get_X() const { return static_cast<int32_t>(data.X1 | data.X2 << 8 | data.X3 << 16 | data.X4 << 24) * 1e-3; }

    /// @brief 东北天坐标系中，距离基站北向距离，单位m
    double get_Y() const { return static_cast<int32_t>(data.Y1 | data.Y2 << 8 | data.Y3 << 16 | data.Y4 << 24) * 1e-3; }

    void clear() { data = {0}; }

    void set_frame_0x182006(can_frame & frame)
    {
        frame.can_id = 0x182006;
        frame.can_dlc = 8;
        memcpy(&data, frame.data, 8);
    }

private:
    struct _Frame0x182006
    {
        uint64_t X1:8;
        uint64_t X2:8;
        uint64_t X3:8;
        uint64_t X4:8;

        uint64_t Y1:8;
        uint64_t Y2:8;
        uint64_t Y3:8;
        uint64_t Y4:8;
    };

    _Frame0x182006 data;
};

/* ======================  Frame0x182007  ====================== */
class Frame0x182007
{
public:
    Frame0x182007() : data{0} {}
    ~Frame0x182007() = default;

    /// @brief HDOP 意义为经度和纬度误差的平方和开根号，单位m
    double get_hdop() const
    {
        int32_t temp = static_cast<int32_t>(data.hdop1 | data.hdop2 << 8 | data.hdop3 << 16 | data.hdop4 << 24);
        float ret;
        memcpy(&ret, &temp, 4);
        return ret;
    }

    /// @brief 东北天坐标系中，x方向速度，单位m/s
    double get_Vx() const
    {
        int32_t temp = static_cast<int32_t>(data.Vx1 | data.Vx2 << 8 | data.Vx3 << 16 | data.Vx4 << 24);
        float ret;
        memcpy(&ret, &temp, 4);
        return ret;
    }

    void clear() { data = {0}; }

    void set_frame_0x182007(can_frame & frame)
    {
        frame.can_id = 0x182007;
        frame.can_dlc = 8;
        memcpy(&data, frame.data, 8);
    }

private:
    struct _Frame0x182007
    {
        uint64_t hdop1:8;
        uint64_t hdop2:8;
        uint64_t hdop3:8;
        uint64_t hdop4:8;

        uint64_t Vx1:8;
        uint64_t Vx2:8;
        uint64_t Vx3:8;
        uint64_t Vx4:8;
    };

    _Frame0x182007 data;
};

/* ======================  Frame0x182008  ====================== */
class Frame0x182008
{
public:
    Frame0x182008() : data{0} {}
    ~Frame0x182008() = default;

    /// @brief 东北天坐标系中，y方向速度，单位m/s
    double get_Vy() const
    {
        int32_t temp = static_cast<int32_t>(data.Vy1 | data.Vy2 << 8 | data.Vy3 << 16 | data.Vy4 << 24);
        float ret;
        memcpy(&ret, &temp, 4);
        return ret;
    }

    /// @brief 东北天坐标系中，z方向速度，单位m/s
    double get_Vz() const
    {
        int32_t temp = static_cast<int32_t>(data.Vz1 | data.Vz2 << 8 | data.Vz3 << 16 | data.Vz4 << 24);
        float ret;
        memcpy(&ret, &temp, 4);
        return ret;
    }

    void clear() { data = {0}; }

    void set_frame_0x182008(can_frame & frame)
    {
        frame.can_id = 0x182008;
        frame.can_dlc = 8;
        memcpy(&data, frame.data, 8);
    }

private:
    struct _Frame0x182008
    {
        uint64_t Vy1:8;
        uint64_t Vy2:8;
        uint64_t Vy3:8;
        uint64_t Vy4:8;

        uint64_t Vz1:8;
        uint64_t Vz2:8;
        uint64_t Vz3:8;
        uint64_t Vz4:8;
    };

    _Frame0x182008 data;
};

/* ======================  Frame0x182009  ====================== */
class Frame0x182009
{
public:
    Frame0x182009() : data{0} {}
    ~Frame0x182009() = default;

    /// @brief 由gps测量，航向，0-360度（北向为0，顺时针增加），单位 deg
    double get_head() const
    {
        int32_t temp = static_cast<int32_t>(data.head1 | data.head2 << 8 | data.head3 << 16 | data.head4 << 24);
        float ret;
        memcpy(&ret, &temp, 4);
        return ret;
    }

    /// @brief 由惯导盒子测量，以惯导盒子为参考，x方向的加速度，单位 m/s²
    double get_ax() const
    {
        int32_t temp = static_cast<int32_t>(data.ax1 | data.ax2 << 8 | data.ax3 << 16 | data.ax4 << 24);
        float ret;
        memcpy(&ret, &temp, 4);
        return ret;
    }

    void clear() { data = {0}; }

    void set_frame_0x182009(can_frame & frame)
    {
        frame.can_id = 0x182009;
        frame.can_dlc = 8;
        memcpy(&data, frame.data, 8);
    }

private:
    struct _Frame0x182009
    {
        uint64_t head1:8;
        uint64_t head2:8;
        uint64_t head3:8;
        uint64_t head4:8;

        uint64_t ax1:8;
        uint64_t ax2:8;
        uint64_t ax3:8;
        uint64_t ax4:8;
    };

    _Frame0x182009 data;
};

/* ======================  Frame0x18200A  ====================== */
class Frame0x18200A
{
public:
    Frame0x18200A(): data{0} {}
    ~Frame0x18200A() = default;

    /// @brief 由惯导盒子测量，以惯导盒子为参考，y方向的加速度，单位 m/s²
    double get_ay() const
    {
        int32_t temp = static_cast<int32_t>(data.ay1 | data.ay2 << 8 | data.ay3 << 16 | data.ay4 << 24);
        float ret;
        memcpy(&ret, &temp, 4);
        return ret;
    }

    /// @brief 由惯导盒子测量，以惯导盒子为参考，z方向的加速度，单位 m/s²
    double get_az() const
    {
        int32_t temp = static_cast<int32_t>(data.az1 | data.az2 << 8 | data.az3 << 16 | data.az4 << 24);
        float ret;
        memcpy(&ret, &temp, 4);
        return ret;
    }

    void clear() { data = {0}; }

    void set_frame_0x18200A(can_frame & frame)
    {
        frame.can_id = 0x18200A;
        frame.can_dlc = 8;
        memcpy(&data, frame.data, 8);
    }

private:
    struct _Frame0x18200A
    {
        uint64_t ay1:8;
        uint64_t ay2:8;
        uint64_t ay3:8;
        uint64_t ay4:8;

        uint64_t az1:8;
        uint64_t az2:8;
        uint64_t az3:8;
        uint64_t az4:8;
    };

    _Frame0x18200A data;
};

/* ======================  Frame0x18200B  ====================== */
class Frame0x18200B
{
public:
    Frame0x18200B() : data{0} {}
    ~Frame0x18200B() = default;

    /// @brief 由gps测量，x方向的位姿，单位 rad。目前用不上
    double get_thex() const
    {
        int32_t temp = static_cast<int32_t>(data.thex1 | data.thex2 << 8 | data.thex3 << 16 | data.thex4 << 24);
        float ret;
        memcpy(&ret, &temp, 4);
        return ret / 180 * M_PI;
    }

    /// @brief 由gps测量，y方向的位姿，单位 rad。
    double get_they() const
    {
        int32_t temp = static_cast<int32_t>(data.they1 | data.they2 << 8 | data.they3 << 16 | data.they4 << 24);
        float ret;
        memcpy(&ret, &temp, 4);
        return ret / 180 * M_PI;
    }

    void clear() { data = {0}; }

    void set_frame_0x18200B(can_frame & frame)
    {
        frame.can_id = 0x18200B;
        frame.can_dlc = 8;
        memcpy(&data, frame.data, 8);
    }

private:
    struct _Frame0x18200B
    {
        uint64_t thex1:8;
        uint64_t thex2:8;
        uint64_t thex3:8;
        uint64_t thex4:8;

        uint64_t they1:8;
        uint64_t they2:8;
        uint64_t they3:8;
        uint64_t they4:8;
    };

    _Frame0x18200B data;
};

/* ======================  Frame0x18200C  ====================== */
class Frame0x18200C
{
public:
    Frame0x18200C() : data{0} {}
    ~Frame0x18200C() = default;

    /// @brief 由gps测量，z方向的位姿，单位 rad。理论上就是航向角，但不好，目前用不上，公司的人也不用，一般用head
    double get_thez() const
    {
        int32_t temp = static_cast<int32_t>(data.thez1 | data.thez2 << 8 | data.thez3 << 16 | data.thez4 << 24);
        float ret;
        memcpy(&ret, &temp, 4);
        return ret / 180 * M_PI;
    }

    /// @brief 由惯导盒子测量，以惯导盒子为参考，x方向的角速度，单位 rad/s
    double get_wx() const
    {
        int32_t temp = static_cast<int32_t>(data.wx1 | data.wx2 << 8 | data.wx3 << 16 | data.wx4 << 24);
        float ret;
        memcpy(&ret, &temp, 4);
        return ret / 180 * M_PI;
    }

    void clear() { data = {0}; }

    void set_frame_0x18200C(can_frame & frame)
    {
        frame.can_id = 0x18200C;
        frame.can_dlc = 8;
        memcpy(&data, frame.data, 8);
    }

private:
    struct _Frame0x18200C
    {
        uint64_t thez1:8;
        uint64_t thez2:8;
        uint64_t thez3:8;
        uint64_t thez4:8;

        uint64_t wx1:8;
        uint64_t wx2:8;
        uint64_t wx3:8;
        uint64_t wx4:8;
    };

    _Frame0x18200C data;
};

/* ======================  Frame0x18200D  ====================== */
class Frame0x18200D
{
public:
    Frame0x18200D() : data{0} {}
    ~Frame0x18200D() = default;

    /// @brief 由惯导盒子测量，以惯导盒子为参考，y方向的角速度，单位 rad/s
    double get_wy() const
    {
        int32_t temp = static_cast<int32_t>(data.wy1 | data.wy2 << 8 | data.wy3 << 16 | data.wy4 << 24);
        float ret;
        memcpy(&ret, &temp, 4);
        return ret / 180 * M_PI;
    }

    /// @brief 由惯导盒子测量，以惯导盒子为参考，z方向的角速度，单位 rad/s
    double get_wz() const
    {
        int32_t temp = static_cast<int32_t>(data.wz1 | data.wz2 << 8 | data.wz3 << 16 | data.wz4 << 24);
        float ret;
        memcpy(&ret, &temp, 4);
        return ret / 180 * M_PI;
    }

    void clear() { data = {0}; }

    void set_frame_0x18200D(can_frame & frame)
    {
        frame.can_id = 0x18200D;
        frame.can_dlc = 8;
        memcpy(&data, frame.data, 8);
    }

private:
    struct _Frame0x18200D
    {
        uint64_t wy1:8;
        uint64_t wy2:8;
        uint64_t wy3:8;
        uint64_t wy4:8;

        uint64_t wz1:8;
        uint64_t wz2:8;
        uint64_t wz3:8;
        uint64_t wz4:8;
    };

    _Frame0x18200D data;
};

/* ======================  ImuGnssCanManager  ====================== */
class ImuGnssManager
{   
public:
    explicit ImuGnssManager(const rclcpp::Node::SharedPtr & node);
    ~ImuGnssManager() = default;

    void updateByFrame0x182001(can_frame & frame0x182001);
    void updateByFrame0x182002(can_frame & frame0x182002);
    void updateByFrame0x182003(can_frame & frame0x182003);
    void updateByFrame0x182004(can_frame & frame0x182004);
    void updateByFrame0x182005(can_frame & frame0x182005);
    void updateByFrame0x182006(can_frame & frame0x182006);
    void updateByFrame0x182007(can_frame & frame0x182007);
    void updateByFrame0x182008(can_frame & frame0x182008);
    void updateByFrame0x182009(can_frame & frame0x182009);
    void updateByFrame0x18200A(can_frame & frame0x18200A);
    void updateByFrame0x18200B(can_frame & frame0x18200B);
    void updateByFrame0x18200C(can_frame & frame0x18200C);
    void pubByFrame0x18200D(can_frame & frame0x18200D);

private:
    rclcpp::Node::SharedPtr node_;

    Frame0x182001 frame0x182001_;
    Frame0x182002 frame0x182002_;
    Frame0x182003 frame0x182003_;
    Frame0x182004 frame0x182004_;
    Frame0x182005 frame0x182005_;
    Frame0x182006 frame0x182006_;
    Frame0x182007 frame0x182007_;
    Frame0x182008 frame0x182008_;
    Frame0x182009 frame0x182009_;
    Frame0x18200A frame0x18200A_;
    Frame0x18200B frame0x18200B_;
    Frame0x18200C frame0x18200C_;
    Frame0x18200D frame0x18200D_;
    
    // float roll, pitch, yaw;
    rclcpp::Publisher<can_unpack::msg::ImuGnss>::SharedPtr imu_gnss_pub_;
    can_unpack::msg::ImuGnss imu_gnss_msg_;
};


}   // namespace ImuGnss
