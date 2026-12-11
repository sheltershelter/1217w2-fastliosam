#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>

#include "remote/command.h"

namespace geometry_msgs
{
using Pose = msg::Pose;
using PoseStamped = msg::PoseStamped;
using TransformStamped = msg::TransformStamped;
using Twist = msg::Twist;
}  // namespace geometry_msgs

namespace nav_msgs
{
using OccupancyGrid = msg::OccupancyGrid;
using Path = msg::Path;
}  // namespace nav_msgs

namespace sensor_msgs
{
using NavSatFix = msg::NavSatFix;
}  // namespace sensor_msgs

namespace
{
constexpr double kPi = 3.14159265358979323846;
}  // namespace


class MessageManager
{
public:
    MessageManager() = default;
    ~MessageManager() = default;

    static constexpr uint8_t GetHeaderLength()
    {
        return header_length_;
    }

    static constexpr uint8_t GetCommandLength()
    {
        return command_length_;
    }

    static constexpr uint8_t GetSubCommandLength()
    {
        return sub_command_length_;
    }

    static constexpr uint8_t GetSuccessFlagLength()
    {
        return success_flag_length_;
    }

    static constexpr uint8_t GetTailLength()
    {
        return tail_length_;
    }

    static constexpr uint8_t GetDataGoalXYLength()
    {
        return data_goal_xy_length_;
    }

    static constexpr uint8_t GetDataGoalLLLength()
    {
        return data_goal_ll_length_;
    }

    bool CheckHeader(const std::vector<uint8_t> & header) const
    {
        return header[0] == 0xfe && header[1] == 0x01;
    }

    bool CheckTail(const std::vector<uint8_t> & tail) const
    {
        return tail[0] == 0xfd && tail[1] == 0xfc;
    }

    Command::Type GetCommand(const std::vector<uint8_t> & msg)
    {
        return static_cast<Command::Type>(msg.front());
    }

    Command::FollowType GetFollowType(const std::vector<uint8_t> & msg)
    {
        return static_cast<Command::FollowType>(msg.front());
    }

    Command::SlamType GetSlamType(const std::vector<uint8_t> & msg)
    {
        return static_cast<Command::SlamType>(msg.front());
    }

    Command::AutoType GetAutoType(const std::vector<uint8_t> & msg)
    {
        return static_cast<Command::AutoType>(msg.front());
    }

    geometry_msgs::Pose GetGoalXY(const std::vector<uint8_t> & msg)
    {
        const uint32_t x = BytesToInt32(msg, 0);
        const uint32_t y = map_rows_ - 1 - BytesToInt32(msg, 4);
        const double theta = -BytesToInt32(msg, 8) / 180.0 * kPi;

        geometry_msgs::Pose pose;
        pose.position.x = (x + 0.5) * map_res_ + ori_x_;
        pose.position.y = (y + 0.5) * map_res_ + ori_y_;
        pose.position.z = 0;
        tf2::Quaternion q;
        q.setRPY(0, 0, theta);
        pose.orientation.x = q.x();
        pose.orientation.y = q.y();
        pose.orientation.z = q.z();
        pose.orientation.w = q.w();
        return pose;
    }

    geometry_msgs::Pose GetGoalLL(const std::vector<uint8_t> & msg)
    {
        const int32_t lon_d = BytesToInt32(msg, 0);
        const int32_t lon_m = BytesToInt32(msg, 4);
        const float lon_s = BytesToFloat32(msg, 8);
        const int32_t lat_d = BytesToInt32(msg, 12);
        const int32_t lat_m = BytesToInt32(msg, 16);
        const float lat_s = BytesToFloat32(msg, 20);
        const double lon = lon_d + lon_m / 60.0 + lon_s / 3600.0;
        const double lat = lat_d + lat_m / 60.0 + lat_s / 3600.0;

        double x;
        double y;
        GPStoXY(lon, lat, ori_lon_, ori_lat_, x, y);

        geometry_msgs::Pose pose;
        pose.position.x = x;
        pose.position.y = y;
        pose.position.z = -1;
        pose.orientation.x = 0.0;
        pose.orientation.y = 0.0;
        pose.orientation.z = 0.0;
        pose.orientation.w = 1.0;
        return pose;
    }

    void SetHeader(std::vector<uint8_t> & msg)
    {
        msg.emplace_back(0xfe);
        msg.emplace_back(0x01);
    }

    void SetTail(std::vector<uint8_t> & msg)
    {
        msg.emplace_back(0xfd);
        msg.emplace_back(0xfc);
    }

    void SetCommand(std::vector<uint8_t> & msg, const Command::Type type)
    {
        msg.emplace_back(static_cast<uint8_t>(type));
    }

    void SetFollowType(std::vector<uint8_t> & msg, const Command::FollowType follow_type)
    {
        msg.emplace_back(static_cast<uint8_t>(follow_type));
    }

    void SetSlamType(std::vector<uint8_t> & msg, const Command::SlamType slam_type)
    {
        msg.emplace_back(static_cast<uint8_t>(slam_type));
    }

    void SetAutoType(std::vector<uint8_t> & msg, const Command::AutoType auto_type)
    {
        msg.emplace_back(static_cast<uint8_t>(auto_type));
    }

    void SetSuccessFlag(std::vector<uint8_t> & msg, const bool success)
    {
        const uint8_t byte = success ? 0x00 : 0x01;
        msg.emplace_back(byte);
    }

    void SetOccupancyGridMap(
        std::vector<uint8_t> & msg, const nav_msgs::OccupancyGrid & map,
        const double ori_lon, const double ori_lat)
    {
        ori_lon_ = ori_lon;
        ori_lat_ = ori_lat;

        const size_t size = msg.size();
        msg.resize(size + map_size_ * map_size_ + 2);

        map_rows_ = map.info.height;
        map_cols_ = map.info.width;
        map_res_ = map.info.resolution;
        ori_x_ = map.info.origin.position.x;
        ori_y_ = map.info.origin.position.y;
        size_t counter = size;
        for (int i = map_rows_ - 1; i >= 0; i--)
        {
            for (size_t j = 0; j < map_cols_; j++)
            {
                msg[counter] = (map.data[i * map_cols_ + j] <= 100 ? (255 - map.data[i * map_cols_ + j] * 2) : 0);
                ++counter;
            }
            for (size_t j = map_cols_; j < map_size_; j++)
            {
                msg[counter] = 0;
                ++counter;
            }
        }
        for (size_t i = map_rows_; i < map_size_; i++)
        {
            for (size_t j = 0; j < map_size_; j++)
            {
                msg[counter] = 0;
                ++counter;
            }
        }
        msg.pop_back();
        msg.pop_back();
    }

    void SetPath(std::vector<uint8_t> & msg, const nav_msgs::Path & path)
    {
        const size_t size = msg.size();
        const uint32_t path_size = path.poses.size();
        msg.resize(size + 4 + 8 * path_size + 2);

        size_t counter = size;
        Int32ToBytes(msg, counter, path_size);

        for (size_t i = 0; i < path_size; i++)
        {
            const uint32_t x = (path.poses[i].pose.position.x - ori_x_) / map_res_;
            const uint32_t y = map_rows_ - 1 - (path.poses[i].pose.position.y - ori_y_) / map_res_;
            Int32ToBytes(msg, counter, x);
            Int32ToBytes(msg, counter, y);
        }

        msg.pop_back();
        msg.pop_back();
    }

    void SetVehiclePositionXY(std::vector<uint8_t> & msg, const geometry_msgs::TransformStamped & pose)
    {
        const uint32_t x = (pose.transform.translation.x - ori_x_) / map_res_;
        const uint32_t y = map_rows_ - 1 - (pose.transform.translation.y - ori_y_) / map_res_;
        Int32ToBytes(msg, x);
        Int32ToBytes(msg, y);
    }

    void SetVehiclePositionLL(std::vector<uint8_t> & msg, const sensor_msgs::NavSatFix & gnss)
    {
        const int32_t lon_d = static_cast<int32_t>(gnss.longitude);
        const int32_t lon_m = static_cast<int32_t>((gnss.longitude - lon_d) * 60.0);
        const float lon_s = (gnss.longitude - lon_d - lon_m / 60.0) * 3600.0;

        const int32_t lat_d = static_cast<int32_t>(gnss.latitude);
        const int32_t lat_m = static_cast<int32_t>((gnss.latitude - lat_d) * 60.0);
        const float lat_s = (gnss.latitude - lat_d - lat_m / 60.0) * 3600.0;

        Int32ToBytes(msg, lon_d);
        Int32ToBytes(msg, lon_m);
        Float32ToBytes(msg, lon_s);
        Int32ToBytes(msg, lat_d);
        Int32ToBytes(msg, lat_m);
        Float32ToBytes(msg, lat_s);
    }

    void SetGoalLL(std::vector<uint8_t> & msg, const geometry_msgs::Pose & goal)
    {
        double lon;
        double lat;
        XYtoGPS(goal.position.x, goal.position.y, ori_lon_, ori_lat_, lon, lat);

        const int32_t lon_d = static_cast<int32_t>(lon);
        const int32_t lon_m = static_cast<int32_t>((lon - lon_d) * 60.0);
        const float lon_s = (lon - lon_d - lon_m / 60.0) * 3600.0;
        std::cout << std::dec << "d: " << lon_d << "\tm: " << lon_m << "\ts: " << lon_s << std::endl;

        const int32_t lat_d = static_cast<int32_t>(lat);
        const int32_t lat_m = static_cast<int32_t>((lat - lat_d) * 60.0);
        const float lat_s = (lat - lat_d - lat_m / 60.0) * 3600.0;
        std::cout << std::dec << "d: " << lat_d << "\tm: " << lat_m << "\ts: " << lat_s << std::endl;

        Int32ToBytes(msg, lon_d);
        Int32ToBytes(msg, lon_m);
        Float32ToBytes(msg, lon_s);
        Int32ToBytes(msg, lat_d);
        Int32ToBytes(msg, lat_m);
        Float32ToBytes(msg, lat_s);
    }

    void SetGoalXY(std::vector<uint8_t> & msg, const geometry_msgs::Pose & goal)
    {
        const uint32_t x = (goal.position.x - ori_x_) / map_res_;
        const uint32_t y = map_rows_ - 1 - (goal.position.y - ori_y_) / map_res_;
        Int32ToBytes(msg, x);
        Int32ToBytes(msg, y);
    }

    void SetVehicleVelocity(std::vector<uint8_t> & msg, const geometry_msgs::Twist & twist)
    {
        (void)msg;
        (void)twist;
    }

private:
    static constexpr const uint8_t header_length_ = 2;
    static constexpr const uint8_t command_length_ = 1;
    static constexpr const uint8_t sub_command_length_ = 1;
    static constexpr const uint8_t success_flag_length_ = 1;
    static constexpr const uint8_t tail_length_ = 2;
    static constexpr const uint8_t data_goal_xy_length_ = 12;
    static constexpr const uint8_t data_goal_ll_length_ = 24;

    static constexpr const uint16_t map_size_ = 5000;

    size_t map_rows_ = 0;
    size_t map_cols_ = 0;
    double map_res_ = 1.0;
    double ori_x_ = 0.0;
    double ori_y_ = 0.0;
    double ori_lon_ = 0.0;
    double ori_lat_ = 0.0;

    void Int32ToBytes(std::vector<uint8_t> & msg, const int32_t int32)
    {
        msg.emplace_back(static_cast<uint8_t>(int32 >> 24));
        msg.emplace_back(static_cast<uint8_t>(int32 >> 16));
        msg.emplace_back(static_cast<uint8_t>(int32 >> 8));
        msg.emplace_back(static_cast<uint8_t>(int32));
    }

    void Int32ToBytes(std::vector<uint8_t> & msg, size_t & index, const int32_t int32)
    {
        msg[index] = static_cast<uint8_t>(int32 >> 24);
        ++index;
        msg[index] = static_cast<uint8_t>(int32 >> 16);
        ++index;
        msg[index] = static_cast<uint8_t>(int32 >> 8);
        ++index;
        msg[index] = static_cast<uint8_t>(int32);
        ++index;
    }

    void Float32ToBytes(std::vector<uint8_t> & msg, const float f)
    {
        const uint32_t i = *reinterpret_cast<const uint32_t *>(&f);
        Int32ToBytes(msg, i);
    }

    int32_t BytesToInt32(const std::vector<uint8_t> & msg, const size_t index)
    {
        return static_cast<uint32_t>((msg[index] << 24) | (msg[index + 1] << 16) | (msg[index + 2] << 8) | msg[index + 3]);
    }

    float BytesToFloat32(const std::vector<uint8_t> & msg, const size_t index)
    {
        const uint32_t int32 = BytesToInt32(msg, index);
        const float f = *reinterpret_cast<const float *>(&int32);
        return f;
    }

    void GPStoXY(double lon, double lat, double ref_lon, double ref_lat, double & X, double & Y)
    {
        const double CONSTANTS_RADIUS_OF_EARTH = 6371000.0;

        lon = lon / 180 * kPi;
        lat = lat / 180 * kPi;
        ref_lon = ref_lon / 180 * kPi;
        ref_lat = ref_lat / 180 * kPi;

        const double sin_lat = std::sin(lat);
        const double cos_lat = std::cos(lat);
        const double ref_sin_lat = std::sin(ref_lat);
        const double ref_cos_lat = std::cos(ref_lat);
        const double cos_d_lon = std::cos(lon - ref_lon);
        const double sin_d_lon = std::sin(lon - ref_lon);

        const double arg = std::max(-1.0, std::min(1.0, ref_sin_lat * sin_lat + ref_cos_lat * cos_lat * cos_d_lon));
        const double c = std::acos(arg);

        double k = 1.0;
        if (std::abs(c) > 1e-3)
            k = (c / std::sin(c));

        X = k * cos_lat * sin_d_lon * CONSTANTS_RADIUS_OF_EARTH;
        Y = k * (ref_cos_lat * sin_lat - ref_sin_lat * cos_lat * cos_d_lon) * CONSTANTS_RADIUS_OF_EARTH;
    }

    void XYtoGPS(double X, double Y, double ref_lon, double ref_lat, double & lon, double & lat)
    {
        const double CONSTANTS_RADIUS_OF_EARTH = 6371000.0;

        double x_rad = X / CONSTANTS_RADIUS_OF_EARTH;
        double y_rad = Y / CONSTANTS_RADIUS_OF_EARTH;
        double c = std::sqrt(x_rad * x_rad + y_rad * y_rad);

        double ref_lat_rad = ref_lat / 180.0 * kPi;
        double ref_lon_rad = ref_lon / 180.0 * kPi;
        double ref_sin_lat = std::sin(ref_lat_rad);
        double ref_cos_lat = std::cos(ref_lat_rad);

        if (std::abs(c) > 1e-9)
        {
            double sin_c = std::sin(c);
            double cos_c = std::cos(c);

            double lat_rad = std::asin(cos_c * ref_sin_lat + (x_rad * sin_c * ref_cos_lat) / c);
            double lon_rad = (ref_lon_rad + std::atan2(y_rad * sin_c, c * ref_cos_lat * cos_c - x_rad * ref_sin_lat * sin_c));

            lat = lat_rad * 180.0 / kPi;
            lon = lon_rad * 180.0 / kPi;
        }
        else
        {
            lat = ref_lat;
            lon = ref_lon;
        }
    }
};
