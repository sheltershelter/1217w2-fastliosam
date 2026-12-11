#pragma once
#include <cstdint>
#include <string>
#include <sstream>

#include "remote/print_struct_and_enum.h"


/// @brief 用于标识当前命令模式。
class Command
{
public:
    enum class Type : uint8_t
    {
        FOLLOW_START,       // 开始跟随模式
        FOLLOW_OPERATION,   // 跟随模式下的交互指令
        FOLLOW_END,         // 结束跟随模式
        SLAM_START,         // 开始slam建图
        SLAM_OPERATION,     // slam模式下的交互指令
        SLAM_END,           // 结束slam建图并保存地图
        AUTO_START,         // 开始自主行驶模式
        AUTO_OPERATION,     // 自主行驶模式下的交互指令
        AUTO_END            // 结束自主行驶模式
    };

    enum class Status : uint8_t
    {
        IDLE,           // 空闲状态
        FOLLOW,         // uwb跟随状态
        SLAM,           // slam建图状态
        AUTO            // 自主行驶状态
    };

    enum class FollowType : uint8_t
    {
        TAG_POSITION
    };

    enum class SlamType : uint8_t
    {
        SAVE_MAP
    };

    enum class AutoType : uint8_t
    {
        MAP,
        PATH,
        VEHICLE_POSITION_XY,
        VEHICLE_POSITION_LL,
        GOAL_XY,
        GOAL_LL
    };

public:
    Command() : status_(Status::IDLE) {}
    Command(const Command &) = delete;
    Command(Command &&) = delete;
    Command & operator=(const Command &) = delete;
    Command & operator=(Command &&) = delete;
    ~Command() = default;

    bool Execute(const Type type, std::string & info);
    void ResetStatus();
    Status GetStatus() const { return status_; }

private:
    Status status_;
};

using CommandType = Command::Type;
REGISTER_ENUM(CommandType);

using CommandStatus = Command::Status;
REGISTER_ENUM(CommandStatus);
