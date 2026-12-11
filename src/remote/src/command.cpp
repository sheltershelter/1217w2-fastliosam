#include "remote/command.h"

#include <cstdlib>

namespace
{
constexpr const char * kWorkspaceSetup = "/home/jiefan/ros2_workspace/install/setup.bash";

std::string BuildSourceCommand(const std::string & launch_command)
{
    std::stringstream ss;
    ss << "bash -lc 'source /opt/ros/${ROS_DISTRO:-humble}/setup.bash 2>/dev/null || true; "
       << "source " << kWorkspaceSetup << " && " << launch_command << "'";
    return ss.str();
}

std::string BuildTerminalLaunchCommand(const std::string & launch_command)
{
    std::stringstream ss;
    ss << "gnome-terminal -- bash -lc 'source /opt/ros/${ROS_DISTRO:-humble}/setup.bash 2>/dev/null || true; "
       << "source " << kWorkspaceSetup << " && " << launch_command << "; exec bash'";
    return ss.str();
}

std::string BuildRos2LaunchCommand(const std::string & package, const std::string & launch_file)
{
    return "ros2 launch " + package + " " + launch_file;
}

std::string BuildKillPattern(const std::string & package, const std::string & launch_file)
{
    return "pkill -f \"ros2 launch " + package + " " + launch_file + "\"";
}
}  // namespace


REGISTER_ENUM_BODY(CommandType,
                   REGISTER_MEMBER(CommandType::FOLLOW_START),
                   REGISTER_MEMBER(CommandType::FOLLOW_OPERATION),
                   REGISTER_MEMBER(CommandType::FOLLOW_END),
                   REGISTER_MEMBER(CommandType::SLAM_START),
                   REGISTER_MEMBER(CommandType::SLAM_OPERATION),
                   REGISTER_MEMBER(CommandType::SLAM_END),
                   REGISTER_MEMBER(CommandType::AUTO_START),
                   REGISTER_MEMBER(CommandType::AUTO_OPERATION),
                   REGISTER_MEMBER(CommandType::AUTO_END))

REGISTER_ENUM_BODY(CommandStatus,
                   REGISTER_MEMBER(CommandStatus::IDLE),
                   REGISTER_MEMBER(CommandStatus::FOLLOW),
                   REGISTER_MEMBER(CommandStatus::SLAM),
                   REGISTER_MEMBER(CommandStatus::AUTO))


bool Command::Execute(const Type type, std::string & info)
{
    std::stringstream ss;
    switch (type)
    {
    case Type::FOLLOW_START:
    case Type::FOLLOW_OPERATION:
    case Type::FOLLOW_END:
    {
        info = "[Command]: SCOUT MINI Fairy + DETA100 navigation does not support UWB following.";
        return false;
    }
    case Type::SLAM_START:
    {
        if (status_ != Status::IDLE)
        {
            ss << "[Command]: Cannot start slam when not idle. Current status: " << status_ << std::endl;
            info = ss.str();
            return false;
        }

        int ret = std::system(
            BuildTerminalLaunchCommand(BuildRos2LaunchCommand("running", "slam.launch.py")).c_str());
        if (ret != 0)
        {
            ss << "[Command]: Failed to start slam. Return code: " << ret << std::endl;
            info = ss.str();
            return false;
        }

        status_ = Status::SLAM;
        break;
    }
    case Type::SLAM_END:
    {
        if (status_ != Status::SLAM)
        {
            ss << "[Command]: Cannot end slam when not slamming. Current status: " << status_ << std::endl;
            info = ss.str();
            return false;
        }

        // 此处阻塞式等待地图保存完毕，再杀掉slam节点，否则可能出现地图无法保存的现象
        int ret = std::system(
            BuildSourceCommand(BuildRos2LaunchCommand("running", "map_saver.launch.py")).c_str());
        // 地图保存即使失败，也继续执行后续命令，仅保存日志
        if (ret == 0)
        {   
            ss << "[Command]: Save map successfully! ";
        }
        else
        {
            ss << "[Command]: Fail to save map! Return code: " << ret << ". ";
        }

        ret = std::system(BuildKillPattern("running", "slam.launch.py").c_str());
        if (ret != 0)
        {
            ss << "[Command]: Failed to kill slam. Return code: " << ret << std::endl;
            info = ss.str();
            // return false;
        }

        status_ = Status::IDLE;
        break;
    }
    case Type::AUTO_START:
    {
        if (status_ != Status::IDLE)
        {
            ss << "[Command]: Cannot start auto_drive when not idle. Current status: " << status_ << std::endl;
            info = ss.str();
            return false;
        }

        int ret = std::system(
            BuildTerminalLaunchCommand(BuildRos2LaunchCommand("running", "auto_drive.launch.py")).c_str());
        if (ret != 0)
        {
            ss << "[Command]: Failed to start auto_drive. Return code: " << ret << std::endl;
            info = ss.str();
            return false;
        }

        status_ = Status::AUTO;
        break;
    }
    case Type::AUTO_END:
    {
        if (status_ != Status::AUTO)
        {
            ss << "[Command]: Cannot end auto_drive when not navigating. Current status: " << status_ << std::endl;
            info = ss.str();
            return false;
        }

        int ret = std::system(BuildKillPattern("running", "auto_drive.launch.py").c_str());
        if (ret != 0)
        {
            ss << "[Command]: Failed to end auto_drive. Return code: " << ret << std::endl;
            info = ss.str();
            // return false;
        }

        status_ = Status::IDLE;
        break;
    }
    default:
        break;
    }

    ss << "[Command]: " << type << " executed successfully. Current status: " << status_ << std::endl;
    info = ss.str();
    return true;
}

void Command::ResetStatus()
{
    switch (status_)
    {
    case Status::FOLLOW:
        // Reserved protocol value; the current SCOUT MINI entry never enters this state.
        break;
    case Status::SLAM:
        std::system(BuildKillPattern("running", "slam.launch.py").c_str());
        break;
    case Status::AUTO:
        std::system(BuildKillPattern("running", "auto_drive.launch.py").c_str());
        break;
    default:
        break;
    }

    status_ = Status::IDLE;
}
