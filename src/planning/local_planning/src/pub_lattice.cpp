#include "lattice_planner/lattice_planner.h"

void Lattice::PubPdtPath(void)
{
    if (!AuthorizeObstacleResume()) {
        InvalidateTrajectory();
        return;
    }
    path_pdt_msg.header.stamp = source_path_stamp_;
    if (!PublishSpeedLimitedPath()) {
        InvalidateTrajectory();
        return;
    }
    if (slow_curve_active_) {
        nav_msgs::msg::Path stop;
        stop.header = path_pdt_msg.header;
        PathPdtPub->publish(stop);
    } else {
        PathPdtPub->publish(path_pdt_msg);
    }
    if (path_pdt_msg.poses.empty()) {
        PublishNavigationMode(NavigationFallback::BLOCKED);
    } else if (ins_gap_) {
        PublishNavigationMode(NavigationFallback::INS_GAP);
    } else if (fallback_pub_) {
        normal_goal_stamp_ = source_path_stamp_;
        have_normal_path_ = true;
        PublishNavigationMode(NavigationFallback::NORMAL);
    }
}

void Lattice::PubPdtPath_Veh(void)
{
    path_pdt_veh_msg.header.stamp = rclcpp::Time(0);
    PdtPathVehPub->publish(path_pdt_veh_msg);
}

void Lattice::PubPathLocal_Veh(void)
{
    path_local_veh_msg.header.stamp = rclcpp::Time(0);
    PathLocalVehPub->publish(path_local_veh_msg);
}

void Lattice::PubOffsetRefPath_Veh(void)
{
    offset_ref_path_veh_msg.header.stamp = rclcpp::Time(0);
    OffsetRefPathVehPub->publish(offset_ref_path_veh_msg);
}

void Lattice::PubLocalPathCluster(void)
{
    LocalPathCluster_msg.header.stamp = node_->now();
    LocalPathClusterPub->publish(LocalPathCluster_msg);
}
