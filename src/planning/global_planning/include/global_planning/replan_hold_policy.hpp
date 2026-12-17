#pragma once

#include <cstdint>

namespace global_replan
{
enum class ReplanAction { HoldPrevious, WaitStopped, InvalidateAndReplanNow, ReplanNow };

struct ReplanDecisionInput
{
    bool continuous_terrain{false};
    bool has_route{false};
    bool safe_to_hold{false};
    bool cooling_down{false};
    double since_last_replan_sec{0.0};
    double replan_interval_sec{0.50};
    double urgent_replan_min_interval_sec{0.10};
    bool map_changed{false};
    bool pose_changed{false};
};

inline ReplanAction decideReplanAction(const ReplanDecisionInput & in)
{
    const bool can_hold = in.has_route && in.safe_to_hold;
    if (can_hold && in.cooling_down) return ReplanAction::HoldPrevious;
    if (in.since_last_replan_sec < in.replan_interval_sec) {
        if (can_hold && in.continuous_terrain) return ReplanAction::HoldPrevious;
        if (in.continuous_terrain && in.has_route && !in.safe_to_hold &&
            in.since_last_replan_sec >= in.urgent_replan_min_interval_sec)
            return ReplanAction::InvalidateAndReplanNow;
        return ReplanAction::WaitStopped;
    }
    if (!in.has_route && !in.map_changed && !in.pose_changed) return ReplanAction::WaitStopped;
    if (in.continuous_terrain && in.has_route && !in.safe_to_hold)
        return ReplanAction::InvalidateAndReplanNow;
    return ReplanAction::ReplanNow;
}

inline bool localCellClearForHold(std::int8_t cost, bool continuous_terrain, int hard_min)
{
    return cost >= 0 && (continuous_terrain ? cost < hard_min : cost <= 50);
}
}  // namespace global_replan
