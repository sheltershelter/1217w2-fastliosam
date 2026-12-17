#include <gtest/gtest.h>
#include "global_planning/replan_hold_policy.hpp"

using global_replan::ReplanAction;
using global_replan::ReplanDecisionInput;
using global_replan::decideReplanAction;

TEST(ReplanHold, FreshCheckedCorridorIsHeldDuringRetryInterval)
{
    ReplanDecisionInput in{true, true, true, false, 0.177};
    EXPECT_EQ(decideReplanAction(in), ReplanAction::HoldPrevious);
    in.since_last_replan_sec = 0.60;
    in.cooling_down = true;
    EXPECT_EQ(decideReplanAction(in), ReplanAction::HoldPrevious);
    in.cooling_down = false;
    EXPECT_EQ(decideReplanAction(in), ReplanAction::ReplanNow);
    in.since_last_replan_sec = 0.177;
    in.continuous_terrain = false;
    EXPECT_EQ(decideReplanAction(in), ReplanAction::WaitStopped);  // No new cap in legacy mode.
}

TEST(ReplanHold, UnsafeRouteMustBeInvalidatedBeforeContinuousReplan)
{
    ReplanDecisionInput in{true, true, false, true, 0.177};
    EXPECT_EQ(decideReplanAction(in), ReplanAction::InvalidateAndReplanNow);
    in.since_last_replan_sec = 0.05;
    EXPECT_EQ(decideReplanAction(in), ReplanAction::WaitStopped);
    in.since_last_replan_sec = 0.60;
    EXPECT_EQ(decideReplanAction(in), ReplanAction::InvalidateAndReplanNow);
    in.continuous_terrain = false;
    EXPECT_EQ(decideReplanAction(in), ReplanAction::ReplanNow);
    in.since_last_replan_sec = 0.177;
    EXPECT_EQ(decideReplanAction(in), ReplanAction::WaitStopped);
}

TEST(ReplanHold, DoesNotSpinOnUnchangedInputsWithNoRoute)
{
    ReplanDecisionInput in{true, false, false, false, 0.60};
    EXPECT_EQ(decideReplanAction(in), ReplanAction::WaitStopped);
    in.map_changed = true;
    EXPECT_EQ(decideReplanAction(in), ReplanAction::ReplanNow);
}

TEST(ReplanHold, SoftCostsAreNotSolidButUnknownAndHardCostsNeverClear)
{
    using global_replan::localCellClearForHold;
    for (auto c : {-1, 99, 100}) {
        EXPECT_FALSE(localCellClearForHold(c, true, 99));
        EXPECT_FALSE(localCellClearForHold(c, false, 99));
    }
    EXPECT_TRUE(localCellClearForHold(50, false, 99));
    for (auto c : {60, 98}) {
        EXPECT_TRUE(localCellClearForHold(c, true, 99));
        EXPECT_FALSE(localCellClearForHold(c, false, 99));
    }
}
