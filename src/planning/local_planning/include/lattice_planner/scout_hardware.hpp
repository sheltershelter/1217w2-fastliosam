#pragma once

namespace scout_hardware
{
struct PassCorridor {
    double rear_edge;
    double half_width;
};

inline PassCorridor passCorridor(bool footprint, bool recovery_limits, double radius,
                                 double front_spacing, double rear_spacing, double margin)
{
    return footprint ? PassCorridor{-(rear_spacing + radius), radius + margin} :
        PassCorridor{-(front_spacing + radius), recovery_limits ? radius + 0.90 : 1.50};
}

inline bool cellOverlapsPassCorridor(double x, double y, double resolution,
                                     PassCorridor corridor, double forward_edge)
{
    return x + resolution > corridor.rear_edge && x < forward_edge &&
        y < corridor.half_width && y + resolution > -corridor.half_width;
}

}  // namespace scout_hardware
