
#include "lattice_planner/terrain_slope.hpp"
#include <vector>
#include <limits>
#include <deque>
using namespace std;
struct Node {double x,y,s;};
struct Sample {double cost,speed,unknown_factor,curvature,clearance,roll,uphill_pitch,downhill_pitch;};
extern "C" int run(int N,double* input,double* output,double reduction,double reaction,double age,double dec,double entry){
constexpr bool slow_curve=false,use_normals=true,terrain_envelope_delay_preview_=true,start_turn_active_=false;
constexpr double terrain_cruise_speed_=0.8,terrain_unknown_speed_=0.30,terrain_max_lateral_acceleration_=0.8,W_MAX=0.3,terrain_acceleration_=0.5,RATE=10;
const double terrain_speed_reduction_=reduction, terrain_deceleration_=dec;
const size_t first=0;
const double accel_cap=numeric_limits<double>::infinity();
struct {float u;} state_now{float(entry)};
terrain_slope::SlopeParams terrain_slope_params_;
auto UseFrenetTerrainMode=[](){return true;};
vector<Sample> samples;
vector<Node> path;
for(int i=0;i<N;i++){
 auto p=input+7*i;
 double terrain=p[1],curvature=p[2],roll=p[3],uphill_pitch=p[4],downhill_pitch=p[5];
 bool analytic=true;
 const double grip=1-terrain_speed_reduction_*terrain;
 double slope_cap,lateral_acc;
 if(uphill_pitch>terrain_slope_params_.max_pitch_rad || !terrain_slope::applySlopeSpeedLimits(roll,downhill_pitch,terrain_slope_params_,.8,.30,.8,grip,slope_cap,lateral_acc))return i+1;
        double limit = std::min({terrain_cruise_speed_ * grip, slope_cap,
            std::sqrt(lateral_acc / std::max(curvature, 1e-4))});
        if (analytic) limit = std::min(limit, double(W_MAX) / std::max(curvature, 1e-4));

 output[i*2]=limit;
 samples.push_back({terrain,limit,0,curvature,0,roll,uphill_pitch,downhill_pitch});
 path.push_back({0,0,p[0]});
}
    const auto acceleration = [&](std::size_t i) {
        return std::min(accel_cap, use_normals ? terrain_slope::effectiveAcceleration(terrain_acceleration_,
            samples[i].uphill_pitch, terrain_slope_params_.climb_ref_mps2) : terrain_acceleration_);
    };
    const auto accelerated = [&](std::size_t i, double v, double ds) {
        // A slow profile carries a ceiling. At station zero the tracker ramps
        // from its last command even when measured speed remains zero.
        if (slow_curve && i == 0) return samples.front().speed;
        return std::sqrt(v*v + 2.0*acceleration(i)*ds);
    };

const double total_delay=reaction+age;
    const double delay_distance = std::max(0.0f, state_now.u) * total_delay;
    if (terrain_envelope_delay_preview_ && total_delay > 0.0) {
        const double start_distance = std::max(double(std::hypot(path[first].x, path[first].y)),
            UseFrenetTerrainMode() && !start_turn_active_ ? 0.10 : 0.0);
        double env_speed = std::max(0.0f, state_now.u);
        std::vector<double> delayed_limits;
        delayed_limits.reserve(samples.size());
        for (std::size_t i = 0; i < samples.size(); ++i) {
            const double ds = i == 0 ? std::max(start_distance, env_speed / RATE) :
                path[first + i].s - path[first + i - 1].s;
            env_speed = std::min(samples[i].speed, accelerated(i, env_speed, ds));
            const double station = path[first + i].s;
            const double end_station = station + env_speed * total_delay;
            double limit = samples[i].speed;
            for (std::size_t j = i + 1; j < samples.size() && path[first + j].s <= end_station; ++j)
                limit = std::min(limit, samples[j].speed);
            delayed_limits.push_back(limit);
        }
        for (std::size_t i = 0; i < samples.size(); ++i) samples[i].speed = delayed_limits[i];
    } else if (delay_distance > 0.0) {
        std::deque<std::size_t> minimum;
        std::vector<double> delayed_limits;
        delayed_limits.reserve(samples.size());
        std::size_t next = 0;
        for (std::size_t i = 0; i < samples.size(); ++i) {
            while (!minimum.empty() && minimum.front() < i) minimum.pop_front();
            while (next < samples.size() && path[first + next].s - path[first + i].s <= delay_distance) {
                while (!minimum.empty() && samples[minimum.back()].speed >= samples[next].speed)
                    minimum.pop_back();
                minimum.push_back(next++);
            }
            delayed_limits.push_back(samples[minimum.front()].speed);
        }
        for (std::size_t i = 0; i < samples.size(); ++i) samples[i].speed = delayed_limits[i];
    }
    // Ordinary Frenet paths retain their initial prediction step. For slow
    // paths delay preview and backward braking can still reduce the first cap.
    const double start_distance = std::max(double(std::hypot(path[first].x, path[first].y)),
        UseFrenetTerrainMode() && !start_turn_active_ ? 0.10 : 0.0);
    double speed = std::max(0.0f, state_now.u);
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const double ds = i == 0 ? std::max(start_distance, speed / RATE) :
            path[first + i].s - path[first + i - 1].s;
        samples[i].speed = std::min(samples[i].speed, accelerated(i, speed, ds));
        speed = samples[i].speed;
    }
    for (std::size_t i = samples.size() - 1; i > 0; --i) {
        const double ds = path[first + i].s - path[first + i - 1].s;
        speed = samples[i].speed;
        const double deceleration = std::min(accel_cap, use_normals ? terrain_slope::effectiveDeceleration(terrain_deceleration_,
            std::min(samples[i].downhill_pitch, samples[i - 1].downhill_pitch),
            terrain_slope_params_.brake_ref_mps2) : terrain_deceleration_);
        samples[i - 1].speed = std::min(samples[i - 1].speed,
            std::sqrt(speed * speed + 2.0 * deceleration * ds));
    }

for(int i=0;i<N;i++)output[i*2+1]=samples[i].speed;
return 0;
}