// ROS 2 grid_map omits the ROS 1 MedianFillFilter used by Scout_ws.
// Fill only NaNs admitted by the inpaint mask, with a finite circular median.
#include <filters/filter_base.hpp>
#include <grid_map_core/grid_map_core.hpp>
#include <grid_map_core/iterators/CircleIterator.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <algorithm>
#include <cmath>

namespace legacy_grid_map
{
class MedianFillFilter : public filters::FilterBase<grid_map::GridMap>
{
  std::string input_, output_, mask_;
  double radius_{0.8};
  bool existing_{false};
  bool configure() override {
    return getParam("input_layer",input_) && getParam("output_layer",output_) &&
      getParam("fill_mask_layer",mask_) && getParam("fill_hole_radius",radius_) &&
      getParam("filter_existing_values",existing_) && std::isfinite(radius_) && radius_>0;
  }
  bool update(const grid_map::GridMap & input,grid_map::GridMap & output) override {
    if(!input.exists(input_)||!input.exists(mask_)) return false;
    output=input;
    output.add(output_,input[input_]);
    for(grid_map::GridMapIterator it(input);!it.isPastEnd();++it) {
      if((!existing_&&std::isfinite(input.at(input_,*it)))||!std::isfinite(input.at(mask_,*it))) continue;
      grid_map::Position xy; input.getPosition(*it,xy);
      std::vector<float> values;
      for(grid_map::CircleIterator near(input,xy,radius_);!near.isPastEnd();++near) {
        const float value=input.at(input_,*near);
        if(std::isfinite(value)) values.push_back(value);
      }
      if(values.empty()) continue;
      auto middle=values.begin()+values.size()/2;
      std::nth_element(values.begin(),middle,values.end());
      output.at(output_,*it)=*middle;
    }
    return true;
  }
};
}  // namespace legacy_grid_map
PLUGINLIB_EXPORT_CLASS(legacy_grid_map::MedianFillFilter, filters::FilterBase<grid_map::GridMap>)
