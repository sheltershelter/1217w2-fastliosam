#include "grid_cost_map/internal_terrain_pass.h"

#include <cmath>
#include <string>

#include <filters/filter_base.hpp>
#include <grid_map_core/grid_map_core.hpp>
#include <grid_map_core/iterators/SlidingWindowIterator.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <pluginlib/class_loader.hpp>

namespace legacy_grid_map
{
namespace
{
thread_local bool internal_terrain_pass = false;
}

InternalTerrainPass::InternalTerrainPass()
: previous_(internal_terrain_pass)
{
  internal_terrain_pass = true;
}

InternalTerrainPass::~InternalTerrainPass()
{
  internal_terrain_pass = previous_;
}

class SlopeDeviationFilter : public filters::FilterBase<grid_map::GridMap>
{
  bool configure() override
  {
    std::string expression, edge_handling;
    bool compute_empty_cells = false;
    return getParam("input_layer", input_) && getParam("output_layer", output_) &&
           getParam("expression", expression) &&
           expression == "sqrt(sumOfFinites(square(slope - meanOfFinites(slope))) ./ numberOfFinites(slope))" &&
           getParam("edge_handling", edge_handling) && edge_handling == "crop" &&
           getParam("compute_empty_cells", compute_empty_cells) && !compute_empty_cells &&
           getParam("window_length", length_) && std::isfinite(length_) && length_ > 0;
  }

  bool update(const grid_map::GridMap & input, grid_map::GridMap & output) override
  {
    if (!input.exists(input_)) return false;
    output = input;
    output.add(output_);
    grid_map::SlidingWindowIterator window(
      input, input_, grid_map::SlidingWindowIterator::EdgeHandling::CROP);
    window.setWindowLength(input, length_);
    // Humble's legacy plugin evaluates each window, including empty centers.
    for (; !window.isPastEnd(); ++window) {
      const grid_map::Matrix values = window.getData();
      const float mean = values.meanOfFinites();
      const grid_map::Matrix squared = (values.array() - mean).square();
      output.at(output_, *window) = std::sqrt(squared.sumOfFinites() / values.numberOfFinites());
    }
    return true;
  }

  std::string input_, output_;
  double length_{0.0};
};

class ClearanceInpaintFilter : public filters::FilterBase<grid_map::GridMap>
{
  using Base = filters::FilterBase<grid_map::GridMap>;

  bool configure() override
  {
    original_ = loader_.createUniqueInstance("gridMapCv/InpaintFilter");
    return original_->configure(param_prefix_, getName(), logging_interface_, params_interface_) &&
           getParam("input_layer", input_) && getParam("output_layer", output_);
  }

  bool update(const grid_map::GridMap & input, grid_map::GridMap & output) override
  {
    if (internal_terrain_pass && input.exists(input_)) {
      const auto & heights = input[input_];
      if (heights.array().isFinite().any() &&
          std::isfinite(heights.maxCoeffOfFinites() - heights.minCoeffOfFinites())) {
        // The legacy 8-bit RGB inpaint output is finite at every cell for a
        // finite height range. The internal median fill only reads that mask.
        output = input;
        output.setBasicLayers({});
        output.add(output_, 0.0);
        return true;
      }
    }
    return original_->update(input, output);
  }

  pluginlib::ClassLoader<Base> loader_{"filters", "filters::FilterBase<grid_map::GridMap>"};
  pluginlib::UniquePtr<Base> original_;
  std::string input_, output_;
};
}  // namespace legacy_grid_map

PLUGINLIB_EXPORT_CLASS(legacy_grid_map::SlopeDeviationFilter, filters::FilterBase<grid_map::GridMap>)
PLUGINLIB_EXPORT_CLASS(legacy_grid_map::ClearanceInpaintFilter, filters::FilterBase<grid_map::GridMap>)
