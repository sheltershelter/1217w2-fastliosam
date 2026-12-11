#pragma once

namespace legacy_grid_map
{
class InternalTerrainPass
{
public:
  InternalTerrainPass();
  ~InternalTerrainPass();
  InternalTerrainPass(const InternalTerrainPass &) = delete;
  InternalTerrainPass & operator=(const InternalTerrainPass &) = delete;

private:
  bool previous_;
};
}  // namespace legacy_grid_map
