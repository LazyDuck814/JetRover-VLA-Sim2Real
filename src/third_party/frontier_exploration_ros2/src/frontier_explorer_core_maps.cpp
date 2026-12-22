// Modified by the JetRover project. See JETROVER_CHANGES.md for the scope of changes.
/*
Copyright 2026 Mert Güler

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
*/

#include "frontier_exploration_ros2/frontier_explorer_core.hpp"

#include "frontier_explorer_core_detail.hpp"

namespace frontier_exploration_ros2
{
namespace
{

bool same_grid_contents(
  const std::optional<OccupancyGrid2d> & previous,
  const OccupancyGrid2d & next)
{
  if (!previous.has_value()) {
    return false;
  }

  const auto & previous_map = previous->map();
  const auto & next_map = next.map();
  const auto & previous_info = previous_map.info;
  const auto & next_info = next_map.info;

  return (
    previous_info.width == next_info.width &&
    previous_info.height == next_info.height &&
    previous_info.resolution == next_info.resolution &&
    previous_info.origin.position.x == next_info.origin.position.x &&
    previous_info.origin.position.y == next_info.origin.position.y &&
    previous_info.origin.orientation.x == next_info.origin.orientation.x &&
    previous_info.origin.orientation.y == next_info.origin.orientation.y &&
    previous_info.origin.orientation.z == next_info.origin.orientation.z &&
    previous_info.origin.orientation.w == next_info.origin.orientation.w &&
    previous_map.data == next_map.data);
}

}  // namespace

void FrontierExplorerCore::refresh_decision_map()
{
  if (!map.has_value()) {
    return;
  }

  const auto previous_decision_map_msg = decision_map_msg;
  const DecisionMapBuildStatus status = build_decision_map(
    *map,
    decision_map_config(),
    decision_map_workspace);
  decision_map_msg = decision_map_workspace.optimized_map_msg;
  if (
    !decision_map.has_value() ||
    previous_decision_map_msg != decision_map_msg ||
    status.geometry_changed)
  {
    decision_map = OccupancyGrid2d(decision_map_msg);
  }

  if (status.output_changed || !decision_map.has_value()) {
    decision_map_generation += 1;
    decision_map_cache_misses += 1;
    frontier_snapshot.reset();
    decision_map_dirty = false;
    if (debug_outputs_enabled() && decision_map_msg) {
      callbacks.publish_optimized_map(*decision_map_msg);
      callbacks.log_debug(
        "decision_map: miss, raw_generation=" + std::to_string(map_generation) +
        ", decision_generation=" + std::to_string(decision_map_generation) +
        ", optimization_enabled=" +
        std::string(frontier_map_optimization_enabled() ? "true" : "false"));
    }
    return;
  }

  decision_map_cache_hits += 1;
  decision_map_dirty = false;
  if (debug_outputs_enabled()) {
    callbacks.log_debug(
      "decision_map: hit, raw_generation=" + std::to_string(map_generation) +
      ", decision_generation=" + std::to_string(decision_map_generation) +
      ", optimization_enabled=" +
      std::string(frontier_map_optimization_enabled() ? "true" : "false"));
  }
}

void FrontierExplorerCore::ingestRawMapUpdate(const OccupancyGrid2d & map_msg)
{
  if (return_to_start_completed && !params.return_to_start_on_complete &&
    !same_grid_contents(map, map_msg))
  {
    return_to_start_completed = false;
  }
  map = map_msg;
  map_generation += 1;
  decision_map_dirty = true;
}

bool FrontierExplorerCore::active_frontier_goal_in_progress() const
{
  return goal_in_progress && active_goal_kind == "frontier";
}

void FrontierExplorerCore::commit_deferred_costmap_search_input_updates()
{
  bool committed_update = false;

  if (pending_costmap_search_input_update) {
    costmap_generation += 1;
    pending_costmap_search_input_update = false;
    committed_update = true;
  }

  if (pending_local_costmap_search_input_update) {
    local_costmap_generation += 1;
    pending_local_costmap_search_input_update = false;
    committed_update = true;
  }

  if (committed_update) {
    frontier_snapshot.reset();
    raw_frontier_debug_cache.reset();
  }
}

void FrontierExplorerCore::processPendingMapUpdate()
{
  if (!goal_in_progress) {
    if (decision_map_dirty || !awaiting_map_refresh) {
      try_send_next_goal();
    }
  } else if (decision_map_dirty) {
    if (active_frontier_goal_in_progress()) {
      consider_preempt_active_goal("map");
    } else if (active_goal_kind == "suppressed_return_to_start") {
      consider_cancel_suppressed_return_to_start();
    }
  }
}

void FrontierExplorerCore::occupancyGridCallback(const OccupancyGrid2d & map_msg)
{
  ingestRawMapUpdate(map_msg);
  refresh_decision_map();
  if (goal_in_progress && active_goal_kind == "frontier") {
    // While navigating a frontier, map updates are routed through preemption policy first.
    consider_preempt_active_goal("map");
    return;
  }
  if (goal_in_progress && active_goal_kind == "suppressed_return_to_start") {
    consider_cancel_suppressed_return_to_start();
    return;
  }
  try_send_next_goal();
}

void FrontierExplorerCore::costmapCallback(const OccupancyGrid2d & map_msg)
{
  update_costmap(map_msg, costmap, pending_costmap_search_input_update);
}

void FrontierExplorerCore::localCostmapCallback(const OccupancyGrid2d & map_msg)
{
  update_costmap(map_msg, local_costmap, pending_local_costmap_search_input_update);
}

void FrontierExplorerCore::update_costmap(
  const OccupancyGrid2d & map_msg,
  std::optional<OccupancyGrid2d> & current_map,
  bool & search_input_changed)
{
  const bool active_frontier = active_frontier_goal_in_progress();
  const bool suppressed_return = goal_in_progress && active_goal_kind == "suppressed_return_to_start";
  search_input_changed = search_input_changed || active_frontier || suppressed_return ||
    !same_grid_contents(current_map, map_msg);
  if (search_input_changed && !params.return_to_start_on_complete && return_to_start_completed) {
    return_to_start_completed = false;
  }
  current_map = map_msg;

  if (active_frontier) {
    active_goal_blocked_reason = params.goal_skip_on_blocked_goal ?
      goal_cost_status(active_goal_target_point()) : std::nullopt;
    if (active_goal_blocked_reason) {
      request_active_goal_cancel(*active_goal_blocked_reason);
    }
    return;
  }
  if (suppressed_return) {
    consider_cancel_suppressed_return_to_start();
    return;
  }

  commit_deferred_costmap_search_input_updates();
  if (params.map_processing_rate_hz <= 0.0 || !decision_map_dirty) {
    try_send_next_goal();
  }
}

}  // namespace frontier_exploration_ros2
