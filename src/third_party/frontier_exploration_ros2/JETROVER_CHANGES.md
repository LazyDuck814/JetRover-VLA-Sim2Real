# JetRover modifications

This distribution omits the optional RViz control panel, upstream GitHub workflows, issue templates, funding configuration and legacy notes. The bundled README reflects these changes.

Based on [frontier_exploration_ros2](https://github.com/mertgulerx/frontier_exploration_ros2/tree/11864e4ac6789dc81fd71bad51e43339c01deca2) (Apache-2.0). JetRover changes cover frontier search, map handling, dispatch, suppression, preemption and tests.

- include/frontier_exploration_ros2/frontier_explorer_core.hpp
- include/frontier_exploration_ros2/frontier_explorer_node.hpp
- src/frontier_explorer_core_dispatch.cpp
- src/frontier_explorer_core_frontiers.cpp
- src/frontier_explorer_core_maps.cpp
- src/frontier_explorer_core_suppression.cpp
- src/frontier_explorer_node.cpp
- test/test_frontier_snapshot_and_search.cpp
- test/test_frontier_suppression.cpp
- test/test_preemption_flow.cpp
