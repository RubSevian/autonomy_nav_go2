/**
 * @file queued_goal_lifecycle.h
 * @brief Queued goal lifecycle interfaces, state and value helpers.
 */
#ifndef FAR_PLANNER_QUEUED_GOAL_LIFECYCLE_H
#define FAR_PLANNER_QUEUED_GOAL_LIFECYCLE_H

#include <cstdint>

/**
 * @brief Pending navigation goal retained until graph/start-node prerequisites are ready.
 */
class QueuedGoalLifecycle {
 public:
  /**
   * @brief Retain the current navigation goal until its graph prerequisites become ready.
   */
  void Queue() { pending_ = true; ++queued_revision_; }
  /**
   * @brief Consume the queued goal only when the graph and start-node conditions permit it.
   * @param[in] vgraph_ready Whether vgraph ready is selected for this operation.
   * @param[in] graph_nonempty Whether graph nonempty is selected for this operation.
   * @param[in] start_valid Whether start valid is selected for this operation.
   * @return True when the documented check or admission condition holds; false otherwise.
   */
  bool ConsumeIfReady(bool vgraph_ready, bool graph_nonempty, bool start_valid) {
    if (!pending_ || !vgraph_ready || !graph_nonempty || !start_valid) return false;
    pending_ = false; ++consumed_revision_; return true;
  }
  /**
   * @brief Clear the retained pending operation or geometry state.
   */
  void Clear() { pending_ = false; }
  /**
   * @brief Read pending from the current stored state.
   * @return Current `pending_` value.
   */
  bool pending() const { return pending_; }
  /**
   * @brief Read queued revision from the current stored state.
   * @return Current `queued_revision_` value.
   */
  std::uint64_t queued_revision() const { return queued_revision_; }
  /**
   * @brief Read consumed revision from the current stored state.
   * @return Current `consumed_revision_` value.
   */
  std::uint64_t consumed_revision() const { return consumed_revision_; }
 private:
  bool pending_ = false;
  std::uint64_t queued_revision_ = 0;
  std::uint64_t consumed_revision_ = 0;
};

#endif
