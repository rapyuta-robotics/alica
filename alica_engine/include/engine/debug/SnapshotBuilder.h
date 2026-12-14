#pragma once

#include "DebugTypes.h"

#include <string>
#include <vector>

namespace alica
{
class RunningPlan;
}

namespace alica::debug
{

/**
 * Builds structured snapshots of the RunningPlan tree for debug transport.
 *
 * All methods are static and acquire RunningPlan read-locks as needed.
 */
class SnapshotBuilder
{
public:
    /**
     * Build a complete snapshot of the running plan tree.
     * Walks the tree recursively, acquiring read locks on each node.
     *
     * @param root The root RunningPlan node
     * @return Complete tree snapshot
     */
    static RunningPlanSnapshot buildSnapshot(const RunningPlan* root);

    /**
     * Read all blackboard entries from a specific RunningPlan.
     *
     * @param rp The RunningPlan to inspect
     * @return Vector of serialized blackboard entries
     */
    static std::vector<BlackboardEntry> readBlackboard(const RunningPlan* rp);

    /**
     * Write a single blackboard entry value.
     *
     * @param rp       The RunningPlan whose blackboard to modify
     * @param key      The blackboard key name
     * @param valueJson JSON-serialized new value
     * @return true if write succeeded, false if key not found
     */
    static bool writeBlackboard(RunningPlan* rp, const std::string& key, const std::string& valueJson);

private:
    /**
     * Build a snapshot for a single node and recurse into children.
     */
    static RunningPlanSnapshot snapshotNode(const RunningPlan* rp);
};

} // namespace alica::debug
