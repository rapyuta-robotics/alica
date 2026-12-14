#pragma once

#include <cstdint>
#include <string>
#include <variant>
#include <vector>

namespace alica::debug
{

/**
 * Breakpoint types supported by the debug module.
 */
enum class BreakpointType
{
    StateEntry,         ///< Pause when a specific state becomes active
    TransitionCondition ///< Pause when a specific transition condition evaluates true
};

/**
 * A debug breakpoint.
 */
struct Breakpoint
{
    int64_t id; ///< Server-assigned unique ID
    BreakpointType type;
    int64_t targetId; ///< State ID or Transition ID in the model
    bool enabled = true;
};

/**
 * A single blackboard entry serialized for debug transport.
 */
struct BlackboardEntry
{
    std::string key;
    std::string type;      ///< C++ type name
    std::string valueJson; ///< JSON-serialized value
};

/**
 * Snapshot of a single RunningPlan node in the execution tree.
 */
struct RunningPlanSnapshot
{
    std::string runtimeId; ///< Stable ID for this debug session (derived from pointer)
    int64_t planId = 0;
    std::string planName;
    int64_t stateId = 0; ///< 0 if no active state (pure behaviour)
    std::string stateName;
    std::string status; ///< "running", "success", "failure"
    bool isBehaviour = false;
    std::vector<RunningPlanSnapshot> children;
};

/**
 * Information about a breakpoint hit event.
 */
struct BreakpointHitInfo
{
    int64_t breakpointId;
    BreakpointType type;
    int64_t targetId;
    int64_t planId;
    int64_t stateId;
};

} // namespace alica::debug
