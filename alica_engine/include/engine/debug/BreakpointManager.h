#pragma once

#include "DebugTypes.h"

#include <mutex>
#include <optional>
#include <unordered_map>
#include <vector>

namespace alica::debug
{

/**
 * Manages breakpoints for the ALICA debug module.
 *
 * Thread-safe: uses its own mutex, independent of engine locks.
 * All operations are O(1) for check, O(n) only for getBreakpoints().
 */
class BreakpointManager
{
public:
    /**
     * Add a breakpoint.
     * @param type  BreakpointType::StateEntry or BreakpointType::TransitionCondition
     * @param targetId  The model state ID or transition ID
     * @return Assigned breakpoint ID
     */
    int64_t addBreakpoint(BreakpointType type, int64_t targetId);

    /**
     * Remove a breakpoint by its assigned ID.
     * @return true if removed, false if not found
     */
    bool removeBreakpoint(int64_t breakpointId);

    /**
     * Remove all breakpoints.
     */
    void clearAll();

    /**
     * Check if a state-entry breakpoint should fire.
     * Called by the engine when a RunningPlan enters a new state.
     *
     * @param stateId The state being entered
     * @param planId  The plan containing the state
     * @return BreakpointHitInfo if a breakpoint matches, nullopt otherwise
     */
    std::optional<BreakpointHitInfo> checkStateEntry(int64_t stateId, int64_t planId) const;

    /**
     * Check if a transition-condition breakpoint should fire.
     * Called by the engine when a transition condition evaluates to true.
     *
     * @param transitionId The transition whose condition fired
     * @param planId       The plan containing the transition
     * @param stateId      The current state (source of the transition)
     * @return BreakpointHitInfo if a breakpoint matches, nullopt otherwise
     */
    std::optional<BreakpointHitInfo> checkTransitionCondition(int64_t transitionId, int64_t planId, int64_t stateId) const;

    /**
     * Get all active breakpoints (for UI synchronization).
     */
    std::vector<Breakpoint> getBreakpoints() const;

private:
    mutable std::mutex _mutex;
    std::unordered_map<int64_t, Breakpoint> _breakpoints;  // id → breakpoint
    std::unordered_map<int64_t, int64_t> _stateIndex;      // stateId → bp id
    std::unordered_map<int64_t, int64_t> _transitionIndex; // transId → bp id
    int64_t _nextId = 1;
};

} // namespace alica::debug
