#pragma once

#include "BreakpointManager.h"
#include "SnapshotBuilder.h"

#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <unordered_map>

namespace alica
{
class AlicaContext;
class PlanBase;
class RunningPlan;
} // namespace alica

namespace alica::debug
{

/// Callback types for notifying the ROS/transport layer
using SnapshotCallback = std::function<void(const RunningPlanSnapshot& snapshot, uint64_t tick)>;
using BreakpointHitCallback = std::function<void(const BreakpointHitInfo& info)>;
using PauseCallback = std::function<void()>;
using ResumeCallback = std::function<void()>;

/**
 * Top-level debug session manager for the ALICA engine.
 *
 * Owned by AlicaContext. Orchestrates breakpoints, snapshots, and pause/resume
 * using the existing PlanBase step infrastructure.
 *
 * ## Zero-overhead guarantee
 * When no debugger is attached (_attached == false), all hook methods
 * (onTickComplete, onStateEntry, onTransitionConditionTrue) return immediately
 * with a single atomic load — effectively zero overhead.
 *
 * ## Thread safety
 * - BreakpointManager uses its own mutex
 * - Snapshot building acquires RunningPlan read-locks
 * - Callbacks are dispatched under _callbackMutex
 * - onTickComplete runs on the engine thread
 */
class DebugContext
{
public:
    explicit DebugContext(AlicaContext& alicaCtx);
    ~DebugContext();

    // Non-copyable, non-movable
    DebugContext(const DebugContext&) = delete;
    DebugContext& operator=(const DebugContext&) = delete;

    // ─── Session lifecycle ─────────────────────────────────

    /**
     * Activate the debug session. Called when a client connects.
     * @return false if already attached
     */
    bool attach();

    /**
     * Deactivate the debug session. Resumes engine if paused.
     */
    void detach();

    /**
     * Check if a debug client is currently attached.
     */
    bool isAttached() const { return _attached.load(std::memory_order_acquire); }

    // ─── Execution control ─────────────────────────────────

    /**
     * Pause the engine after the current tick completes.
     * Uses PlanBase step mode.
     */
    void pause();

    /**
     * Resume continuous engine execution.
     */
    void resume();

    /**
     * Execute exactly one engine tick, then pause again.
     */
    void step();

    // ─── Breakpoints ───────────────────────────────────────

    int64_t setBreakpoint(BreakpointType type, int64_t targetId);
    bool clearBreakpoint(int64_t breakpointId);
    void clearAllBreakpoints();

    // ─── Introspection ─────────────────────────────────────

    /**
     * Get a snapshot of the current running plan tree.
     */
    RunningPlanSnapshot getSnapshot() const;

    /**
     * Read blackboard values from a specific running plan node.
     * @param runtimeId The runtime ID string identifying the node
     */
    std::vector<BlackboardEntry> readBlackboard(const std::string& runtimeId) const;

    /**
     * Write a blackboard value at a specific running plan node.
     */
    bool writeBlackboard(const std::string& runtimeId, const std::string& key, const std::string& valueJson);

    // ─── Transition forcing ────────────────────────────────

    /**
     * Force a specific transition to fire on the next tick.
     * @return true if the transition was found and queued
     */
    bool forceTransition(int64_t transitionId);

    // ─── Callbacks (set by ROS bridge layer) ───────────────

    void setSnapshotCallback(SnapshotCallback cb);
    void setBreakpointHitCallback(BreakpointHitCallback cb);
    void setPauseCallback(PauseCallback cb);
    void setResumeCallback(ResumeCallback cb);

    // ─── Engine hooks (called by engine internals) ─────────

    /**
     * Called by PlanBase after each tick completes.
     * Builds and publishes snapshot, checks breakpoints.
     */
    void onTickComplete(uint64_t tickCount);

    /**
     * Called when a RunningPlan transitions to a new state.
     * Checks state-entry breakpoints.
     *
     * @param rp      The RunningPlan that moved states
     * @param stateId The ID of the new state
     */
    void onStateEntry(const RunningPlan* rp, int64_t stateId);

    /**
     * Called when a transition condition evaluates to true.
     * Checks transition-condition breakpoints.
     *
     * @param transitionId The model transition ID
     * @param rp           The RunningPlan being evaluated
     * @param stateId      The current state ID
     */
    void onTransitionConditionTrue(int64_t transitionId, const RunningPlan* rp, int64_t stateId);

private:
    AlicaContext& _alicaCtx;
    BreakpointManager _breakpoints;

    std::atomic<bool> _attached{false};
    std::atomic<bool> _paused{false};

    // Callbacks
    mutable std::mutex _callbackMutex;
    SnapshotCallback _snapshotCb;
    BreakpointHitCallback _breakpointHitCb;
    PauseCallback _pauseCb;
    ResumeCallback _resumeCb;

    // Runtime ID tracking for stable identification across ticks
    mutable std::mutex _runtimeIdMutex;
    mutable std::unordered_map<const RunningPlan*, std::string> _runtimeIds;
    mutable uint64_t _nextRuntimeId = 1;

    /**
     * Find a RunningPlan by its debug runtime ID.
     * Searches the current tree using the cached mapping.
     */
    const RunningPlan* findByRuntimeId(const std::string& runtimeId) const;
    RunningPlan* findMutableByRuntimeId(const std::string& runtimeId);

    /**
     * Get or create a stable runtime ID for a RunningPlan pointer.
     */
    std::string getOrCreateRuntimeId(const RunningPlan* rp) const;

    /**
     * Fire a breakpoint hit: pause engine and notify callback.
     */
    void fireBreakpointHit(const BreakpointHitInfo& info);
};

} // namespace alica::debug
