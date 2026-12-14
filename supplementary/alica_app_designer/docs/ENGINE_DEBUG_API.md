# ALICA Engine Debug API

Specifies the C++ debug module to be added to **rapyuta-robotics/alica** (alica_engine).

---

## 1. Overview

The debug module adds interactive debugging to the ALICA engine with zero overhead when
no debugger is attached. It leverages the existing step-mode infrastructure (`PlanBase::_stepEngine`,
`AlicaContext::stepEngine()`) and extends it with breakpoints, tree snapshots, and blackboard
read/write.

### File Layout (in `alica/alica_engine/`)

```
include/engine/debug/
  DebugContext.h           — Top-level debug session manager
  BreakpointManager.h     — Breakpoint storage and evaluation
  SnapshotBuilder.h       — Serialize RunningPlan tree to structured data
  DebugTypes.h            — Shared enums and structs

src/engine/debug/
  DebugContext.cpp
  BreakpointManager.cpp
  SnapshotBuilder.cpp
```

---

## 2. DebugTypes.h

```cpp
#pragma once
#include <cstdint>
#include <string>
#include <vector>
#include <variant>

namespace alica::debug {

enum class BreakpointType {
    StateEntry,           // Pause when a specific state becomes active
    TransitionCondition   // Pause when a specific transition's condition evals true
};

struct Breakpoint {
    int64_t id;                // Unique breakpoint ID (assigned by server)
    BreakpointType type;
    int64_t targetId;          // State ID or Transition ID in the model
    bool enabled = true;
};

struct BlackboardEntry {
    std::string key;
    std::string type;          // C++ type name
    std::string valueJson;     // JSON-serialized value
};

struct RunningPlanSnapshot {
    std::string runtimeId;     // Pointer-based unique ID for this session
    int64_t planId;
    std::string planName;
    int64_t stateId;           // 0 if no active state (behaviour)
    std::string stateName;
    std::string status;        // "running", "success", "failure"
    bool isBehaviour;
    std::vector<RunningPlanSnapshot> children;
};

struct BreakpointHitInfo {
    int64_t breakpointId;
    BreakpointType type;
    int64_t targetId;
    int64_t planId;
    int64_t stateId;
};

} // namespace alica::debug
```

---

## 3. BreakpointManager.h

```cpp
#pragma once
#include "DebugTypes.h"
#include <mutex>
#include <unordered_map>
#include <optional>

namespace alica {
class RunningPlan;
}

namespace alica::debug {

class BreakpointManager {
public:
    /// Add a breakpoint, returns assigned ID
    int64_t addBreakpoint(BreakpointType type, int64_t targetId);

    /// Remove a breakpoint by ID
    bool removeBreakpoint(int64_t breakpointId);

    /// Remove all breakpoints
    void clearAll();

    /// Check if a state-entry breakpoint should fire for the given state ID
    std::optional<BreakpointHitInfo> checkStateEntry(
        int64_t stateId, int64_t planId) const;

    /// Check if a transition-condition breakpoint should fire
    std::optional<BreakpointHitInfo> checkTransitionCondition(
        int64_t transitionId, int64_t planId, int64_t stateId) const;

    /// Get all active breakpoints
    std::vector<Breakpoint> getBreakpoints() const;

private:
    mutable std::mutex _mutex;
    std::unordered_map<int64_t, Breakpoint> _breakpoints;  // id → breakpoint
    std::unordered_map<int64_t, int64_t> _stateIndex;      // stateId → bp id
    std::unordered_map<int64_t, int64_t> _transitionIndex; // transId → bp id
    int64_t _nextId = 1;
};

} // namespace alica::debug
```

---

## 4. SnapshotBuilder.h

```cpp
#pragma once
#include "DebugTypes.h"

namespace alica {
class RunningPlan;
class PlanBase;
}

namespace alica::debug {

class SnapshotBuilder {
public:
    /// Build a snapshot of the entire running plan tree
    static RunningPlanSnapshot buildSnapshot(const RunningPlan* root);

    /// Read all blackboard entries from a specific RunningPlan
    static std::vector<BlackboardEntry> readBlackboard(const RunningPlan* rp);

    /// Write a single blackboard entry (returns false if key not found)
    static bool writeBlackboard(RunningPlan* rp,
                                const std::string& key,
                                const std::string& valueJson);

private:
    static RunningPlanSnapshot snapshotNode(const RunningPlan* rp);
};

} // namespace alica::debug
```

---

## 5. DebugContext.h

The top-level manager, owned by `AlicaContext`. Orchestrates breakpoints, snapshots,
and pause/resume using the existing PlanBase step infrastructure.

```cpp
#pragma once
#include "BreakpointManager.h"
#include "SnapshotBuilder.h"
#include <atomic>
#include <functional>
#include <mutex>

namespace alica {
class AlicaContext;
class PlanBase;
class RunningPlan;
}

namespace alica::debug {

/// Callback types for notifying the ROS bridge layer
using SnapshotCallback = std::function<void(const RunningPlanSnapshot&, uint64_t tick)>;
using BreakpointHitCallback = std::function<void(const BreakpointHitInfo&)>;
using PauseCallback = std::function<void()>;
using ResumeCallback = std::function<void()>;

class DebugContext {
public:
    explicit DebugContext(AlicaContext& alicaCtx);
    ~DebugContext();

    // --- Session lifecycle ---
    bool attach();      // Returns false if already attached
    void detach();
    bool isAttached() const { return _attached.load(); }

    // --- Execution control ---
    void pause();       // Pause engine after current tick
    void resume();      // Resume continuous execution
    void step();        // Execute exactly one tick, then pause

    // --- Breakpoints ---
    int64_t setBreakpoint(BreakpointType type, int64_t targetId);
    bool clearBreakpoint(int64_t breakpointId);
    void clearAllBreakpoints();

    // --- Introspection ---
    RunningPlanSnapshot getSnapshot() const;
    std::vector<BlackboardEntry> readBlackboard(const std::string& runtimeId) const;
    bool writeBlackboard(const std::string& runtimeId,
                         const std::string& key,
                         const std::string& valueJson);

    // --- Transition forcing ---
    bool forceTransition(int64_t transitionId);

    // --- Callbacks (set by ROS bridge layer) ---
    void setSnapshotCallback(SnapshotCallback cb);
    void setBreakpointHitCallback(BreakpointHitCallback cb);

    // --- Called by engine internals (hooks) ---

    /// Called by PlanBase after each tick completes.
    /// Builds snapshot, checks breakpoints, publishes.
    void onTickComplete(uint64_t tickCount);

    /// Called when a RunningPlan enters a new state (from moveState).
    /// Checks state-entry breakpoints.
    void onStateEntry(const RunningPlan* rp, int64_t stateId);

    /// Called when a transition condition evaluates to true.
    /// Checks transition-condition breakpoints.
    void onTransitionConditionTrue(int64_t transitionId,
                                   const RunningPlan* rp,
                                   int64_t stateId);

private:
    AlicaContext& _alicaCtx;
    BreakpointManager _breakpoints;
    std::atomic<bool> _attached{false};
    std::atomic<bool> _paused{false};

    mutable std::mutex _callbackMutex;
    SnapshotCallback _snapshotCb;
    BreakpointHitCallback _breakpointHitCb;

    /// Map from runtime pointer to runtimeId string for stable identification
    mutable std::mutex _runtimeIdMutex;
    std::unordered_map<const RunningPlan*, std::string> _runtimeIds;

    const RunningPlan* findByRuntimeId(const std::string& runtimeId) const;
    std::string getOrCreateRuntimeId(const RunningPlan* rp) const;
};

} // namespace alica::debug
```

---

## 6. Integration Points in Existing Engine

### 6.1 AlicaContext

Add optional `DebugContext` member:

```cpp
// In AlicaContext.h
#include "engine/debug/DebugContext.h"

class AlicaContext {
    // ... existing members ...
    std::unique_ptr<debug::DebugContext> _debugContext;

public:
    debug::DebugContext* getDebugContext() { return _debugContext.get(); }
    void enableDebug();  // Lazy-initializes _debugContext
};
```

### 6.2 PlanBase::run()

After each tick, call the debug hook:

```cpp
// In PlanBase.cpp, inside the main loop after tick processing:
if (auto* dbg = _alicaContext.getDebugContext()) {
    dbg->onTickComplete(_tickCount);
}
```

### 6.3 RunningPlan::moveState()

After state transition completes:

```cpp
// In RunningPlan.cpp, at end of moveState():
if (auto* dbg = /* get debug context */) {
    dbg->onStateEntry(this, nextState->getId());
}
```

### 6.4 Transition condition evaluation

In the rule-book or wherever transitions are evaluated:

```cpp
// After condition evaluates to true:
if (auto* dbg = /* get debug context */) {
    dbg->onTransitionConditionTrue(transition->getId(), rp, rp->getActiveState()->getId());
}
```

---

## 7. ROS Integration Layer

A separate ROS node (or nodelet) wraps DebugContext and exposes it via:

- **Services**: `/alica_debug/{attach,detach,pause,resume,step,set_breakpoint,clear_breakpoint,force_transition,read_blackboard,write_blackboard}`
- **Topics**: `/alica_debug/snapshot` (published each tick), `/alica_debug/breakpoint_hit` (published on BP hit)

This layer lives in a new package `alica_debug_bridge` (or within `oks_alica/base_node`).
It instantiates no engine components — it only calls `AlicaContext::getDebugContext()`.

---

## 8. Zero-Overhead Guarantee

When `_debugContext` is `nullptr` (the default), all hook call sites are a single
null-pointer check — effectively zero overhead. The debug module is only instantiated
when `enableDebug()` is called (triggered by the first `/alica_debug/attach` service call).

---

## 9. Thread Safety

- `BreakpointManager` uses its own mutex for breakpoint CRUD, independent of engine locks.
- `SnapshotBuilder::buildSnapshot()` acquires `RunningPlan::getReadLock()` on each node.
- `writeBlackboard()` acquires `RunningPlan::getWriteLock()`.
- `DebugContext::onTickComplete()` runs on the engine thread; callbacks are dispatched
  asynchronously to avoid blocking the tick.
