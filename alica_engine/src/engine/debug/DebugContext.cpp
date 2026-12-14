#include "engine/debug/DebugContext.h"

#include "engine/AlicaContext.h"
#include "engine/AlicaEngine.h"
#include "engine/PlanBase.h"
#include "engine/RunningPlan.h"
#include "engine/model/AbstractPlan.h"
#include "engine/model/State.h"

namespace alica::debug
{

DebugContext::DebugContext(AlicaContext& alicaCtx)
        : _alicaCtx(alicaCtx)
{
}

DebugContext::~DebugContext()
{
    if (_attached.load(std::memory_order_acquire)) {
        detach();
    }
}

// ──────────────────────────── Session lifecycle ─────────────────────────────

bool DebugContext::attach()
{
    bool expected = false;
    if (!_attached.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        return false; // already attached
    }

    // Register engine hooks
    _alicaCtx.getEngine().editPlanBase().setTickCompleteCallback([this](uint64_t tickCount) { onTickComplete(tickCount); });
    RunningPlan::setStateEntryCallback([this](const RunningPlan* rp, int64_t stateId) { onStateEntry(rp, stateId); });

    return true;
}

void DebugContext::detach()
{
    if (!_attached.exchange(false, std::memory_order_acq_rel)) {
        return; // wasn't attached
    }

    // Unregister engine hooks
    _alicaCtx.getEngine().editPlanBase().setTickCompleteCallback(nullptr);
    RunningPlan::setStateEntryCallback(nullptr);

    // Resume engine if it was paused
    if (_paused.exchange(false, std::memory_order_release)) {
        _alicaCtx.getEngine().setStepMode(false);
        _alicaCtx.getEngine().stepNotify(); // wake the loop
        std::lock_guard<std::mutex> lk(_callbackMutex);
        if (_resumeCb) {
            _resumeCb();
        }
    }

    // Clear breakpoints
    _breakpoints.clearAll();

    // Clear runtime IDs
    {
        std::lock_guard<std::mutex> lk(_runtimeIdMutex);
        _runtimeIds.clear();
        _nextRuntimeId = 1;
    }
}

// ──────────────────────────── Execution control ─────────────────────────────

void DebugContext::pause()
{
    if (!_attached.load(std::memory_order_acquire)) {
        return;
    }
    if (_paused.exchange(true, std::memory_order_acq_rel)) {
        return; // already paused
    }

    // Enable step mode on the engine — the next time PlanBase::run() loops,
    // it will wait on the condition variable.
    _alicaCtx.getEngine().setStepMode(true);

    std::lock_guard<std::mutex> lk(_callbackMutex);
    if (_pauseCb) {
        _pauseCb();
    }
}

void DebugContext::resume()
{
    if (!_attached.load(std::memory_order_acquire)) {
        return;
    }
    if (!_paused.exchange(false, std::memory_order_acq_rel)) {
        return; // wasn't paused
    }

    _alicaCtx.getEngine().setStepMode(false);
    _alicaCtx.getEngine().stepNotify();

    std::lock_guard<std::mutex> lk(_callbackMutex);
    if (_resumeCb) {
        _resumeCb();
    }
}

void DebugContext::step()
{
    if (!_attached.load(std::memory_order_acquire)) {
        return;
    }

    // Ensure step mode is on
    if (!_paused.load(std::memory_order_acquire)) {
        pause();
    }

    // Trigger exactly one tick
    _alicaCtx.getEngine().stepNotify();
}

// ─────────────────────────────── Breakpoints ────────────────────────────────

int64_t DebugContext::setBreakpoint(BreakpointType type, int64_t targetId)
{
    return _breakpoints.addBreakpoint(type, targetId);
}

bool DebugContext::clearBreakpoint(int64_t breakpointId)
{
    return _breakpoints.removeBreakpoint(breakpointId);
}

void DebugContext::clearAllBreakpoints()
{
    _breakpoints.clearAll();
}

// ─────────────────────────────── Introspection ──────────────────────────────

RunningPlanSnapshot DebugContext::getSnapshot() const
{
    auto* root = _alicaCtx.getEngine().getPlanBase().getRootNode();
    return SnapshotBuilder::buildSnapshot(root);
}

std::vector<BlackboardEntry> DebugContext::readBlackboard(const std::string& runtimeId) const
{
    const auto* rp = findByRuntimeId(runtimeId);
    return SnapshotBuilder::readBlackboard(rp);
}

bool DebugContext::writeBlackboard(const std::string& runtimeId, const std::string& key, const std::string& valueJson)
{
    auto* rp = findMutableByRuntimeId(runtimeId);
    return SnapshotBuilder::writeBlackboard(rp, key, valueJson);
}

// ──────────────────────────── Transition forcing ────────────────────────────

bool DebugContext::forceTransition(int64_t /*transitionId*/)
{
    // TODO: Implement transition forcing.
    // This requires hooking into RunningPlan's transition evaluation to force a
    // specific transition to fire. For V1, we return false indicating not supported.
    return false;
}

// ─────────────────────────────── Callbacks ───────────────────────────────────

void DebugContext::setSnapshotCallback(SnapshotCallback cb)
{
    std::lock_guard<std::mutex> lk(_callbackMutex);
    _snapshotCb = std::move(cb);
}

void DebugContext::setBreakpointHitCallback(BreakpointHitCallback cb)
{
    std::lock_guard<std::mutex> lk(_callbackMutex);
    _breakpointHitCb = std::move(cb);
}

void DebugContext::setPauseCallback(PauseCallback cb)
{
    std::lock_guard<std::mutex> lk(_callbackMutex);
    _pauseCb = std::move(cb);
}

void DebugContext::setResumeCallback(ResumeCallback cb)
{
    std::lock_guard<std::mutex> lk(_callbackMutex);
    _resumeCb = std::move(cb);
}

// ──────────────────────────── Engine hooks ───────────────────────────────────

void DebugContext::onTickComplete(uint64_t tickCount)
{
    // Zero-overhead fast path
    if (!_attached.load(std::memory_order_acquire)) {
        return;
    }

    // Build and publish snapshot
    auto* root = _alicaCtx.getEngine().getPlanBase().getRootNode();
    auto snapshot = SnapshotBuilder::buildSnapshot(root);

    {
        std::lock_guard<std::mutex> lk(_callbackMutex);
        if (_snapshotCb) {
            _snapshotCb(snapshot, tickCount);
        }
    }
}

void DebugContext::onStateEntry(const RunningPlan* rp, int64_t stateId)
{
    if (!_attached.load(std::memory_order_acquire)) {
        return;
    }

    const auto* plan = rp->getActivePlan();
    int64_t planId = plan ? plan->getId() : 0;

    auto hit = _breakpoints.checkStateEntry(stateId, planId);
    if (hit) {
        fireBreakpointHit(*hit);
    }
}

void DebugContext::onTransitionConditionTrue(int64_t transitionId, const RunningPlan* rp, int64_t stateId)
{
    if (!_attached.load(std::memory_order_acquire)) {
        return;
    }

    const auto* plan = rp->getActivePlan();
    int64_t planId = plan ? plan->getId() : 0;

    auto hit = _breakpoints.checkTransitionCondition(transitionId, planId, stateId);
    if (hit) {
        fireBreakpointHit(*hit);
    }
}

// ──────────────────────────── Private helpers ────────────────────────────────

void DebugContext::fireBreakpointHit(const BreakpointHitInfo& info)
{
    // Pause the engine
    pause();

    // Notify callback
    std::lock_guard<std::mutex> lk(_callbackMutex);
    if (_breakpointHitCb) {
        _breakpointHitCb(info);
    }
}

std::string DebugContext::getOrCreateRuntimeId(const RunningPlan* rp) const
{
    std::lock_guard<std::mutex> lk(_runtimeIdMutex);
    auto it = _runtimeIds.find(rp);
    if (it != _runtimeIds.end()) {
        return it->second;
    }
    std::string id = "rp_" + std::to_string(_nextRuntimeId++);
    _runtimeIds[rp] = id;
    return id;
}

const RunningPlan* DebugContext::findByRuntimeId(const std::string& runtimeId) const
{
    std::lock_guard<std::mutex> lk(_runtimeIdMutex);
    for (const auto& [rp, id] : _runtimeIds) {
        if (id == runtimeId) {
            return rp;
        }
    }
    return nullptr;
}

RunningPlan* DebugContext::findMutableByRuntimeId(const std::string& runtimeId)
{
    std::lock_guard<std::mutex> lk(_runtimeIdMutex);
    for (const auto& [rp, id] : _runtimeIds) {
        if (id == runtimeId) {
            return const_cast<RunningPlan*>(rp);
        }
    }
    return nullptr;
}

} // namespace alica::debug
