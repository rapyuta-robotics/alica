#include "engine/debug/BreakpointManager.h"

#include <algorithm>

namespace alica::debug
{

int64_t BreakpointManager::addBreakpoint(BreakpointType type, int64_t targetId)
{
    std::lock_guard<std::mutex> lock(_mutex);

    int64_t bpId = _nextId++;
    Breakpoint bp{bpId, type, targetId, true};
    _breakpoints[bpId] = bp;

    if (type == BreakpointType::StateEntry) {
        _stateIndex[targetId] = bpId;
    } else {
        _transitionIndex[targetId] = bpId;
    }

    return bpId;
}

bool BreakpointManager::removeBreakpoint(int64_t breakpointId)
{
    std::lock_guard<std::mutex> lock(_mutex);

    auto it = _breakpoints.find(breakpointId);
    if (it == _breakpoints.end()) {
        return false;
    }

    const Breakpoint& bp = it->second;
    if (bp.type == BreakpointType::StateEntry) {
        _stateIndex.erase(bp.targetId);
    } else {
        _transitionIndex.erase(bp.targetId);
    }

    _breakpoints.erase(it);
    return true;
}

void BreakpointManager::clearAll()
{
    std::lock_guard<std::mutex> lock(_mutex);
    _breakpoints.clear();
    _stateIndex.clear();
    _transitionIndex.clear();
}

std::optional<BreakpointHitInfo> BreakpointManager::checkStateEntry(int64_t stateId, int64_t planId) const
{
    std::lock_guard<std::mutex> lock(_mutex);

    auto idxIt = _stateIndex.find(stateId);
    if (idxIt == _stateIndex.end()) {
        return std::nullopt;
    }

    auto bpIt = _breakpoints.find(idxIt->second);
    if (bpIt == _breakpoints.end() || !bpIt->second.enabled) {
        return std::nullopt;
    }

    return BreakpointHitInfo{
            bpIt->second.id,
            BreakpointType::StateEntry,
            stateId,
            planId,
            stateId,
    };
}

std::optional<BreakpointHitInfo> BreakpointManager::checkTransitionCondition(int64_t transitionId, int64_t planId, int64_t stateId) const
{
    std::lock_guard<std::mutex> lock(_mutex);

    auto idxIt = _transitionIndex.find(transitionId);
    if (idxIt == _transitionIndex.end()) {
        return std::nullopt;
    }

    auto bpIt = _breakpoints.find(idxIt->second);
    if (bpIt == _breakpoints.end() || !bpIt->second.enabled) {
        return std::nullopt;
    }

    return BreakpointHitInfo{
            bpIt->second.id,
            BreakpointType::TransitionCondition,
            transitionId,
            planId,
            stateId,
    };
}

std::vector<Breakpoint> BreakpointManager::getBreakpoints() const
{
    std::lock_guard<std::mutex> lock(_mutex);

    std::vector<Breakpoint> result;
    result.reserve(_breakpoints.size());
    for (const auto& [id, bp] : _breakpoints) {
        result.push_back(bp);
    }
    return result;
}

} // namespace alica::debug
