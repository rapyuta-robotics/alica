#include "engine/debug/SnapshotBuilder.h"
#include "engine/debug/DebugTypes.h"

#include "engine/RunningPlan.h"
#include "engine/blackboard/Blackboard.h"
#include "engine/model/AbstractPlan.h"
#include "engine/model/State.h"

namespace alica::debug
{

static std::string planStatusToString(PlanStatus status)
{
    switch (status) {
    case PlanStatus::Running:
        return "Running";
    case PlanStatus::Success:
        return "Success";
    case PlanStatus::Failed:
        return "Failed";
    default:
        return "Unknown";
    }
}

RunningPlanSnapshot SnapshotBuilder::buildSnapshot(const RunningPlan* rp)
{
    if (!rp) {
        return RunningPlanSnapshot{};
    }

    RunningPlanSnapshot snap;

    // Acquire a read lock to safely access RunningPlan fields
    auto lock = rp->getReadLock();

    const auto* plan = rp->getActivePlan();
    snap.planId = plan ? plan->getId() : 0;
    snap.planName = plan ? plan->getName() : "<none>";

    const auto* state = rp->getActiveState();
    snap.stateId = state ? state->getId() : 0;
    snap.stateName = state ? state->getName() : "<none>";

    snap.status = planStatusToString(rp->getStatus());
    snap.isBehaviour = rp->isBehaviour();

    // Release lock before recursing into children to avoid lock ordering issues
    const auto& children = rp->getChildren();
    std::vector<const RunningPlan*> childPtrs(children.begin(), children.end());
    lock.unlock();

    for (const auto* child : childPtrs) {
        snap.children.push_back(buildSnapshot(child));
    }

    return snap;
}

std::vector<BlackboardEntry> SnapshotBuilder::readBlackboard(const RunningPlan* rp)
{
    std::vector<BlackboardEntry> entries;
    if (!rp) {
        return entries;
    }

    auto bb = rp->getBlackboard();
    if (!bb) {
        return entries;
    }

    // Lock the blackboard for reading
    auto lock = bb->lockRO();

    // Use the debug introspection API on BlackboardImpl
    auto debugEntries = bb->impl().getDebugEntries();
    entries.reserve(debugEntries.size());

    for (auto& de : debugEntries) {
        entries.push_back(BlackboardEntry{
                std::move(de.key),
                std::move(de.type),
                std::move(de.value),
        });
    }

    return entries;
}

bool SnapshotBuilder::writeBlackboard(RunningPlan* rp, const std::string& key, const std::string& valueJson)
{
    if (!rp) {
        return false;
    }

    auto bb = rp->getBlackboard();
    if (!bb) {
        return false;
    }

    try {
        auto lock = bb->lockRW();
        // mapValue uses yaml type info to parse the string into the correct variant type
        bb->impl().mapValue(key, valueJson);
        return true;
    } catch (...) {
        return false;
    }
}

} // namespace alica::debug
