#include <engine/BasicCondition.h>
#include <engine/BasicConstraint.h>
#include <engine/BasicPlan.h>
#include <engine/BasicUtilityFunction.h>
#include <engine/blackboard/Blackboard.h>

#include <boost/dll/alias.hpp>

#include <memory>
#include <string>

/**
 * Plan for test_plan_library_lifetime.cpp. No executable may link this library, so that only alica_dynamic_loading loads it.
 */
namespace alica::unlinked_plans
{

struct LibraryType
{
    std::string value;
};

class UnlinkedRuntimeCondition : public BasicCondition
{
public:
    bool evaluate(std::shared_ptr<RunningPlan> rp, const Blackboard* globalBlackboard) override { return true; }
    static std::shared_ptr<BasicCondition> create(ConditionContext&) { return std::make_shared<UnlinkedRuntimeCondition>(); }
};

class UnlinkedRuntimeConditionConstraint : public BasicConstraint
{
public:
    void getConstraint(std::shared_ptr<ProblemDescriptor> c, std::shared_ptr<RunningPlan> rp) override {}
    static std::shared_ptr<BasicConstraint> create(ConstraintContext&) { return std::make_shared<UnlinkedRuntimeConditionConstraint>(); }
};

class UnlinkedPlan : public BasicPlan
{
public:
    UnlinkedPlan(PlanContext& context)
            : BasicPlan(context)
    {
        LockedBlackboardRW(*context.globalBlackboard).set("libraryValue", LibraryType{"a value whose type is defined in the plan library"});
    }
    static std::unique_ptr<BasicPlan> create(PlanContext& context) { return std::make_unique<UnlinkedPlan>(context); }
};

} // namespace alica::unlinked_plans

BOOST_DLL_ALIAS(alica::unlinked_plans::UnlinkedRuntimeCondition::create, UnlinkedRuntimeCondition)
BOOST_DLL_ALIAS(alica::unlinked_plans::UnlinkedRuntimeConditionConstraint::create, UnlinkedRuntimeConditionConstraint)
BOOST_DLL_ALIAS(alica::unlinked_plans::UnlinkedPlan::create, UnlinkedPlan)
BOOST_DLL_ALIAS(alica::BasicUtilityFunction::create, UnlinkedPlanUtilityFunction)
