#include <DynamicBehaviourCreator.h>
#include <DynamicConditionCreator.h>
#include <DynamicConstraintCreator.h>
#include <DynamicPlanCreator.h>
#include <DynamicTransitionConditionCreator.h>
#include <DynamicUtilityFunctionCreator.h>
#include <communication/AlicaDummyCommunication.h>
#include <engine/AlicaContext.h>
#include <engine/AlicaTimer.h>

#include <gtest/gtest.h>

#include <dlfcn.h>

#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>

namespace alica
{
namespace
{

/**
 * The plan of this test is in a library that this executable does not link, so only alica_dynamic_loading keeps it loaded. If the library is unloaded
 * while objects it created still exist, the test crashes when they are destroyed.
 */
TEST(PlanLibraryLifetimeTest, objectsOutliveCreatorsAndEngine)
{
    // If the executable linked the library, this test would pass regardless of how alica_dynamic_loading treats it
    ASSERT_EQ(dlopen(UNLINKED_PLANS_FILE, RTLD_LAZY | RTLD_NOLOAD), nullptr) << UNLINKED_PLANS_FILE << " is already loaded";
    ASSERT_EQ(setenv("LD_LIBRARY_PATH", UNLINKED_PLANS_DIR, 1), 0);

    AlicaContext ac(AlicaContextParams("nase", {std::string(THIS_PACKAGE_DIR) + "/etc/"}, "Roleset", "UnlinkedPlan", false));
    ac.setCommunicator<alicaDummyProxy::AlicaDummyCommunication>();
    ac.setTimerFactory<AlicaSystemTimerFactory>();
    // The engine keeps only the behaviour and plan creators, the others are destroyed right after init
    ASSERT_EQ(ac.init(AlicaCreators(std::make_unique<DynamicConditionCreator>(), std::make_unique<DynamicUtilityFunctionCreator>(),
                      std::make_unique<DynamicConstraintCreator>(), std::make_unique<DynamicBehaviourCreator>(), std::make_unique<DynamicPlanCreator>(),
                      std::make_unique<DynamicTransitionConditionCreator>())),
            0);

    // The plan sets the value when the engine creates it
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!LockedBlackboardRO(*ac.getGlobalBlackboardShared()).hasValue("libraryValue")) {
        ASSERT_LT(std::chrono::steady_clock::now(), deadline);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    ac.terminate(); // destroys the condition and the constraint; the blackboard value is destroyed with the context
}

} // namespace
} // namespace alica
