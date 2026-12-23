#pragma once
#include <engine/IBehaviourCreator.h>

#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace alica
{

class BasicBehaviour;

class DynamicBehaviourCreator : public IBehaviourCreator
{
public:
    DynamicBehaviourCreator();
    virtual ~DynamicBehaviourCreator(){};
    std::unique_ptr<BasicBehaviour> createBehaviour(int64_t behaviourId, BehaviourContext& context) override;

private:
    typedef std::unique_ptr<BasicBehaviour>(behaviourCreatorType)(BehaviourContext&);
    /*
     * Each symbol is stored in the map so that it is imported only once. The library itself stays loaded until the process exits, see loadLibrary().
     */
    std::unordered_map<std::string, std::function<behaviourCreatorType>> _behaviourCreatorMap;
    std::vector<std::string> _libraryPath;
};

} /* namespace alica */
