#include "engine/BasicBehaviour.h"
#include <DynamicBehaviourCreator.h>
#include <DynamicLoadingUtils.h>
#include <boost/dll/import.hpp> // for import_alias
#include <cstdlib>
#include <engine/logging/Logging.h>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>

namespace alica
{

DynamicBehaviourCreator::DynamicBehaviourCreator()
{
    _libraryPath = calculateLibraryPath();
}

std::unique_ptr<BasicBehaviour> DynamicBehaviourCreator::createBehaviour(int64_t behaviourId, BehaviourContext& context)
{
    std::string completeLibraryName;
    try {
        completeLibraryName = calculateLibraryCompleteName(_libraryPath, context.behaviourModel->getLibraryName());
    } catch (const std::exception& ex) {
        throw DynamicLoadingException{
                "behaviour", behaviourId, context.name, context.behaviourModel->getImplementationName(), context.behaviourModel->getLibraryName(), ex.what()};
    }

    std::string completeSymbolName = completeLibraryName + context.behaviourModel->getImplementationName();
    if (auto it = _behaviourCreatorMap.find(completeSymbolName); it != _behaviourCreatorMap.end()) {
        return it->second(context);
    }

    try {
        _behaviourCreatorMap[completeSymbolName] = boost::dll::import_alias<behaviourCreatorType>( // type of imported symbol must be explicitly specified
                loadLibrary(completeLibraryName),
                context.behaviourModel->getImplementationName() // symbol to import
        );
    } catch (const std::exception& ex) {
        // import_alias can throw boost::system::system_error or std::bad_alloc, this block handles both since each of them derives from std::exception
        throw DynamicLoadingException{
                "behaviour", behaviourId, context.name, context.behaviourModel->getImplementationName(), context.behaviourModel->getLibraryName(), ex.what()};
    }

    std::unique_ptr<BasicBehaviour> createdBehaviour = _behaviourCreatorMap.at(completeSymbolName)(context);
    Logging::logDebug("DynamicLoading") << "Loaded behavior " << context.behaviourModel->getName();

    return createdBehaviour;
}
} // namespace alica
