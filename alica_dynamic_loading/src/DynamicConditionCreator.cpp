#include "engine/BasicCondition.h"
#include <DynamicConditionCreator.h>
#include <DynamicLoadingUtils.h>
#include <boost/dll/import.hpp> // for import_alias
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>

namespace alica
{

DynamicConditionCreator::DynamicConditionCreator()
{
    _libraryPath = calculateLibraryPath();
}

std::shared_ptr<BasicCondition> DynamicConditionCreator::createConditions(int64_t conditionConfId, ConditionContext& context)
{
    std::string completeLibraryName;
    try {
        completeLibraryName = calculateLibraryCompleteName(_libraryPath, context.libraryName);
    } catch (const std::exception& ex) {
        throw DynamicLoadingException{"condition", conditionConfId, context.name, "", context.libraryName, ex.what()};
    }

    std::string completeSymbolName = completeLibraryName + context.name;
    if (auto it = _conditionCreatorMap.find(completeSymbolName); it != _conditionCreatorMap.end()) {
        return it->second(context);
    }

    try {
        _conditionCreatorMap[completeSymbolName] = boost::dll::import_alias<conditionCreatorType>( // type of imported symbol must be explicitly specified
                loadLibrary(completeLibraryName),
                context.name // symbol to import
        );
    } catch (const std::exception& ex) {
        throw DynamicLoadingException{"condition", conditionConfId, context.name, "", context.libraryName, ex.what()};
    }

    std::shared_ptr<BasicCondition> createdCondition = _conditionCreatorMap.at(completeSymbolName)(context);
    Logging::logDebug("DynamicLoading") << "Loaded condition " << context.name;

    return createdCondition;
}

} // namespace alica
