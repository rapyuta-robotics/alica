#pragma once

#include "engine/logging/Logging.h"

#include <boost/dll/shared_library.hpp>

#include <filesystem>
#include <iostream>
#include <sstream>
#include <stack>
#include <string>
#include <vector>

namespace alica
{

struct DynamicLoadingException : std::runtime_error
{
    DynamicLoadingException(const std::string& errorMsg);
    DynamicLoadingException(const std::string& element, int64_t id, const std::string& name, const std::string& implName, const std::string& libName,
            const std::string& errorMsg);
};

std::vector<std::string> tokenizeStr(const std::string& toTokenize, char delimter);
std::vector<std::string> calculateLibraryPath();
std::string calculateLibraryCompleteName(const std::vector<std::string>& libraryPath, const std::string& libraryName);

/**
 * Loads a plan library, or returns the already loaded one. A library loaded here is never unloaded: objects it created, such as conditions held by the
 * plan model or values on the global blackboard, can outlive the creators, and destroying them runs code from the library.
 *
 * @param completeLibraryName The complete path to the library including the file name
 * @throws boost::system::system_error if the library cannot be loaded
 */
const boost::dll::shared_library& loadLibrary(const std::string& completeLibraryName);

} // namespace alica
