#pragma once
#include <filesystem>
#include <map>
#include <string>

namespace traffic
{
    using ConfigurationBundle = std::map<std::string, std::string>;
    // One versioned, checksummed file; entries are data, never extraction paths.
    void saveConfigurationBundle(const std::string &path, const ConfigurationBundle &entries);
    ConfigurationBundle loadConfigurationBundle(const std::string &path);
    std::string readConfigurationAsset(const std::filesystem::path &path);
    class ConfigurationAssets
    {
    public:
        ConfigurationAssets();
        ~ConfigurationAssets();
        ConfigurationAssets(const ConfigurationAssets &) = delete;
        ConfigurationAssets &operator=(const ConfigurationAssets &) = delete;
        std::filesystem::path write(const std::string &name, const std::string &bytes);

    private:
        std::filesystem::path root_;
    };
}
