#pragma once

#include <yaml-cpp/yaml.h>

#include <initializer_list>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace dynamic_obstacle_tracker::config_loader_detail {

// A YAML map that remembers which keys were read, so that misspelled or obsolete ones can be reported.
class ConfigSection
{
  public:
    explicit ConfigSection(const YAML::Node& node, std::string path = "") : node_(node), path_(std::move(path)) {}

    YAML::Node find(const std::string& key)
    {
        known_keys_.insert(key);
        return node_[key];
    }

    // Accepts keys of the shared file that belong to the other node.
    void ignore(std::initializer_list<const char*> keys) { known_keys_.insert(keys.begin(), keys.end()); }

    std::string pathOf(const std::string& key) const { return path_.empty() ? key : path_ + "." + key; }

    void appendUnknownKeys(std::vector<std::string>& unknown_keys) const
    {
        for (const auto& entry : node_) {
            const auto key = entry.first.as<std::string>();
            if (known_keys_.count(key) == 0)
                unknown_keys.push_back(pathOf(key));
        }
    }

  private:
    const YAML::Node      node_;
    std::string           path_;
    std::set<std::string> known_keys_;
};

template <typename T>
T readValue(ConfigSection& section, const char* key, const T& fallback)
{
    const YAML::Node value = section.find(key);
    if (!value)
        return fallback;

    try {
        return value.as<T>();
    } catch (const YAML::Exception& exception) {
        throw std::runtime_error("Invalid value for '" + section.pathOf(key) + "': " + exception.what());
    }
}

inline std::string readNonEmptyString(ConfigSection& section, const char* key, const std::string& fallback)
{
    const std::string value = readValue<std::string>(section, key, fallback);
    return value.empty() ? fallback : value;
}

inline ConfigSection readSection(ConfigSection& parent, const char* key)
{
    const YAML::Node section = parent.find(key);
    if (section && !section.IsMap())
        throw std::runtime_error("Config section '" + parent.pathOf(key) + "' must contain a YAML map");

    return ConfigSection(section ? section : YAML::Node(), parent.pathOf(key));
}

inline std::vector<std::string> findUnknownKeys(std::initializer_list<const ConfigSection*> sections)
{
    std::vector<std::string> unknown_keys;
    for (const ConfigSection* section : sections) section->appendUnknownKeys(unknown_keys);
    return unknown_keys;
}

} // namespace dynamic_obstacle_tracker::config_loader_detail
