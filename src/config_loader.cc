#include "config_loader.h"
#include <yaml-cpp/yaml.h>
#include <stdexcept>

Config ConfigLoader::LoadFromFile(const std::string& file_path)
{
    YAML::Node root = YAML::LoadFile(file_path);

    if (!root["app"] || !root["database"] || !root["features"])
        throw std::runtime_error("Invalid YAML structure");

    Config config;

    config.app.name = root["app"]["name"].as<std::string>();
    config.app.version = root["app"]["version"].as<double>();

    config.database.host = root["database"]["host"].as<std::string>();
    config.database.port = root["database"]["port"].as<int>();
    config.database.user = root["database"]["user"].as<std::string>();
    config.database.password = root["database"]["password"].as<std::string>();

    config.features.enable_logging = root["features"]["enable_logging"].as<bool>();
    config.features.max_connections = root["features"]["max_connections"].as<int>();

    return config;
}
