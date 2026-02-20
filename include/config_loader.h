#pragma once

#include <string>

struct AppConfig
{
    std::string name;
    double version;
};

struct DatabaseConfig
{
    std::string host;
    int port;
    std::string user;
    std::string password;
};

struct FeatureConfig
{
    bool enable_logging;
    int max_connections;
};

struct Config
{
    AppConfig app;
    DatabaseConfig database;
    FeatureConfig features;
};

class ConfigLoader
{
public:
    static Config LoadFromFile(const std::string& file_path);
};
