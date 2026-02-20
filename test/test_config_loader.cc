#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>
#include "config_loader.h"

TEST(ConfigLoaderTest, LoadValidYaml)
{
    Config config = ConfigLoader::LoadFromFile("../config.yaml");

    EXPECT_EQ(config.app.name, "TestApp");
    EXPECT_DOUBLE_EQ(config.app.version, 1.0);

    EXPECT_EQ(config.database.host, "localhost");
    EXPECT_EQ(config.database.port, 3306);
    EXPECT_EQ(config.database.user, "root");
    EXPECT_EQ(config.database.password, "1234");

    EXPECT_TRUE(config.features.enable_logging);
    EXPECT_EQ(config.features.max_connections, 20);
}

TEST(ConfigLoaderTest, InvalidFile)
{
    EXPECT_THROW(
        ConfigLoader::LoadFromFile("nonexistent.yaml"),
        YAML::BadFile
    );
}
