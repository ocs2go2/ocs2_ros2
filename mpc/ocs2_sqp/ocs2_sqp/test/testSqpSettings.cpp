#include <gtest/gtest.h>
#include <ocs2_sqp/SqpSettings.h>
#include <filesystem>
#include <fstream>
#include <unistd.h>

TEST(SqpSettings, HpipmIterationBudget) {
  const auto path = std::filesystem::temp_directory_path() /
      ("ocs2_sqp_settings_" + std::to_string(getpid()) + ".info");
  auto load = [&](const std::string& text) {
    { std::ofstream file(path); file << text; }
    return ocs2::sqp::loadSettings(path.string(), "sqp", false);
  };
  EXPECT_EQ(load("sqp\n{\n sqpIteration 2\n}\n").hpipmSettings.iter_max, 30);
  const auto settings = load("sqp\n{\n sqpIteration 2\n hpipm\n {\n iter_max 100\n }\n}\n");
  EXPECT_EQ(settings.hpipmSettings.iter_max, 100);
  EXPECT_EQ(settings.sqpIteration, 2);
  EXPECT_THROW(load("sqp\n{\n hpipm\n {\n iter_max 0\n }\n}\n"), std::invalid_argument);
  EXPECT_THROW(load("sqp\n{\n hpipm\n {\n iter_max -1\n }\n}\n"), std::invalid_argument);
  std::filesystem::remove(path);
}
