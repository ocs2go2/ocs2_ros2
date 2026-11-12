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

#include <ocs2_sqp/SqpFailureDiagnostics.h>
#include <ocs2_core/constraint/StateInputConstraintCollection.h>
namespace {
class DiagnosticTestConstraint final : public ocs2::StateInputConstraint, public ocs2::ConstraintDiagnosticsProvider {
 public:
  explicit DiagnosticTestConstraint(bool active) : StateInputConstraint(ocs2::ConstraintOrder::Linear), active_(active) {}
  DiagnosticTestConstraint* clone() const override { return new DiagnosticTestConstraint(*this); }
  bool isActive(ocs2::scalar_t) const override { return active_; }
  size_t getNumConstraints(ocs2::scalar_t) const override { return 2; }
  ocs2::vector_t getValue(ocs2::scalar_t,const ocs2::vector_t&,const ocs2::vector_t&,const ocs2::PreComputation&) const override {
    return ocs2::vector_t::Zero(2);
  }
  std::vector<ocs2::ConstraintRowDiagnostics> getConstraintDiagnostics(
      ocs2::scalar_t,const ocs2::vector_t&,const ocs2::vector_t&) const override {
    return {{{{"edge","0"}},{{"h",0.1}}},{{{"edge","1"}},{{"h",0.2}}}};
  }
 private:
  bool active_;
};
}
TEST(SqpFailureDiagnostics, PreservesOffsetsAndInactiveTermOrder) {
  ocs2::StateInputConstraintCollection collection;
  collection.add("inactive",std::make_unique<DiagnosticTestConstraint>(false));
  collection.add("right_foot_cbf",std::make_unique<DiagnosticTestConstraint>(true));
  boost::property_tree::ptree rows;
  size_t offset=3;
  ocs2::sqp::appendConstraintDiagnostics(rows,collection,2,"state_input_inequality",7,1.5,9,
      ocs2::vector_t(),ocs2::vector_t(),offset);
  ASSERT_EQ(rows.size(),2);
  EXPECT_EQ(offset,5);
  EXPECT_EQ(rows.front().second.get<std::string>("constraint"),"right_foot_cbf");
  EXPECT_EQ(rows.front().second.get<size_t>("row"),3);
  EXPECT_EQ(rows.back().second.get<size_t>("row"),4);
  EXPECT_DOUBLE_EQ(rows.back().second.get<double>("h"),0.2);
  EXPECT_THROW(ocs2::sqp::appendConstraintDiagnostics(rows,collection,1,"wrong",0,0,0,
      ocs2::vector_t(),ocs2::vector_t(),offset),std::runtime_error);
}
