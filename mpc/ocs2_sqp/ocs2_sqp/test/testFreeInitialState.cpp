#include <gtest/gtest.h>
#include <ocs2_sqp/SqpSolver.h>
#include <ocs2_core/initialization/DefaultInitializer.h>
#include <ocs2_oc/synchronized_module/ReferenceManager.h>
#include <ocs2_oc/test/testProblemsGeneration.h>

namespace ocs2 {
namespace {
void checkParameterSolve(bool freeParameter, bool feedback, double desired, double lower, double upper) {
    OptimalControlProblem problem;
    auto dynamics = VectorFunctionLinearApproximation::Zero(2, 2, 1);
    dynamics.dfdu(0, 0) = 1.0;  // physical state moves; parameter is constant
    problem.dynamicsPtr = getOcs2Dynamics(dynamics);
    auto cost = ScalarFunctionQuadraticApproximation::Zero(2, 1);
    cost.dfdxx.setIdentity();
    cost.dfduu.setIdentity();
    problem.costPtr->add("tracking", getOcs2Cost(cost));
    problem.finalCostPtr->add("tracking", getOcs2StateCost(cost));
    vector_t h(2); h << -lower, upper;
    matrix_t F = matrix_t::Zero(2, 2); F(0,1)=1; F(1,1)=-1;
    problem.stateInequalityConstraintPtr->add("bounds", std::make_unique<LinearStateConstraint>(h,F));
    problem.finalInequalityConstraintPtr->add("bounds", std::make_unique<LinearStateConstraint>(h,F));
    vector_t target(2); target << 0.0, desired;
    auto manager = std::make_shared<ReferenceManager>(TargetTrajectories({0.0},{target},{vector_t::Zero(1)}));
    sqp::Settings settings;
    settings.dt=0.05; settings.sqpIteration=10; settings.nThreads=1;
    settings.useFeedbackPolicy=feedback; settings.createValueFunction=true;
    DefaultInitializer initializer(1);
    SqpSolver solver(settings, problem, initializer);
    solver.setNumFreeInitialStates(freeParameter ? 1 : 0);
    solver.setReferenceManager(manager);
    vector_t initial(2); initial << 0.7, 0.05;
    for (double start : {0.0, 0.05}) {  // also exercise warm-start shifting
        solver.run(start, initial, start+0.3);
        const auto solution=solver.primalSolution(start+0.3);
        EXPECT_NEAR(solution.timeTrajectory_.front(),start,1e-12);
        EXPECT_NEAR(solution.stateTrajectory_.front()(0),0.7,1e-7);
        const double expected=freeParameter ? std::clamp(desired,lower,upper) : initial(1);
        for (size_t k=0;k<solution.stateTrajectory_.size();++k) {
            const auto& x=solution.stateTrajectory_[k];
            ASSERT_EQ(x.size(),2);
            EXPECT_NEAR(x(1),expected,2e-5);
            EXPECT_GE(x(1),lower-1e-7); EXPECT_LE(x(1),upper+1e-7);
            const auto input=solution.controllerPtr_->computeInput(solution.timeTrajectory_[k],x);
            EXPECT_EQ(input.size(),1); EXPECT_TRUE(input.allFinite());
        }
        EXPECT_LT(solver.getIterationsLog().back().dynamicsViolationSSE,1e-10);
    }
}
}  // namespace
TEST(FreeInitialState, InteriorAndFeedback) { checkParameterSolve(true,true,0.035,0.02,0.05); }
TEST(FreeInitialState, LowerBound) { checkParameterSolve(true,false,0.0,0.02,0.05); }
TEST(FreeInitialState, UpperBound) { checkParameterSolve(true,true,0.09,0.02,0.05); }
TEST(FreeInitialState, FixedBounds) { checkParameterSolve(true,true,0.01,0.05,0.05); }
TEST(FreeInitialState, LegacyFixedInitialState) { checkParameterSolve(false,true,0.035,0.02,0.05); }
}  // namespace ocs2
