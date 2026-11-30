/******************************************************************************
Copyright (c) 2020, Farbod Farshidian. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
******************************************************************************/

#include "ocs2_sqp/SqpSolver.h"
#include "ocs2_sqp/SqpFailureDiagnostics.h"
#include <boost/property_tree/json_parser.hpp>

#include <ocs2_oc/multiple_shooting/Helpers.h>
#include <ocs2_oc/multiple_shooting/Initialization.h>
#include <ocs2_oc/multiple_shooting/MetricsComputation.h>
#include <ocs2_oc/multiple_shooting/PerformanceIndexComputation.h>
#include <ocs2_oc/multiple_shooting/Transcription.h>
#include <ocs2_oc/oc_problem/OcpSize.h>
#include <ocs2_core/soft_constraint/StateInputSoftConstraint.h>
#include <ocs2_oc/trajectory_adjustment/TrajectorySpreadingHelperFunctions.h>

#include <boost/filesystem.hpp>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <sstream>
#include <cstdlib>
#include <cstdint>
#include <array>
#include <chrono>
#include <cmath>
#include <map>

namespace ocs2 {
    namespace {
        constexpr scalar_t kHpipmUnbounded = std::numeric_limits<scalar_t>::infinity();

        // Opt-in per-QP diagnostics (OCS2_MPC_SOLVE_LOG_FILE). Kept out of SqpSolver.h so
        // dependent packages need no ABI change; the MPC runs a single solver thread.
        struct LastQpRecord {
            int status = -1;
            int iterations = -1;
            std::array<scalar_t, 4> residuals{{NAN, NAN, NAN, NAN}};
        };
        LastQpRecord lastQpRecord;

        struct IneqGroupStats {
            size_t rows = 0, violated = 0, nearActive = 0;
            scalar_t minValue = std::numeric_limits<scalar_t>::infinity();
            scalar_t minTime = NAN;
        };

        // Group = term name after the last '_' (e.g. "FL_foot_footPlacementCbf" -> "footPlacementCbf").
        IneqGroupStats &groupFor(std::map<std::string, IneqGroupStats> &groups, const std::string &name) {
            const auto pos = name.rfind('_');
            return groups[pos == std::string::npos ? name : name.substr(pos + 1)];
        }

        void addRow(IneqGroupStats &g, scalar_t v, scalar_t time) {
            ++g.rows;
            if (v < -1e-6) ++g.violated;
            if (v < 1e-3) ++g.nearActive;
            if (v < g.minValue) { g.minValue = v; g.minTime = time; }
        }

        // Accumulate per-group statistics of an evaluated inequality vector (h >= 0) using
        // the same active-term row order as the collection. Returns false on mismatch.
        template <typename Collection>
        bool accumulateIneqStats(std::map<std::string, IneqGroupStats> &groups, const Collection &collection,
                                 const vector_t &values, scalar_t time, size_t &offset) {
            const auto names = collection.getTermNames();
            for (size_t i = 0; i < names.size(); ++i) {
                const auto &term = collection.getTerm(i);
                if (!term.isActive(time)) continue;
                const size_t n = term.getNumConstraints(time);
                if (offset + n > static_cast<size_t>(values.size())) return false;
                auto &g = groupFor(groups, names[i]);
                for (size_t j = 0; j < n; ++j) addRow(g, values[offset + j], time);
                offset += n;
            }
            return true;
        }

        // Relaxed (cost) constraints are not QP rows. For soft terms whose wrapped constraint
        // opts into diagnostics, evaluate h >= 0 at the current iterate (the same point the
        // hard rows are linearized at) so hard and relaxed runs report the same metric.
        void accumulateSoftStats(std::map<std::string, IneqGroupStats> &groups, const StateInputCostCollection &collection,
                                 scalar_t time, const vector_t &x, const vector_t &u, const PreComputation &preComp) {
            const auto names = collection.getTermNames();
            for (size_t i = 0; i < names.size(); ++i) {
                const auto *soft = dynamic_cast<const StateInputSoftConstraint *>(&collection.getTerm(i));
                if (soft == nullptr || !soft->isActive(time)) continue;
                const auto &constraint = soft->get();
                if (dynamic_cast<const ConstraintDiagnosticsProvider *>(&constraint) == nullptr) continue;
                const vector_t values = constraint.getValue(time, x, u, preComp);
                auto &g = groupFor(groups, names[i]);
                for (Eigen::Index j = 0; j < values.size(); ++j) addRow(g, values[j], time);
            }
        }

        sqp::Settings rectifySettings(const OptimalControlProblem &ocp, sqp::Settings &&settings) {
            // True does not make sense if there are no constraints.
            if (ocp.equalityConstraintPtr->empty()) {
                settings.projectStateInputEqualityConstraints = false;
            }
            return settings;
        }
    } // anonymous namespace

    SqpSolver::SqpSolver(sqp::Settings settings, const OptimalControlProblem &optimalControlProblem,
                         const Initializer &initializer)
        : settings_(rectifySettings(optimalControlProblem, std::move(settings))),
          hpipmInterface_(OcpSize(), settings_.hpipmSettings),
          threadPool_(std::max(settings_.nThreads, static_cast<size_t>(1)) - 1, settings_.threadPriority),
          logger_(settings_.logSize) {
        Eigen::setNbThreads(1); // No multithreading within Eigen.
        Eigen::initParallel();

        // Dynamics discretization
        discretizer_ = selectDynamicsDiscretization(settings_.integratorType);
        sensitivityDiscretizer_ = selectDynamicsSensitivityDiscretization(settings_.integratorType);

        // Clone objects to have one for each worker
        for (int w = 0; w < settings_.nThreads; w++) {
            ocpDefinitions_.push_back(optimalControlProblem);
        }

        // Operating points
        initializerPtr_.reset(initializer.clone());

        // Linesearch
        filterLinesearch_.g_max = settings_.g_max;
        filterLinesearch_.g_min = settings_.g_min;
        filterLinesearch_.gamma_c = settings_.gamma_c;
        filterLinesearch_.armijoFactor = settings_.armijoFactor;
    }

    SqpSolver::~SqpSolver() {
        if (settings_.printSolverStatistics) {
            std::cerr << getBenchmarkingInformation() << std::endl;
        }

        if (settings_.enableLogging) {
            // Create the folder
            boost::filesystem::create_directories(settings_.logFilePath);

            // Get current time
            const auto t = std::chrono::high_resolution_clock::to_time_t(std::chrono::high_resolution_clock::now());
            std::string timeStamp = std::ctime(&t);
            std::replace(timeStamp.begin(), timeStamp.end(), ' ', '_');
            timeStamp.erase(std::remove(timeStamp.begin(), timeStamp.end(), '\n'), timeStamp.end());

            // Write to file
            const std::string logFileName = settings_.logFilePath + "log_" + timeStamp + ".txt";
            if (std::ofstream logfile{logFileName}) {
                logfile << sqp::logHeader();
                logger_.write(logfile);
                std::cerr << "[SqpSolver] Log written to '" << logFileName << "'\n";
            } else {
                std::cerr << "[SqpSolver] Unable to open '" << logFileName << "'\n";
            }
        }
    }

    void SqpSolver::reset() {
        // Clear solution
        primalSolution_ = PrimalSolution();
        valueFunction_.clear();
        performanceIndeces_.clear();

        // reset timers
        numProblems_ = 0;
        totalNumIterations_ = 0;
        logger_ = sqp::Logger<sqp::LogEntry>(settings_.logSize);
        linearQuadraticApproximationTimer_.reset();
        solveQpTimer_.reset();
        linesearchTimer_.reset();
        computeControllerTimer_.reset();
    }

    std::string SqpSolver::getBenchmarkingInformation() const {
        const auto linearQuadraticApproximationTotal = linearQuadraticApproximationTimer_.getTotalInMilliseconds();
        const auto solveQpTotal = solveQpTimer_.getTotalInMilliseconds();
        const auto linesearchTotal = linesearchTimer_.getTotalInMilliseconds();
        const auto computeControllerTotal = computeControllerTimer_.getTotalInMilliseconds();

        const auto benchmarkTotal = linearQuadraticApproximationTotal + solveQpTotal + linesearchTotal +
                                    computeControllerTotal;

        std::stringstream infoStream;
        if (benchmarkTotal > 0.0) {
            const scalar_t inPercent = 100.0;
            infoStream << "\n########################################################################\n";
            infoStream << "The benchmarking is computed over " << totalNumIterations_ << " iterations. \n";
            infoStream << "SQP Benchmarking\t   :\tAverage time [ms]   (% of total runtime)\n";
            infoStream << "\tLQ Approximation   :\t" << linearQuadraticApproximationTimer_.getAverageInMilliseconds() <<
                    " [ms] \t\t("
                    << linearQuadraticApproximationTotal / benchmarkTotal * inPercent << "%)\n";
            infoStream << "\tSolve QP           :\t" << solveQpTimer_.getAverageInMilliseconds() << " [ms] \t\t("
                    << solveQpTotal / benchmarkTotal * inPercent << "%)\n";
            infoStream << "\tLinesearch         :\t" << linesearchTimer_.getAverageInMilliseconds() << " [ms] \t\t("
                    << linesearchTotal / benchmarkTotal * inPercent << "%)\n";
            infoStream << "\tCompute Controller :\t" << computeControllerTimer_.getAverageInMilliseconds() <<
                    " [ms] \t\t("
                    << computeControllerTotal / benchmarkTotal * inPercent << "%)\n";
        }
        return infoStream.str();
    }

    const std::vector<PerformanceIndex> &SqpSolver::getIterationsLog() const {
        if (performanceIndeces_.empty()) {
            throw std::runtime_error("[SqpSolver]: No performance log yet, no problem solved yet?");
        } else {
            return performanceIndeces_;
        }
    }

    ScalarFunctionQuadraticApproximation SqpSolver::getValueFunction(scalar_t time, const vector_t &state) const {
        if (valueFunction_.empty()) {
            throw std::runtime_error(
                "[SqpSolver] Value function is empty! Is createValueFunction true and did the solver run?");
        } else {
            // Interpolation
            const auto indexAlpha = LinearInterpolation::timeSegment(time, primalSolution_.timeTrajectory_);

            ScalarFunctionQuadraticApproximation valueFunction;
            using T = std::vector<ocs2::ScalarFunctionQuadraticApproximation>;
            using LinearInterpolation::interpolate;
            valueFunction.f = 0.0;
            valueFunction.dfdx = interpolate(indexAlpha, valueFunction_, [](const T &v, size_t ind) -> const vector_t &{
                return v[ind].dfdx;
            });
            valueFunction.dfdxx = interpolate(indexAlpha, valueFunction_,
                                              [](const T &v, size_t ind) -> const matrix_t &{ return v[ind].dfdxx; });

            // Re-center around query state
            valueFunction.dfdx.noalias() += valueFunction.dfdxx * state;

            return valueFunction;
        }
    }

    void SqpSolver::runImpl(scalar_t initTime, const vector_t &initState, scalar_t finalTime) {
        if (numFreeInitialStates_ > static_cast<size_t>(initState.size())) {
            throw std::invalid_argument("SqpSolver: free initial state count exceeds state dimension");
        }
        if (settings_.printSolverStatus || settings_.printLinesearch) {
            std::cerr << "\n++++++++++++++++++++++++++++++++++++++++++++++++++++++";
            std::cerr << "\n+++++++++++++ SQP solver is initialized ++++++++++++++";
            std::cerr << "\n++++++++++++++++++++++++++++++++++++++++++++++++++++++\n";
        }

        // Determine time discretization, taking into account event times.
        const auto &eventTimes = this->getReferenceManager().getModeSchedule().eventTimes;
        const auto timeDiscretization = timeDiscretizationWithEvents(initTime, finalTime, settings_.dt, eventTimes);

        // Initialize references
        for (auto &ocpDefinition: ocpDefinitions_) {
            const auto &targetTrajectories = this->getReferenceManager().getTargetTrajectories();
            ocpDefinition.targetTrajectoriesPtr = &targetTrajectories;
        }

        // Trajectory spread of primalSolution_
        if (!primalSolution_.timeTrajectory_.empty()) {
            std::ignore = trajectorySpread(primalSolution_.modeSchedule_, this->getReferenceManager().getModeSchedule(),
                                           primalSolution_);
        }

        // Initialize the state and input
        vector_array_t x, u;
        multiple_shooting::initializeStateInputTrajectories(initState, timeDiscretization, primalSolution_,
                                                            *initializerPtr_, x, u);

        // Bookkeeping
        performanceIndeces_.clear();
        std::vector<Metrics> metrics;

        int iter = 0;
        sqp::Convergence convergence = sqp::Convergence::FALSE;
        while (convergence == sqp::Convergence::FALSE) {
            if (settings_.printSolverStatus || settings_.printLinesearch) {
                std::cerr << "\nSQP iteration: " << iter << "\n";
            }
            // Make QP approximation
            linearQuadraticApproximationTimer_.startTimer();
            const auto baselinePerformance = setupQuadraticSubproblem(timeDiscretization, initState, x, u, metrics);
            linearQuadraticApproximationTimer_.endTimer();

            // Solve QP
            solveQpTimer_.startTimer();
            const vector_t delta_x0 = initState - x[0];
            OcpSubproblemSolution deltaSolution;
            const char *solveLogPath = std::getenv("OCS2_MPC_SOLVE_LOG_FILE");
            const auto qpWallStart = std::chrono::steady_clock::now();
            auto writeSolveLog = [&](bool ok) {
                if (!solveLogPath) return;
                try {
                    const scalar_t qpMs = std::chrono::duration<scalar_t, std::milli>(
                        std::chrono::steady_clock::now() - qpWallStart).count();
                    std::map<std::string, IneqGroupStats> groups, softGroups;
                    bool mappingValid = true;
                    auto &problem = ocpDefinitions_.front();
                    for (size_t k = 0; k < x.size() && mappingValid; ++k) {
                        const bool event = timeDiscretization[k].event == AnnotatedTime::Event::PreEvent;
                        const scalar_t t = event ? timeDiscretization[k].time : getIntervalStart(timeDiscretization[k]);
                        size_t offset = 0;
                        if (k < stateIneqConstraints_.size() && stateIneqConstraints_[k].f.size()) {
                            const auto &values = stateIneqConstraints_[k].f;
                            if (event) mappingValid = accumulateIneqStats(groups, *problem.preJumpInequalityConstraintPtr, values, t, offset);
                            else if (k + 1 == x.size()) mappingValid = accumulateIneqStats(groups, *problem.finalInequalityConstraintPtr, values, t, offset);
                            else mappingValid = accumulateIneqStats(groups, *problem.stateInequalityConstraintPtr, values, t, offset);
                            mappingValid = mappingValid && offset == static_cast<size_t>(values.size());
                        }
                        offset = 0;
                        if (!event && k + 1 < x.size() && k < stateInputIneqConstraints_.size() &&
                            stateInputIneqConstraints_[k].f.size()) {
                            const auto &values = stateInputIneqConstraints_[k].f;
                            mappingValid = mappingValid && accumulateIneqStats(groups, *problem.inequalityConstraintPtr, values, t, offset) &&
                                           offset == static_cast<size_t>(values.size());
                        }
                        if (!event && k + 1 < x.size() && k < u.size())
                            accumulateSoftStats(softGroups, *problem.softConstraintPtr, t, x[k], u[k], *problem.preComputationPtr);
                    }
                    std::ofstream out(solveLogPath, std::ios::app);
                    out << std::setprecision(10) << "{\"init_time\":" << initTime << ",\"sqp_iteration\":" << iter
                        << ",\"ok\":" << (ok ? "true" : "false") << ",\"hpipm_status\":" << lastQpRecord.status
                        << ",\"hpipm_iterations\":" << lastQpRecord.iterations
                        << ",\"hpipm_iter_max\":" << settings_.hpipmSettings.iter_max
                        << ",\"res_stat\":" << lastQpRecord.residuals[0] << ",\"res_eq\":" << lastQpRecord.residuals[1]
                        << ",\"res_ineq\":" << lastQpRecord.residuals[2] << ",\"res_comp\":" << lastQpRecord.residuals[3]
                        << ",\"lq_ms\":" << linearQuadraticApproximationTimer_.getLastIntervalInMilliseconds()
                        << ",\"qp_ms\":" << qpMs << ",\"nodes\":" << x.size()
                        << ",\"mapping_valid\":" << (mappingValid ? "true" : "false");
                    auto writeGroups = [&out](const char *key, const std::map<std::string, IneqGroupStats> &stats) {
                        out << ",\"" << key << "\":{";
                        bool first = true;
                        for (const auto &entry : stats) {
                            const auto &g = entry.second;
                            out << (first ? "" : ",") << '"' << entry.first << "\":{\"rows\":" << g.rows
                                << ",\"violated\":" << g.violated << ",\"near_active\":" << g.nearActive
                                << ",\"min\":" << (std::isfinite(g.minValue) ? g.minValue : 0.0)
                                << ",\"min_time\":" << (std::isfinite(g.minTime) ? g.minTime : -1.0) << '}';
                            first = false;
                        }
                        out << '}';
                    };
                    writeGroups("ineq", groups);
                    // Relaxed constraints evaluated at the iterate; not QP rows.
                    writeGroups("soft", softGroups);
                    out << "}\n";
                } catch (const std::exception &error) {
                    std::cerr << "[SqpSolver] solve log failed: " << error.what() << std::endl;
                }
            };
            try {
                deltaSolution = getOCPSolution(delta_x0);
                writeSolveLog(true);
            } catch (...) {
                writeSolveLog(false);
                if (const char* path = std::getenv("OCS2_QP_FAILURE_FILE")) {
                    std::ofstream trace(std::string(path) + ".trajectory");
                    trace << std::setprecision(17);
                    trace << "init_time " << initTime << " sqp_iteration " << iter << "\n";
                    for (size_t k = 0; k < x.size(); ++k)
                        trace << k << " " << timeDiscretization[k].time << " " << x[k].transpose() << "\n";
                    // Do not replace the original solver exception if diagnostics fail.
                    boost::property_tree::ptree metadata;
                    try {
                        metadata.put("schema_version",1);
                        metadata.put("init_time",initTime); metadata.put("sqp_iteration",iter);
                        metadata.put("free_initial_states",numFreeInitialStates_);
                        std::ifstream binary(path,std::ios::binary);
                        if (!binary) throw std::runtime_error("Failure QP snapshot missing");
                        uint64_t hash=14695981039346656037ULL; char byte;
                        while (binary.get(byte)) { hash^=static_cast<unsigned char>(byte); hash*=1099511628211ULL; }
                        std::ostringstream fingerprint; fingerprint << std::hex << hash;
                        metadata.put("snapshot_fnv64",fingerprint.str());
                        boost::property_tree::ptree rows;
                        auto& problem=ocpDefinitions_.front();
                        for (size_t k=0;k<x.size();++k) {
                            const bool event=timeDiscretization[k].event==AnnotatedTime::Event::PreEvent;
                            const scalar_t t=event ? timeDiscretization[k].time : getIntervalStart(timeDiscretization[k]);
                            const size_t mode=getReferenceManager().getModeSchedule().modeAtTime(t);
                            const vector_t input=k<u.size() ? u[k] : vector_t();
                            size_t offset=0;
                            if (stateInputEqConstraints_[k].f.size())
                                sqp::appendConstraintDiagnostics(rows,*problem.equalityConstraintPtr,
                                    stateInputEqConstraints_[k].f.size(),"state_input_equality",k,t,mode,x[k],input,offset);
                            if (event)
                                sqp::appendConstraintDiagnostics(rows,*problem.preJumpInequalityConstraintPtr,
                                    stateIneqConstraints_[k].f.size(),"prejump_inequality",k,t,mode,x[k],input,offset);
                            else if (k+1==x.size())
                                sqp::appendConstraintDiagnostics(rows,*problem.finalInequalityConstraintPtr,
                                    stateIneqConstraints_[k].f.size(),"terminal_inequality",k,t,mode,x[k],input,offset);
                            else {
                                sqp::appendConstraintDiagnostics(rows,*problem.stateInequalityConstraintPtr,
                                    stateIneqConstraints_[k].f.size(),"state_inequality",k,t,mode,x[k],input,offset);
                                sqp::appendConstraintDiagnostics(rows,*problem.inequalityConstraintPtr,
                                    stateInputIneqConstraints_[k].f.size(),"state_input_inequality",k,t,mode,x[k],input,offset);
                            }
                        }
                        metadata.add_child("rows",rows); metadata.put("mapping_valid",true);
                    } catch (const std::exception& error) {
                        metadata.put("mapping_valid",false); metadata.put("diagnostics_error",error.what());
                    }
                    try {
                        boost::property_tree::write_json(std::string(path)+".metadata.json",metadata);
                        std::cerr << "[SqpSolver] Failure metadata saved: " << path << ".metadata.json" << std::endl;
                    } catch (const std::exception& error) {
                        std::cerr << "[SqpSolver] Could not save failure metadata: " << error.what() << std::endl;
                    }

                }
                throw;
            }
            extractValueFunction(timeDiscretization, x);
            solveQpTimer_.endTimer();

            // Apply step
            linesearchTimer_.startTimer();
            const auto stepInfo = takeStep(baselinePerformance, timeDiscretization, initState, deltaSolution, x, u,
                                           metrics);
            performanceIndeces_.push_back(stepInfo.performanceAfterStep);
            linesearchTimer_.endTimer();

            // Check convergence
            convergence = checkConvergence(iter, baselinePerformance, stepInfo);

            // Logging
            if (settings_.enableLogging) {
                auto &logEntry = logger_.currentEntry();
                logEntry.problemNumber = numProblems_;
                logEntry.time = initTime;
                logEntry.iteration = iter;
                logEntry.linearQuadraticApproximationTime = linearQuadraticApproximationTimer_.
                        getLastIntervalInMilliseconds();
                logEntry.solveQpTime = solveQpTimer_.getLastIntervalInMilliseconds();
                logEntry.linesearchTime = linesearchTimer_.getLastIntervalInMilliseconds();
                logEntry.baselinePerformanceIndex = baselinePerformance;
                logEntry.totalConstraintViolationBaseline = FilterLinesearch::totalConstraintViolation(
                    baselinePerformance);
                logEntry.stepInfo = stepInfo;
                logEntry.convergence = convergence;
                logger_.advance();
            }

            // Next iteration
            ++iter;
            ++totalNumIterations_;
        }

        ++numProblems_;

        computeControllerTimer_.startTimer();
        primalSolution_ = toPrimalSolution(timeDiscretization, std::move(x), std::move(u));
        problemMetrics_ = multiple_shooting::toProblemMetrics(timeDiscretization, std::move(metrics));
        computeControllerTimer_.endTimer();

        if (settings_.printSolverStatus || settings_.printLinesearch) {
            std::cerr << "\nConvergence : " << toString(convergence) << "\n";
            std::cerr << "\n++++++++++++++++++++++++++++++++++++++++++++++++++++++";
            std::cerr << "\n+++++++++++++ SQP solver has terminated ++++++++++++++";
            std::cerr << "\n++++++++++++++++++++++++++++++++++++++++++++++++++++++\n";
        }
    }

    void SqpSolver::runParallel(std::function<void(int)> taskFunction) {
        threadPool_.runParallel(std::move(taskFunction), settings_.nThreads);
    }

    SqpSolver::OcpSubproblemSolution SqpSolver::getOCPSolution(const vector_t &delta_x0) {
        // Solve the QP
        lastQpRecord = LastQpRecord();  // no stale values if this solve throws early
        OcpSubproblemSolution solution;
        auto &deltaXSol = solution.deltaXSol;
        auto &deltaUSol = solution.deltaUSol;
        hpipm_status status;

        // HPIPM accepts a single general-constraint matrix per node. Stack the
        // unprojected equalities with state and state-input inequalities, and
        // distinguish them through two-sided function bounds:
        //   equality:   0 <= c(dx, du) <= 0
        //   inequality: 0 <= h(dx, du) <= +infinity   (OCS2 convention h >= 0)
        const int numNodes = static_cast<int>(cost_.size());
        std::vector<VectorFunctionLinearApproximation> hardConstraints(numNodes);
        vector_array_t lowerBounds(numNodes);
        vector_array_t upperBounds(numNodes);
        bool hasHardConstraints = false;

        for (int k = 0; k < numNodes; ++k) {
            const auto &eq = stateInputEqConstraints_[k];
            const auto &stateIneq = stateIneqConstraints_[k];
            const int numStateInputIneq =
                    (k < static_cast<int>(stateInputIneqConstraints_.size()))
                        ? stateInputIneqConstraints_[k].f.size()
                        : 0;
            const int rows = eq.f.size() + stateIneq.f.size() + numStateInputIneq;
            const int nx = cost_[k].dfdx.size();
            const int nu = cost_[k].dfdu.size();

            hardConstraints[k] = VectorFunctionLinearApproximation::Zero(rows, nx, nu);
            lowerBounds[k] = vector_t::Zero(rows);
            upperBounds[k] = vector_t::Zero(rows);
            hasHardConstraints = hasHardConstraints || rows > 0;

            int row = 0;
            auto append = [&](const VectorFunctionLinearApproximation &constraint,
                              bool equality) {
                const int count = constraint.f.size();
                if (count == 0) {
                    return;
                }
                hardConstraints[k].f.segment(row, count) = constraint.f;
                hardConstraints[k].dfdx.middleRows(row, count) = constraint.dfdx;
                if (constraint.dfdu.cols() > 0) {
                    hardConstraints[k].dfdu.middleRows(row, count) = constraint.dfdu;
                }
                if (!equality) {
                    upperBounds[k].segment(row, count).setConstant(kHpipmUnbounded);
                }
                row += count;
            };

            append(eq, true);
            append(stateIneq, false);
            if (k < static_cast<int>(stateInputIneqConstraints_.size())) {
                append(stateInputIneqConstraints_[k], false);
            }
        }

        if (numFreeInitialStates_ > 0) {
            // A QP-only initialization stage makes the auxiliary initial values
            // free inputs. It has no physical duration, cost, or policy sample.
            // The first real state keeps its measured prefix; its tail is chosen
            // by HPIPM. This preserves the existing fixed-x0 HPIPM implementation.
            const int nx = delta_x0.size();
            const int np = static_cast<int>(numFreeInitialStates_);
            initialParameterDynamics_ = VectorFunctionLinearApproximation::Zero(nx, nx, np);
            initialParameterDynamics_.dfdx.topLeftCorner(nx - np, nx - np).setIdentity();
            initialParameterDynamics_.dfdu.bottomRows(np).setIdentity();
            initialParameterCost_ = ScalarFunctionQuadraticApproximation::Zero(nx, np);
            auto liftedDynamics = dynamics_;
            auto liftedCost = cost_;
            liftedDynamics.insert(liftedDynamics.begin(), initialParameterDynamics_);
            liftedCost.insert(liftedCost.begin(), initialParameterCost_);
            hardConstraints.insert(hardConstraints.begin(), VectorFunctionLinearApproximation::Zero(0, nx, np));
            lowerBounds.insert(lowerBounds.begin(), vector_t());
            upperBounds.insert(upperBounds.begin(), vector_t());
            hpipmInterface_.resize(extractSizesFromProblem(liftedDynamics, liftedCost, &hardConstraints));
            status = hpipmInterface_.solve(delta_x0, liftedDynamics, liftedCost, &hardConstraints,
                                           lowerBounds, upperBounds, deltaXSol, deltaUSol,
                                           settings_.printSolverStatus);
            if (status == hpipm_status::SUCCESS) {
                deltaXSol.erase(deltaXSol.begin());
                deltaUSol.erase(deltaUSol.begin());
            }
        } else if (hasHardConstraints) {
            hpipmInterface_.resize(extractSizesFromProblem(dynamics_, cost_, &hardConstraints));
            status = hpipmInterface_.solve(delta_x0, dynamics_, cost_, &hardConstraints,
                                           lowerBounds, upperBounds, deltaXSol, deltaUSol,
                                           settings_.printSolverStatus);
        } else {
            // No remaining hard constraints after optional equality projection.
            hpipmInterface_.resize(extractSizesFromProblem(dynamics_, cost_, nullptr));
            status = hpipmInterface_.solve(delta_x0, dynamics_, cost_, nullptr, deltaXSol, deltaUSol,
                                           settings_.printSolverStatus);
        }

        lastQpRecord.status = static_cast<int>(status);
        lastQpRecord.iterations = hpipmInterface_.getLastIterations();
        lastQpRecord.residuals = hpipmInterface_.getLastMaxResiduals();

        if (status != hpipm_status::SUCCESS) {
            // Opt-in failure-only snapshot for offline feasibility analysis.
            // No file IO on successful solves; no solver settings are changed.
            if (const char* path = std::getenv("OCS2_QP_FAILURE_FILE")) {
                std::ofstream dump(path, std::ios::binary);
                auto integer = [&](int64_t value) { dump.write(reinterpret_cast<const char*>(&value), sizeof(value)); };
                auto matrix = [&](const auto& value) {
                    integer(value.rows()); integer(value.cols());
                    dump.write(reinterpret_cast<const char*>(value.data()), sizeof(scalar_t) * value.size());
                };
                dump.write("OCS2QP01", 8);
                integer(numFreeInitialStates_);
                matrix(delta_x0);
                integer(cost_.size());
                for (const auto& cost : cost_) {
                    matrix(cost.dfdx); matrix(cost.dfdu); matrix(cost.dfdxx);
                    matrix(cost.dfduu); matrix(cost.dfdux);
                }
                integer(dynamics_.size());
                for (const auto& dynamics : dynamics_) {
                    matrix(dynamics.f); matrix(dynamics.dfdx); matrix(dynamics.dfdu);
                }
                integer(hardConstraints.size());
                for (size_t k = 0; k < hardConstraints.size(); ++k) {
                    matrix(hardConstraints[k].f); matrix(hardConstraints[k].dfdx); matrix(hardConstraints[k].dfdu);
                    matrix(lowerBounds[k]); matrix(upperBounds[k]);
                }
                if (dump.good()) std::cerr << "[SqpSolver] Failed QP saved: " << path << std::endl;
            }
            std::ostringstream detail;
            detail << "[SqpSolver] Failed to solve QP: hpipm_status=" << static_cast<int>(status)
                   << " (0=SUCCESS,1=MAX_ITER,2=MIN_STEP,3=NAN_SOL,4=INCONS_EQ)";
            if (numFreeInitialStates_ == 0 && !stateIneqConstraints_.empty() &&
                stateIneqConstraints_.front().f.size() > 0) {
                const auto& initial = stateIneqConstraints_.front();
                const vector_t fixedValue = initial.f + initial.dfdx * delta_x0;
                Eigen::Index row;
                detail << "; initial_state_ineq_min=" << fixedValue.minCoeff(&row)
                       << "; initial_state_ineq_row=" << row
                       << "; initial_state_ineq_values=" << fixedValue.transpose();
            }
            throw std::runtime_error(detail.str());
        }

        // to determine if the solution is a descent direction for the cost: compute gradient(cost)' * [dx; du]
        solution.armijoDescentMetric = armijoDescentMetric(cost_, deltaXSol, deltaUSol);

        // remap the tilde delta u to real delta u
        if (settings_.projectStateInputEqualityConstraints) {
            multiple_shooting::remapProjectedInput(constraintsProjection_, deltaXSol, deltaUSol);
        }

        return solution;
    }

    void SqpSolver::extractValueFunction(const std::vector<AnnotatedTime> &time, const vector_array_t &x) {
        if (settings_.createValueFunction) {
            valueFunction_ = hpipmInterface_.getRiccatiCostToGo(
                numFreeInitialStates_ ? initialParameterDynamics_ : dynamics_[0],
                numFreeInitialStates_ ? initialParameterCost_ : cost_[0]);
            if (numFreeInitialStates_) valueFunction_.erase(valueFunction_.begin());
            // Correct for linearization state
            for (int i = 0; i < time.size(); ++i) {
                valueFunction_[i].dfdx.noalias() -= valueFunction_[i].dfdxx * x[i];
            }
        }
    }

    PrimalSolution SqpSolver::toPrimalSolution(const std::vector<AnnotatedTime> &time, vector_array_t &&x,
                                               vector_array_t &&u) {
        if (settings_.useFeedbackPolicy) {
            ModeSchedule modeSchedule = this->getReferenceManager().getModeSchedule();
            matrix_array_t KMatrices = hpipmInterface_.getRiccatiFeedback(
                numFreeInitialStates_ ? initialParameterDynamics_ : dynamics_[0],
                numFreeInitialStates_ ? initialParameterCost_ : cost_[0]);
            if (numFreeInitialStates_) KMatrices.erase(KMatrices.begin());
            if (settings_.projectStateInputEqualityConstraints) {
                multiple_shooting::remapProjectedGain(constraintsProjection_, KMatrices);
            }
            return multiple_shooting::toPrimalSolution(time, std::move(modeSchedule), std::move(x), std::move(u),
                                                       std::move(KMatrices));
        } else {
            ModeSchedule modeSchedule = this->getReferenceManager().getModeSchedule();
            return multiple_shooting::toPrimalSolution(time, std::move(modeSchedule), std::move(x), std::move(u));
        }
    }

    PerformanceIndex SqpSolver::setupQuadraticSubproblem(const std::vector<AnnotatedTime> &time,
                                                         const vector_t &initState,
                                                         const vector_array_t &x, const vector_array_t &u,
                                                         std::vector<Metrics> &metrics) {
        // Problem horizon
        const int N = static_cast<int>(time.size()) - 1;

        std::vector<PerformanceIndex> performance(settings_.nThreads, PerformanceIndex());
        cost_.resize(N + 1);
        dynamics_.resize(N);
        stateInputEqConstraints_.resize(N + 1); // +1 because of HpipmInterface size check
        stateIneqConstraints_.resize(N + 1);
        stateInputIneqConstraints_.resize(N);
        constraintsProjection_.resize(N);
        projectionMultiplierCoefficients_.resize(N);
        metrics.resize(N + 1);

        std::atomic_int timeIndex{0};
        auto parallelTask = [&](int workerId) {
            // Get worker specific resources
            OptimalControlProblem &ocpDefinition = ocpDefinitions_[workerId];
            PerformanceIndex workerPerformance; // Accumulate performance in local variable

            int i = timeIndex++;
            while (i < N) {
                if (time[i].event == AnnotatedTime::Event::PreEvent) {
                    // Event node
                    auto result = multiple_shooting::setupEventNode(ocpDefinition, time[i].time, x[i], x[i + 1]);
                    metrics[i] = multiple_shooting::computeMetrics(result);
                    workerPerformance += multiple_shooting::computePerformanceIndex(result);
                    cost_[i] = std::move(result.cost);
                    dynamics_[i] = std::move(result.dynamics);
                    stateInputEqConstraints_[i].resize(0, x[i].size());
                    stateIneqConstraints_[i] = std::move(result.ineqConstraints);
                    stateInputIneqConstraints_[i].resize(0, x[i].size());
                    constraintsProjection_[i].resize(0, x[i].size());
                    projectionMultiplierCoefficients_[i] = multiple_shooting::ProjectionMultiplierCoefficients();
                } else {
                    // Normal, intermediate node
                    const scalar_t ti = getIntervalStart(time[i]);
                    const scalar_t dt = getIntervalDuration(time[i], time[i + 1]);
                    auto result = multiple_shooting::setupIntermediateNode(
                        ocpDefinition, sensitivityDiscretizer_, ti, dt, x[i], x[i + 1], u[i]);
                    metrics[i] = multiple_shooting::computeMetrics(result);
                    workerPerformance += multiple_shooting::computePerformanceIndex(result, dt);
                    if (settings_.projectStateInputEqualityConstraints) {
                        multiple_shooting::projectTranscription(result, settings_.extractProjectionMultiplier);
                    }
                    cost_[i] = std::move(result.cost);
                    dynamics_[i] = std::move(result.dynamics);
                    stateInputEqConstraints_[i] = std::move(result.stateInputEqConstraints);
                    stateIneqConstraints_[i] = std::move(result.stateIneqConstraints);
                    stateInputIneqConstraints_[i] = std::move(result.stateInputIneqConstraints);
                    constraintsProjection_[i] = std::move(result.constraintsProjection);
                    projectionMultiplierCoefficients_[i] = std::move(result.projectionMultiplierCoefficients);
                }

                i = timeIndex++;
            }

            if (i == N) {
                // Only one worker will execute this
                const scalar_t tN = getIntervalStart(time[N]);
                auto result = multiple_shooting::setupTerminalNode(ocpDefinition, tN, x[N]);
                metrics[i] = multiple_shooting::computeMetrics(result);
                workerPerformance += multiple_shooting::computePerformanceIndex(result);
                cost_[i] = std::move(result.cost);
                stateInputEqConstraints_[i].resize(0, x[i].size());
                stateIneqConstraints_[i] = std::move(result.ineqConstraints);
            }

            // Accumulate! Same worker might run multiple tasks
            performance[workerId] += workerPerformance;
        };
        runParallel(std::move(parallelTask));

        // Account for initial state in performance
        vector_t initDynamicsViolation = initState - x.front();
        if (numFreeInitialStates_) initDynamicsViolation.tail(numFreeInitialStates_).setZero();
        metrics.front().dynamicsViolation += initDynamicsViolation;
        performance.front().dynamicsViolationSSE += initDynamicsViolation.squaredNorm();

        // Sum performance of the threads
        PerformanceIndex totalPerformance = std::accumulate(std::next(performance.begin()), performance.end(),
                                                            performance.front());
        totalPerformance.merit = totalPerformance.cost + totalPerformance.equalityLagrangian + totalPerformance.
                                 inequalityLagrangian;

        return totalPerformance;
    }

    PerformanceIndex SqpSolver::computePerformance(const std::vector<AnnotatedTime> &time, const vector_t &initState,
                                                   const vector_array_t &x,
                                                   const vector_array_t &u, std::vector<Metrics> &metrics) {
        // Problem size
        const int N = static_cast<int>(time.size()) - 1;
        metrics.resize(N + 1);

        std::vector<PerformanceIndex> performance(settings_.nThreads, PerformanceIndex());
        std::atomic_int timeIndex{0};
        auto parallelTask = [&](int workerId) {
            // Get worker specific resources
            OptimalControlProblem &ocpDefinition = ocpDefinitions_[workerId];

            int i = timeIndex++;
            while (i < N) {
                if (time[i].event == AnnotatedTime::Event::PreEvent) {
                    // Event node
                    metrics[i] = multiple_shooting::computeEventMetrics(ocpDefinition, time[i].time, x[i], x[i + 1]);
                    performance[workerId] += toPerformanceIndex(metrics[i]);
                } else {
                    // Normal, intermediate node
                    const scalar_t ti = getIntervalStart(time[i]);
                    const scalar_t dt = getIntervalDuration(time[i], time[i + 1]);
                    metrics[i] = multiple_shooting::computeIntermediateMetrics(
                        ocpDefinition, discretizer_, ti, dt, x[i], x[i + 1], u[i]);
                    performance[workerId] += toPerformanceIndex(metrics[i], dt);
                }

                i = timeIndex++;
            }

            if (i == N) {
                // Only one worker will execute this
                const scalar_t tN = getIntervalStart(time[N]);
                metrics[N] = multiple_shooting::computeTerminalMetrics(ocpDefinition, tN, x[N]);
                performance[workerId] += toPerformanceIndex(metrics[N]);
            }
        };
        runParallel(std::move(parallelTask));

        // Account for initial state in performance
        vector_t initDynamicsViolation = initState - x.front();
        if (numFreeInitialStates_) initDynamicsViolation.tail(numFreeInitialStates_).setZero();
        metrics.front().dynamicsViolation += initDynamicsViolation;
        performance.front().dynamicsViolationSSE += initDynamicsViolation.squaredNorm();

        // Sum performance of the threads
        PerformanceIndex totalPerformance = std::accumulate(std::next(performance.begin()), performance.end(),
                                                            performance.front());
        totalPerformance.merit = totalPerformance.cost + totalPerformance.equalityLagrangian + totalPerformance.
                                 inequalityLagrangian;
        return totalPerformance;
    }

    sqp::StepInfo SqpSolver::takeStep(const PerformanceIndex &baseline,
                                      const std::vector<AnnotatedTime> &timeDiscretization,
                                      const vector_t &initState, const OcpSubproblemSolution &subproblemSolution,
                                      vector_array_t &x,
                                      vector_array_t &u, std::vector<Metrics> &metrics) {
        using StepType = FilterLinesearch::StepType;

        /*
         * Filter linesearch based on:
         * "On the implementation of an interior-point filter line-search algorithm for large-scale nonlinear programming"
         * https://link.springer.com/article/10.1007/s10107-004-0559-y
         */
        if (settings_.printLinesearch) {
            std::cerr << std::setprecision(9) << std::fixed;
            std::cerr << "\n=== Linesearch ===\n";
            std::cerr << "Baseline:\n" << baseline << "\n";
        }

        // Baseline costs
        const scalar_t baselineConstraintViolation = FilterLinesearch::totalConstraintViolation(baseline);

        // Update norm
        const auto &dx = subproblemSolution.deltaXSol;
        const auto &du = subproblemSolution.deltaUSol;
        const auto deltaUnorm = multiple_shooting::trajectoryNorm(du);
        const auto deltaXnorm = multiple_shooting::trajectoryNorm(dx);

        scalar_t alpha = 1.0;
        vector_array_t xNew(x.size());
        vector_array_t uNew(u.size());
        std::vector<Metrics> metricsNew(metrics.size());
        do {
            // Compute step
            multiple_shooting::incrementTrajectory(u, du, alpha, uNew);
            multiple_shooting::incrementTrajectory(x, dx, alpha, xNew);

            // Compute cost and constraints
            const PerformanceIndex performanceNew = computePerformance(timeDiscretization, initState, xNew, uNew,
                                                                       metricsNew);

            // Step acceptance and record step type
            bool stepAccepted;
            StepType stepType;
            std::tie(stepAccepted, stepType) =
                    filterLinesearch_.acceptStep(baseline, performanceNew,
                                                 alpha * subproblemSolution.armijoDescentMetric);

            if (settings_.printLinesearch) {
                std::cerr << "Step size: " << alpha << ", Step Type: " << toString(stepType)
                        << (stepAccepted ? std::string{" (Accepted)"} : std::string{" (Rejected)"}) << "\n";
                std::cerr << "|dx| = " << alpha * deltaXnorm << "\t|du| = " << alpha * deltaUnorm << "\n";
                std::cerr << performanceNew << "\n";
            }

            if (stepAccepted) {
                // Return if step accepted
                x = std::move(xNew);
                u = std::move(uNew);
                metrics = std::move(metricsNew);

                // Prepare step info
                sqp::StepInfo stepInfo;
                stepInfo.stepSize = alpha;
                stepInfo.stepType = stepType;
                stepInfo.dx_norm = alpha * deltaXnorm;
                stepInfo.du_norm = alpha * deltaUnorm;
                stepInfo.performanceAfterStep = performanceNew;
                stepInfo.totalConstraintViolationAfterStep = FilterLinesearch::totalConstraintViolation(performanceNew);
                return stepInfo;
            } else {
                // Try smaller step
                alpha *= settings_.alpha_decay;

                // Detect too small step size during back-tracking to escape early. Prevents going all the way to alpha_min
                if (alpha * deltaXnorm < settings_.deltaTol && alpha * deltaUnorm < settings_.deltaTol) {
                    if (settings_.printLinesearch) {
                        std::cerr << "Exiting linesearch early due to too small primal steps |dx|: " << alpha *
                                deltaXnorm
                                << ", and or |du|: " << alpha * deltaUnorm << " are below deltaTol: " << settings_.
                                deltaTol << "\n";
                    }
                    break;
                }
            }
        } while (alpha >= settings_.alpha_min);

        // Alpha_min reached -> Don't take a step
        sqp::StepInfo stepInfo;
        stepInfo.stepSize = 0.0;
        stepInfo.stepType = StepType::ZERO;
        stepInfo.dx_norm = 0.0;
        stepInfo.du_norm = 0.0;
        stepInfo.performanceAfterStep = baseline;
        stepInfo.totalConstraintViolationAfterStep = FilterLinesearch::totalConstraintViolation(baseline);

        if (settings_.printLinesearch) {
            std::cerr << "[Linesearch terminated] Step size: " << stepInfo.stepSize << ", Step Type: " << toString(
                stepInfo.stepType) << "\n";
        }

        return stepInfo;
    }

    sqp::Convergence SqpSolver::checkConvergence(int iteration, const PerformanceIndex &baseline,
                                                 const sqp::StepInfo &stepInfo) const {
        using Convergence = sqp::Convergence;
        if ((iteration + 1) >= settings_.sqpIteration) {
            // Converged because the next iteration would exceed the specified number of iterations
            return Convergence::ITERATIONS;
        } else if (stepInfo.stepSize < settings_.alpha_min) {
            // Converged because step size is below the specified minimum
            return Convergence::STEPSIZE;
        } else if (std::abs(stepInfo.performanceAfterStep.merit - baseline.merit) < settings_.costTol &&
                   FilterLinesearch::totalConstraintViolation(stepInfo.performanceAfterStep) < settings_.g_min) {
            // Converged because the change in merit is below the specified tolerance while the constraint violation is below the minimum
            return Convergence::METRICS;
        } else if (stepInfo.dx_norm < settings_.deltaTol && stepInfo.du_norm < settings_.deltaTol) {
            // Converged because the change in primal variables is below the specified tolerance
            return Convergence::PRIMAL;
        } else {
            // None of the above convergence criteria were met -> not converged.
            return Convergence::FALSE;
        }
    }
} // namespace ocs2
