#pragma once
#include <boost/property_tree/ptree.hpp>
#include <ocs2_core/constraint/ConstraintDiagnostics.h>
#include <stdexcept>

namespace ocs2::sqp {
// Failure-only: preserve collection concatenation order, including inactive terms.
template <typename Collection>
void appendConstraintDiagnostics(boost::property_tree::ptree& rows, const Collection& collection,
    size_t expectedRows, const std::string& group, size_t node, scalar_t time, size_t mode,
    const vector_t& x, const vector_t& u, size_t& rowOffset) {
  size_t count=0;
  const auto names=collection.getTermNames();
  for (size_t termIndex=0;termIndex<names.size();++termIndex) {
    const auto& term=collection.getTerm(termIndex);
    if (!term.isActive(time)) continue;
    const size_t n=term.getNumConstraints(time);
    std::vector<ConstraintRowDiagnostics> details;
    if (const auto* provider=dynamic_cast<const ConstraintDiagnosticsProvider*>(&term)) {
      details=provider->getConstraintDiagnostics(time,x,u);
      if (details.size()!=n) throw std::runtime_error("Diagnostic provider row count mismatch: "+names[termIndex]);
    }
    for (size_t j=0;j<n;++j) {
      boost::property_tree::ptree row;
      row.put("node",node); row.put("row",rowOffset+count); row.put("time",time);
      row.put("mode",mode); row.put("group",group); row.put("constraint",names[termIndex]);
      row.put("term_row",j);
      if (!details.empty()) {
        for (const auto& entry:details[j].labels) row.put(entry.first,entry.second);
        for (const auto& entry:details[j].values) row.put(entry.first,entry.second);
      }
      rows.push_back({"",row}); ++count;
    }
  }
  if (count!=expectedRows) throw std::runtime_error("Constraint diagnostic mapping mismatch at node "+
      std::to_string(node)+" group "+group+": expected "+std::to_string(expectedRows)+", got "+std::to_string(count));
  rowOffset+=count;
}
}  // namespace ocs2::sqp
