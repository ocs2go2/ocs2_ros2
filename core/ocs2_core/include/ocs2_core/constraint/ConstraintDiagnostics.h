#pragma once
#include <map>
#include <string>
#include <vector>
#include <ocs2_core/Types.h>

namespace ocs2 {
// Optional, separate interface: existing constraint base-class ABI is unchanged.
struct ConstraintRowDiagnostics {
  std::map<std::string, std::string> labels;
  std::map<std::string, scalar_t> values;
};
class ConstraintDiagnosticsProvider {
 public:
  virtual ~ConstraintDiagnosticsProvider() = default;
  virtual std::vector<ConstraintRowDiagnostics> getConstraintDiagnostics(
      scalar_t time, const vector_t& state, const vector_t& input) const = 0;
};
}  // namespace ocs2
