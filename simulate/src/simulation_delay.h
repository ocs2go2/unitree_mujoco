#pragma once

#include <cmath>
#include <cstdlib>
#include <deque>
#include <stdexcept>
#include <string>
#include <utility>

namespace simulation_delay {
inline double milliseconds(const char* name) {
  const char* value = std::getenv(name);
  if (!value || !*value) return 0;
  size_t end = 0;
  const double ms = std::stod(value, &end);
  if (end != std::string(value).size() || !std::isfinite(ms) || ms < 0 || ms > 100)
    throw std::invalid_argument(std::string(name) + " must be finite and within [0,100] ms");
  return ms;
}

// Simulation-time FIFO, advanced only by the physics thread. The first value
// appears after the configured delay. Nonintegral delays round up to a step.
template<class T> class Queue {
public:
  explicit Queue(double seconds = 0) : delay_(seconds) {
    if (!std::isfinite(seconds) || seconds < 0) throw std::invalid_argument("Invalid delay");
  }
  bool update(double now, const T& value, T& output) {
    if (now < last_) { pending_.clear(); ready_ = false; }
    last_ = now;
    if (delay_ == 0) { output=value; return true; }
    pending_.emplace_back(now, value);
    while (!pending_.empty() && pending_.front().first + delay_ <= now + 1e-12) {
      active_ = std::move(pending_.front().second);
      pending_.pop_front(); ready_ = true;
    }
    if (ready_) output = active_;
    return ready_;
  }
private:
  double delay_, last_ = -1;
  bool ready_ = false;
  std::deque<std::pair<double,T>> pending_;
  T active_{};
};
}  // namespace simulation_delay
