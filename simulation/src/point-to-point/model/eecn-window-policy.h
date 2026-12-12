#ifndef EECN_WINDOW_POLICY_H
#define EECN_WINDOW_POLICY_H

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace ns3 {

// Per-QP policy. Feedback windows are based on ACK arrival time.
class EecnWindowPolicy {
public:
  struct Decision {
    bool weightsChanged = false;
    bool notifyCc = false;
  };

  using WindowTrace = std::function<void(uint64_t epoch, std::size_t path,
      uint32_t samples, uint32_t marks, bool valid, bool coldAlternative,
      bool previousValid, double previousRate, int oldWeight, int newWeight,
      bool consecutive)>;

  Decision Observe(uint64_t nowNs, uint16_t path, uint16_t count, bool marked, uint8_t ablation = 0,
                   uint64_t windowNs = 16000, const WindowTrace& trace = {}) {
    if (count < 2 || path >= count)
      return {};
    if (paths.size() != count)
      Reset(count);
    if (ablation != 0)
      return ObserveWindow(nowNs / windowNs, path, marked, ablation == 2, trace);
    ++paths[path].samples;
    paths[path].marks += marked;
    // A path is judged once it has collected enough samples; slower paths keep
    // accumulating and are judged by their own evidence, not by a timer.
    return paths[path].samples >= minSamples ? ClosePath(path) : Decision{};
  }

  // A zero result leaves selection to the switch's random-start RR.
  uint16_t SelectPath() {
    if (!weighted)
      return 0;
    int total = 0;
    std::size_t best = 0;
    for (std::size_t i = 0; i < paths.size(); ++i) {
      auto& path = paths[i];
      path.credit += path.weight;
      total += path.weight;
      if (path.credit > paths[best].credit)
        best = i;
    }
    paths[best].credit -= total;
    return static_cast<uint16_t>(best + 1);
  }

private:
  static constexpr uint32_t minSamples = 3;
  static constexpr double hotRate = 0.10;
  static constexpr double coldRate = 0.05;
  static constexpr double trendThreshold = 0.05;
  static constexpr int maxWeight = 8;

  struct Path {
    uint32_t samples = 0;
    uint32_t marks = 0;
    double previous = 0;
    bool previousValid = false;
    int weight = maxWeight;
    int credit = 0;
  };

  void Reset(uint16_t count) {
    paths.assign(count, Path{});
    windowEpoch = invalidEpoch;
    weighted = false;
  }

  Decision ObserveWindow(uint64_t epoch, uint16_t path, bool marked, bool trend, const WindowTrace& trace) {
    Decision decision;
    if (windowEpoch != epoch) {
      if (windowEpoch != invalidEpoch && epoch == windowEpoch + 1) {
        bool hasCold = std::any_of(paths.begin(), paths.end(), [](const Path& p) {
          return p.samples >= minSamples && double(p.marks) / p.samples <= coldRate;
        });
        for (std::size_t index = 0; index < paths.size(); ++index) {
          auto& p = paths[index];
          const bool valid = p.samples >= minSamples;
          const double rate = valid ? double(p.marks) / p.samples : 0.0;
          const int old = p.weight;
          if (valid && rate >= hotRate && hasCold) {
            const double change = trend && p.previousValid ? rate - p.previous : 0.0;
            if (change >= -trendThreshold)
              p.weight = std::max(1, p.weight - (change > trendThreshold ? 3 : 1));
          } else if (valid && rate <= coldRate) {
            p.weight = std::min(maxWeight, p.weight + 1);
          }
          decision.weightsChanged |= old != p.weight;
          if (trace)
            trace(windowEpoch, index, p.samples, p.marks, valid, hasCold,
                  p.previousValid, p.previous, old, p.weight, true);
          p.previous = rate;
          p.previousValid = valid;
        }
      } else {
        for (std::size_t index = 0; index < paths.size(); ++index) {
          auto& p = paths[index];
          if (trace && windowEpoch != invalidEpoch)
            trace(windowEpoch, index, p.samples, p.marks, p.samples >= minSamples,
                  false, p.previousValid, p.previous, p.weight, p.weight, false);
          p.previousValid = false;
        }
      }
      for (auto& p : paths) {
        p.samples = 0;
        p.marks = 0;
      }
      windowEpoch = epoch;
      if (decision.weightsChanged)
        RefreshWeights();
    }
    ++paths[path].samples;
    paths[path].marks += marked;
    return decision;
  }

  void RefreshWeights() {
    for (auto& path : paths)
      path.credit = 0;
    weighted = std::any_of(paths.begin(), paths.end(), [&](const Path& path) {
      return path.weight != paths.front().weight;
    });
  }

  Decision ClosePath(std::size_t index) {
    Decision decision;
    auto& path = paths[index];
    const double rate = double(path.marks) / path.samples;
    const bool hot = rate >= hotRate;
    const bool cold = rate <= coldRate;
    // Only shift weight away from a hot path when the QP has evidence that a
    // colder alternative exists.
    const bool hasCold = std::any_of(paths.begin(), paths.end(), [&](const Path& other) {
      return &other != &path && other.previousValid && other.previous <= coldRate;
    });
    const int old = path.weight;
    if (hot && hasCold) {
      const double change = path.previousValid ? rate - path.previous : 0.0;
      if (change >= -trendThreshold)
        path.weight = std::max(1, path.weight - (change > trendThreshold ? 3 : 1));
    } else if (cold) {
      path.weight = std::min(maxWeight, path.weight + 1);
    }
    decision.weightsChanged = old != path.weight;
    path.previous = rate;
    path.previousValid = true;
    path.samples = 0;
    path.marks = 0;
    if (decision.weightsChanged)
      RefreshWeights();
    return decision;
  }

  static constexpr uint64_t invalidEpoch = UINT64_MAX;
  uint64_t windowEpoch = invalidEpoch;
  std::vector<Path> paths;
  bool weighted = false;
};
} // namespace ns3
#endif
