#ifndef EECN_EWMA_POLICY_H
#define EECN_EWMA_POLICY_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace ns3 {

class EecnEwmaPolicy {
public:
  bool Observe(uint64_t now, uint16_t path, uint16_t pathCount, bool marked)
  {
    if (pathCount < 2 || path >= pathCount)
      return false;
    if (m_paths.size() != pathCount)
      Reset(pathCount);

    auto& state = m_paths[path];
    const double decay = Decay(now - state.lastAck);
    state.samples = state.samples * decay + 1;
    state.marks = state.marks * decay + marked;
    state.lastAck = now;
    if (state.samples < minSamples || now < state.nextChange)
      return false;

    const double rate = state.marks / state.samples;
    const int oldWeight = state.weight;
    if (rate >= hotRate && state.weight > 1 && HasColdAlternative(now, path))
      state.weight = std::max(1, state.weight * 3 / 4);
    else if (rate <= coldRate && state.weight < initialWeight)
      ++state.weight;

    if (oldWeight == state.weight)
      return false;
    m_pendingTotal += state.weight - oldWeight;
    state.nextChange = now + cooldownNs;
    return true;
  }

  uint16_t SelectPath(uint32_t phase)
  {
    if (m_remaining == 0)
    {
      if (m_pendingTotal == initialWeight * static_cast<int>(m_paths.size()))
        return 0; // Use the switch's seeded packet round robin at equal weights.
      m_roundTotal = m_pendingTotal;
      m_remaining = m_roundTotal;
      for (auto& state : m_paths)
      {
        state.roundWeight = state.weight;
        state.credit = 0;
      }
    }

    // Smooth weighted round robin. One full round sends exactly roundWeight
    // packets on each path, including at least one sample on a downweighted path.
    const auto count = static_cast<uint32_t>(m_paths.size());
    const uint32_t first = phase % count;
    uint32_t selected = first;
    for (uint32_t i = 0; i < count; ++i)
    {
      const uint32_t path = (first + i) % count;
      auto& state = m_paths[path];
      state.credit += state.roundWeight;
      if (state.credit > m_paths[selected].credit)
        selected = path;
    }
    m_paths[selected].credit -= m_roundTotal;
    --m_remaining;
    return selected + 1;
  }

private:
  static constexpr uint64_t halfLifeNs = 128000;
  static constexpr uint64_t cooldownNs = 64000;
  static constexpr uint64_t maxSampleAgeNs = 4 * halfLifeNs;
  static constexpr double minSamples = 3;
  static constexpr double hotRate = 0.20;
  static constexpr double coldRate = 0.10;
  static constexpr int initialWeight = 8;

  struct Path
  {
    uint64_t lastAck = 0, nextChange = 0;
    double samples = 0, marks = 0;
    int weight = initialWeight;
    int roundWeight = 0, credit = 0;
  };

  static double Decay(uint64_t age)
  {
    return std::exp2(-static_cast<double>(age) / halfLifeNs);
  }

  bool HasColdAlternative(uint64_t now, uint16_t path) const
  {
    for (std::size_t i = 0; i < m_paths.size(); ++i)
    {
      const auto& other = m_paths[i];
      const auto age = now - other.lastAck;
      if (i != path && age <= maxSampleAgeNs && other.marks <= coldRate * other.samples &&
          other.samples * Decay(age) >= minSamples)
        return true;
    }
    return false;
  }

  void Reset(uint16_t pathCount)
  {
    m_paths.assign(pathCount, Path{});
    m_pendingTotal = initialWeight * pathCount;
    m_remaining = 0;
  }

  std::vector<Path> m_paths;
  int m_pendingTotal = 0;
  int m_roundTotal = 0;
  int m_remaining = 0;
};

} // namespace ns3

#endif
