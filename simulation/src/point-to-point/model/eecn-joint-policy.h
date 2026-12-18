#ifndef EECN_JOINT_POLICY_H
#define EECN_JOINT_POLICY_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace ns3 {

// Per-QP spatial control. The only feedback is the logical path and its CE bit.
class EecnJointPolicy {
public:
  enum Mode : uint32_t { Disabled, RoutingOnly, Adaptive, Fixed, Gated, Hard, Persistent,
                         Duration, Span, Hold, Arrival, Verify };

  static bool IsVerification(uint32_t mode)
  {
    return mode == Hold || mode == Arrival || mode == Verify;
  }

  uint32_t Generation() const { return m_generation; }

  struct Decision {
    uint16_t valid = 0;
    uint16_t hot = 0;
    int oldWeight = maxWeight;
    int newWeight = maxWeight;
    double decreaseScale = 1.0;
    bool eligible = false;
    bool strongCut = false;
    bool opportunity = false, triple = false, threeCe = false, spaced = false;
    bool started = false, delayed = false, accepted = false, enough = false;
    uint32_t generation = 0, postSamples = 0, postMarks = 0;
    double priorRate = 0;

    // Called for a foreground cross-server congestion notification only.
    // Fixed applies even if this notification has no usable path sample.
    double Scale(uint32_t mode, double fixed) const
    {
      if (mode == Fixed || ((mode == Gated || mode == Hard || mode == Persistent ||
                             mode == Duration || mode == Span || IsVerification(mode)) && eligible))
        return fixed;
      return mode == Adaptive ? decreaseScale : 1.0;
    }
  };

  Decision Observe(uint64_t now, uint16_t path, uint16_t count, bool marked,
                   uint32_t mode = Adaptive, uint32_t stride = 1, uint32_t sentGeneration = 0)
  {
    Decision decision;
    if (path >= count || (stride != 1 && stride != 2 && stride != 4))
      return decision;
    if (m_paths.size() != count)
      m_paths.assign(count, Path{});
    if (count < 2)
      return decision;

    auto& current = m_paths[path];
    current.Record(now, marked, stride);
    decision.oldWeight = decision.newWeight = current.weight;
    // Separate arrival order from send order. A different path may have
    // started another trial on this QP, so later generations are valid too.
    auto& trial = current.trial;
    if (trial.generation && now - trial.start > freshnessNs)
      trial = Trial{};
    if (trial.generation)
    {
      decision.delayed = sentGeneration < trial.generation;
      decision.accepted = mode == Arrival || !decision.delayed;
      if (decision.accepted)
      {
        ++trial.samples;
        trial.marks += marked;
        decision.enough = trial.samples == 2;
      }
      decision.generation = trial.generation;
      decision.priorRate = trial.priorRate;
      decision.postSamples = trial.samples;
      decision.postMarks = trial.marks;
    }
    uint16_t cold = 0;
    for (const auto& candidate : m_paths)
    {
      if (!candidate.Valid(now))
        continue;
      ++decision.valid;
      decision.hot += candidate.Rate() >= hotRate;
      if (candidate.Rate() <= coldRate && !candidate.RecentMark(now))
        ++cold;
    }
    if (!current.Valid(now))
      return decision;

    // One isolated CE is insufficient to infer a localized bottleneck. Require
    // enough distinct alternatives to absorb traffic without moving the hotspot.
    const double coverage = double(decision.hot) / decision.valid;
    const bool movable = current.Rate() >= hotRate && current.RepeatedMarks(now) &&
                         current.weight > 1 && 4 * decision.valid >= 3 * count &&
                         2 * cold >= decision.valid;
    decision.eligible = marked && movable;
    if (decision.eligible)
      decision.decreaseScale = 0.25 + 0.75 * std::max(0.0, (coverage - 0.25) / 0.5);

    if (now < current.nextChange)
      return decision;
    if (movable)
    {
      if (trial.generation)
      {
        // Hold is the no-escalation control. Keep the first step unless
        // new marks corroborate congestion and the spatial gate still holds.
        if (mode == Hold || !decision.accepted || !marked || trial.marks < 2 ||
            double(trial.marks) / trial.samples < trial.priorRate)
          return decision;
        decision.strongCut = true;
      }
      // Shift more traffic when congestion is concentrated on one path.
      const int reduced = coverage <= 0.25 ? current.weight / 2 : 3 * current.weight / 4;
      // Only the migration step differs from gated DCQCN. Keep a probe share
      // on the affected path even when all three most recent ACKs carried CE.
      // A short train of CE-marked packets may be a single burst. In the
      // duration variant the three arrivals must span a full control cooldown.
      decision.opportunity = true;
      current.TemporalEvidence(now, stride, decision);
      decision.strongCut = decision.strongCut || mode == Hard || (mode == Persistent && decision.threeCe) ||
                           (mode == Span && decision.spaced) ||
                           (mode == Duration && decision.threeCe && decision.spaced);
      current.weight = decision.strongCut ? 1 : std::max(1, reduced);
    }
    else if (current.Rate() <= coldRate && current.weight < maxWeight)
      ++current.weight;

    if (current.weight != decision.oldWeight)
    {
      current.nextChange = now + cooldownNs;
      trial = Trial{};
      if (IsVerification(mode) && current.weight < decision.oldWeight && current.weight > 1)
      {
        trial.start = now;
        trial.generation = ++m_generation;
        trial.priorRate = current.Rate();
        decision.started = true;
        decision.generation = trial.generation;
        decision.priorRate = trial.priorRate;
      }
    }
    decision.newWeight = current.weight;
    return decision;
  }

  // Apply new weights at the next send. Carry credits across changes so that
  // even a path at the minimum weight keeps getting probes.
  uint16_t SelectPath(uint64_t now, uint32_t phase)
  {
    const uint32_t count = m_paths.size();
    if (count < 2)
      return 0;
    int total = 0;
    for (auto& path : m_paths)
    {
      path.Expire(now);
      total += path.weight;
    }
    if (total == maxWeight * static_cast<int>(count))
      return 0; // Seeded packet RR while all weights are neutral.

    const uint32_t first = phase % count;
    uint32_t best = first;
    for (uint32_t offset = 0; offset < count; ++offset)
    {
      const uint32_t i = (first + offset) % count;
      m_paths[i].credit += m_paths[i].weight;
      if (m_paths[i].credit > m_paths[best].credit)
        best = i;
    }
    m_paths[best].credit -= total;
    return static_cast<uint16_t>(best + 1);
  }

private:
  static constexpr uint64_t freshnessNs = 256000;
  static constexpr uint64_t halfLifeNs = 128000;
  static constexpr uint64_t cooldownNs = 64000;
  static constexpr double hotRate = 0.20;
  static constexpr double coldRate = 0.10;
  static constexpr int maxWeight = 8;

  struct Trial {
    uint64_t start = 0;
    uint32_t generation = 0, samples = 0, marks = 0;
    double priorRate = 0;
  };

  struct Path {
    Trial trial;
    std::array<uint64_t, 3> recent{};
    unsigned samples = 0;
    uint8_t ceRun = 0;
    // Optional experimental history. The spatial gate always uses every ACK.
    struct Sample { uint64_t time; bool marked; };
    std::vector<Sample> history;
    uint64_t lastMark = UINT64_MAX, previousMark = UINT64_MAX;
    double mass = 0, marks = 0;
    uint64_t nextChange = 0;
    int weight = maxWeight, credit = 0;

    uint64_t LastAck() const { return recent.back(); }
    bool Valid(uint64_t now) const
    {
      return samples == recent.size() && now - recent.front() <= freshnessNs;
    }
    double Rate() const { return marks / mass; }
    bool RecentMark(uint64_t now) const
    {
      return lastMark != UINT64_MAX && now - lastMark <= freshnessNs;
    }
    bool RepeatedMarks(uint64_t now) const
    {
      return previousMark != UINT64_MAX && now - previousMark <= freshnessNs;
    }

    void Expire(uint64_t now)
    {
      if (samples && now - LastAck() > freshnessNs)
      {
        // Only reset feedback. The running scheduler must keep its credit sum.
        samples = 0;
        ceRun = 0;
        trial = Trial{};
        history.clear();
        mass = marks = 0;
        weight = maxWeight;
        nextChange = 0;
      }
    }
    void TemporalEvidence(uint64_t now, uint32_t stride, Decision& d) const
    {
      if (stride == 1)
      {
        d.triple = true; // The spatial gate already checked Valid(now).
        d.threeCe = ceRun == 3;
        d.spaced = now - recent.front() >= cooldownNs;
        return;
      }
      // Use ACKs i, i-k, i-2k. Keep the same decision opportunities even
      // when testing a sparse temporal signal. Never reuse stale samples.
      if (history.size() < 2 * stride + 1 || now - history.front().time > freshnessNs)
        return;
      d.triple = true;
      d.threeCe = history.front().marked && history[stride].marked && history.back().marked;
      d.spaced = now - history.front().time >= cooldownNs;
    }
    void Record(uint64_t now, bool marked, uint32_t stride)
    {
      Expire(now);
      if (stride > 1)
      {
        if (history.size() >= 2 * stride + 1)
          history.erase(history.begin(), history.end() - 2 * stride);
        history.push_back({now, marked});
      }
      const double decay = std::exp2(-double(now - LastAck()) / halfLifeNs);
      mass = mass * decay + 1;
      marks = marks * decay + marked;
      ceRun = marked ? std::min(3, ceRun + 1) : 0;
      if (marked)
      {
        previousMark = lastMark;
        lastMark = now;
      }
      recent = {recent[1], recent[2], now};
      if (samples < recent.size())
        ++samples;
    }
  };

  std::vector<Path> m_paths;
  uint32_t m_generation = 0;
};

} // namespace ns3
#endif
