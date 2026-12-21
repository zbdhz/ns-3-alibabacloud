#ifndef RDMA_BASELINES_H
#define RDMA_BASELINES_H

#include <algorithm>
#include <array>
#include <bitset>
#include <cstdint>
#include <random>
#include <string>

namespace ns3 {

// Per foreground QP. Entropy values on the tag are one-based (zero means RR).
class RdmaBaseline {
public:
    enum Mode : uint32_t { Off, Reps, TimelyRR, STrackLB, STrackCore, DurationLB, ReuseLB };
    enum Control { Native, Dcqcn, Gate, Window };
    struct Experiment {
        Mode route = Off;
        Control cc = Native;
        bool hash = false, wait = false;
        bool Parse(const std::string& name) {
            if (name.compare(0, 6, "cross-") != 0) return false;
            const auto first = name.find('-', 6);
            if (first == std::string::npos) return false;
            const auto second = name.find('-', first + 1);
            if (second == std::string::npos) return false;
            const auto lb = name.substr(6, first - 6);
            const auto control = name.substr(first + 1, second - first - 1);
            const auto variant = name.substr(second + 1);
            route = lb == "reps" ? Reps : lb == "strack" ? STrackLB :
                    lb == "duration" ? DurationLB : lb == "reuse" ? ReuseLB : Off;
            cc = control == "dcqcn" ? Dcqcn : control == "gate" ? Gate :
                 control == "window" ? Window : Native;
            hash = variant == "hash";
            wait = variant == "wait";
            return route != Off && cc != Native && (variant == "direct" || hash || wait);
        }
    };
    Control control = Native;
    // Integral of distinct transmitted but cumulatively unacknowledged bytes.
    // A NACK rolls back snd_nxt, never the highest sequence sent.
    uint64_t high = 0, area = 0, begin = 0, last = 0, peak = 0;
    void Account(uint64_t now, uint64_t una, uint64_t sentEnd = 0) {
        area += (now - last) * (high - una);
        last = now;
        high = std::max(high, sentEnd);
        peak = std::max(peak, high - una);
    }
    Mode mode = Off;
    uint64_t packets = 0, reused = 0, samples = 0, marked = 0, rttSum = 0, cuts = 0;

    bool UsesRtt() const { return mode == TimelyRR || mode == STrackCore || control == Window; }

    void Start(Mode value, uint32_t seed, uint64_t now, uint64_t baseNs,
               uint32_t winBytes, uint32_t mtu, Control cc = Native) {
        begin = last = now;
        control = cc;
        mode = value;
        random.seed(seed);
        base = baseNs;
        lastCut = lastFair = lastMeasure = now;
        maxWindow = std::max(1.0, double(winBytes) / mtu);
        achieved = window = maxWindow;
        bdpScale = double(winBytes) / 150000;
        cursor = random() % Active();
    }

    uint16_t Select(uint16_t weighted = 0) {
        ++packets;
        if (mode == TimelyRR || mode == Off)
            return 0;
        if (mode == DurationLB || (mode == ReuseLB && weighted))
            return weighted;
        if (mode == Reps || mode == ReuseLB) {
            if (!size && mode == ReuseLB)
                return 0; // Seeded RR when no clean ACK is available.
            if (!size)
                return 1 + std::uniform_int_distribution<int>(0, control == Native ? 255 : 3)(random);
            ++reused;
            uint16_t ev = fifo[head];
            head = (head + 1) % fifo.size();
            --size;
            return ev;
        }
        // STrack Alg. 2. Only the first skipped bit is cleared per packet.
        if (pending) {
            ++reused;
            cursor = pending - 1;
            pending = 0;
        } else {
            const unsigned active = Active();
            cursor = (cursor + 1) % active;
            if (congested[cursor]) {
                congested.reset(cursor);
                do {
                    cursor = (cursor + 1) % active;
                } while (congested[cursor]);
            }
        }
        return cursor + 1;
    }

    void Observe(uint16_t ev, bool ce, uint64_t rtt) {
        ++samples;
        marked += ce;
        rttSum += rtt;
        if (!ev || ev > 256)
            return;
        if ((mode == Reps || mode == ReuseLB) && !ce) {
            // REPS: overwrite the oldest unused entropy on overflow.
            fifo[(head + size) % fifo.size()] = ev;
            if (size == fifo.size())
                head = (head + 1) % fifo.size();
            else
                ++size;
        } else if (mode == STrackCore || mode == STrackLB) {
            congested.set(ev - 1, ce);
            pending = ce ? 0 : ev;
        }
    }

    // STrack Algs. 3-4, Table 1. Window in MTUs, time in ns.
    uint32_t Adjust(uint64_t now, uint64_t rtt, bool ce, uint64_t ackBytes, uint32_t mtu) {
        received += ackBytes;
        if (now - lastMeasure > 2 * base) {
            achieved = double(received) / mtu;
            received = 0;
            lastMeasure = now;
        }
        const double delay = rtt > base ? rtt - base : 0;
        avg = 0.875 * avg + 0.125 * delay;
        if (!ce && delay > 3 * base) {
            window += 5 * bdpScale / window;
        } else if (!ce && delay < base) {
            window += 4 * bdpScale * (base - delay) / 12000 / window;
        } else if (now - lastCut > base && avg > base && delay > base) {
            if (delay > 3 * base && achieved < maxWindow / 8)
                window = achieved;
            else
                window *= std::max(0.5, 1 - 0.8 * (avg - base) / avg);
            lastCut = now;
        }
        if (now - lastFair > base) {
            window += 0.15 * bdpScale;
            lastFair = now;
        }
        window = std::clamp(window, 1.0, maxWindow);
        return static_cast<uint32_t>(window * mtu + 0.5);
    }

private:
    unsigned Active() const { return control == Native ? std::clamp(unsigned(2 * window), 8u, 256u) : 4u; }
    std::minstd_rand random;
    std::array<uint16_t, 8> fifo{};
    unsigned head = 0, size = 0, cursor = 0, pending = 0;
    std::bitset<256> congested;
    uint64_t base = 0, lastCut = 0, lastFair = 0, lastMeasure = 0, received = 0;
    double window = 1, maxWindow = 1, achieved = 1, bdpScale = 0, avg = 0;
};

} // namespace ns3
#endif
