#ifndef EECN_PATH_TAG_H
#define EECN_PATH_TAG_H

#include "ns3/tag.h"

namespace ns3 {

// Simulation metadata shared by the data packet and its feedback ACK.
class EecnPathTag : public Tag {
public:
  static TypeId GetTypeId() {
    static TypeId type = TypeId("ns3::EecnPathTag").SetParent<Tag>().AddConstructor<EecnPathTag>();
    return type;
  }
  TypeId GetInstanceTypeId() const override { return GetTypeId(); }
  uint32_t GetSerializedSize() const override { return 19; }
  void Serialize(TagBuffer buffer) const override {
    buffer.WriteU16(path);
    buffer.WriteU16(count);
    buffer.WriteU32(generation);
    buffer.WriteU64(sentNs);
    buffer.WriteU16(entropy);
    buffer.WriteU8(mapping);
  }
  void Deserialize(TagBuffer buffer) override {
    path = buffer.ReadU16();
    count = buffer.ReadU16();
    generation = buffer.ReadU32();
    sentNs = buffer.ReadU64();
    entropy = buffer.ReadU16();
    mapping = buffer.ReadU8();
  }
  void Print(std::ostream& out) const override {
    out << "path=" << path << " count=" << count << " generation=" << generation;
  }

  // Path indices are one-based. Zero requests the switch's default selection.
  uint16_t path = 0;
  uint16_t count = 0;
  // Echoed sender token, independent of the switch and the CE bit.
  uint32_t generation = 0;
  uint64_t sentNs = 0;
  uint16_t entropy = 0;
  enum Mapping : uint8_t { Native, Direct4, Hash4 };
  uint8_t mapping = Native;
};
} // namespace ns3
#endif
