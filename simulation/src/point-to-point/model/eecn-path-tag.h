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
  uint32_t GetSerializedSize() const override { return 4; }
  void Serialize(TagBuffer buffer) const override {
    buffer.WriteU16(path);
    buffer.WriteU16(count);
  }
  void Deserialize(TagBuffer buffer) override {
    path = buffer.ReadU16();
    count = buffer.ReadU16();
  }
  void Print(std::ostream& out) const override {
    out << "path=" << path << " count=" << count;
  }

  // Path indices are one-based. Zero requests the switch's default selection.
  uint16_t path = 0;
  uint16_t count = 0;
};
} // namespace ns3
#endif
