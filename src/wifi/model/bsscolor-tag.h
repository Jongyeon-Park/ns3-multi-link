#include <stdint.h>
#include <ostream>

#include "ns3/tag.h"

namespace ns3 {

class BssColorTag : public Tag
{
  public:
    BssColorTag ();
    BssColorTag (uint8_t color);
    static TypeId GetTypeId (void);
    virtual TypeId GetInstanceTypeId (void) const;
    virtual uint32_t GetSerializedSize (void) const;
    virtual void Serialize (TagBuffer i) const;
    virtual void Deserialize (TagBuffer i);
    virtual void Print (std::ostream &os) const;
    void Set (uint8_t color);
    uint8_t Get (void) const;
  private:
    uint8_t m_bsscolor;
};

} // namespace ns3
