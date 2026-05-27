#include "ns3/assert.h"
#include "ns3/packet.h"
#include "ns3/boolean.h"
#include "ns3/uinteger.h"
#include "ns3/integer.h"
#include "bsscolor-tag.h"

namespace ns3 {

TypeId 
BssColorTag::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3::BssColorTag")
    .SetParent<Tag> ()
    .AddConstructor<BssColorTag> ()
    .AddAttribute ("BssColor", "Integer that indicates BSS Color of this packet", 
                   UintegerValue (0),
                   MakeUintegerAccessor (&BssColorTag::Get, &BssColorTag::Set),
                   MakeUintegerChecker<uint8_t>(0, 64))
  ;
  return tid;
}

TypeId 
BssColorTag::GetInstanceTypeId (void) const
{
  return GetTypeId ();
}

BssColorTag::BssColorTag ()
  : m_bsscolor (0)
{
}

BssColorTag::BssColorTag (uint8_t color)
  : m_bsscolor (color)
{
}

uint32_t 
BssColorTag::GetSerializedSize (void) const
{
  return sizeof (uint8_t);
}
void 
BssColorTag::Serialize (TagBuffer i) const
{
  i.WriteU8 (m_bsscolor);
}
void 
BssColorTag::Deserialize (TagBuffer i)
{
  m_bsscolor = i.ReadU8 ();
}
void 
BssColorTag::Print (std::ostream &os) const
{
  os << "BSS Color =" << m_bsscolor;
}
void 
BssColorTag::Set (uint8_t color)
{
  m_bsscolor = color;
}
uint8_t
BssColorTag::Get (void) const
{
  return m_bsscolor;
}

} //namespace ns3
