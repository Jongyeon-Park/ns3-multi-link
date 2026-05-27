#include "ns3/assert.h"
#include "ns3/packet.h"
#include "ns3/boolean.h"
#include "ns3/integer.h"
#include "ns3/uinteger.h"

#include "addr-tag.h"

namespace ns3 {

TypeId 
AddrTag::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3::AddrTag")
    .SetParent<Tag> ()
    .AddConstructor<AddrTag> ()
		.AddAttribute("Addr", "",
									UintegerValue (0),
									MakeUintegerAccessor (&AddrTag::Get, & AddrTag::Set),
									MakeUintegerChecker<uint8_t> (0,64))
  ;
  return tid;
}
TypeId 
AddrTag::GetInstanceTypeId (void) const
{
  return GetTypeId ();
}

AddrTag::AddrTag(void)
	:m_addr(0){
}

uint32_t 
AddrTag::GetSerializedSize (void) const
{
  return sizeof (uint8_t);
}
void 
AddrTag::Serialize (TagBuffer i) const
{
  i.WriteU8 (m_addr);
}
void 
AddrTag::Deserialize (TagBuffer i)
{
  m_addr= i.ReadU8 ();
}
void 
AddrTag::Print (std::ostream &os) const
{
  os << "Addr =" << m_addr;
}
void 
AddrTag::Set (uint8_t addr)
{
  m_addr = addr;
}
uint8_t 
AddrTag::Get (void) const
{
  return m_addr;
}

}
