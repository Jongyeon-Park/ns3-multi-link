#include "ns3/assert.h"
#include "ns3/packet.h"
#include "ns3/uinteger.h"

#include "standard-tag.h"

namespace ns3{

TypeId
StandardTag::GetTypeId (void){
	static TypeId tid = TypeId ("ns3::StandardTag")
		.SetParent<Tag> ()
		.AddConstructor<StandardTag> ()
		.AddAttribute ("Standard", "",
										UintegerValue(0),
										MakeUintegerAccessor (&StandardTag::Get, &StandardTag::Set),
										MakeUintegerChecker <uint8_t> (0, 64))
		;
	return tid;
}
TypeId
StandardTag::GetInstanceTypeId (void) const
{
	return GetTypeId();
}

StandardTag::StandardTag(void)
	:m_stand(0){
}

uint32_t
StandardTag::GetSerializedSize(void) const
{
	return sizeof (uint8_t);
}

void
StandardTag::Serialize (TagBuffer i ) const
{
	i.WriteU8 (m_stand);
}
void
StandardTag::Deserialize (TagBuffer i )
{
	m_stand = i.ReadU8();
}

void
StandardTag::Print (std::ostream &os)const
{
	switch (m_stand){
		case 1:
			os << " 802.11a" ;
			break;
		case 2:
			os << " 802.11b" ;
			break;
		case 3:
			os << " 802.11g" ;
			break;
		case 4:
			os << " 802.11n" ;
			break;
		case 5:
			os << " 802.11ac (Wi-Fi 5)" ;
			break;
		case 6:
			os << " 802.11ax (Wi-Fi 6)" ;
			break;
		case 7:
			os << " 802.11be (Wi-Fi 7)" ;
			break;
		default:
			NS_ASSERT(false);
	}
}
void
StandardTag::Set (uint8_t s){
	m_stand=s;
}
uint8_t
StandardTag::Get (void ) const
{
	return m_stand;
}

}
