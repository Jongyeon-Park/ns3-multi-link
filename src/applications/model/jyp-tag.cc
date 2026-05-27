#include "ns3/assert.h"
#include "ns3/packet.h"
#include "ns3/boolean.h"

#include "jyp-tag.h"

namespace ns3{

TypeId
JypTag::GetTypeId (void)
{
	static TypeId tid = TypeId ("ns3::JypTag")
		.SetParent<Tag>()
		.AddConstructor<JypTag>()
		;
	return tid;
}

TypeId
JypTag::GetInstanceTypeId (void) const
{
	return GetTypeId();
}

JypTag::JypTag(void)
	:m_last(false)
{
}

uint32_t
JypTag::GetSerializedSize (void) const
{
	return sizeof (bool);
}

void
JypTag::Serialize (TagBuffer i ) const
{
	i.WriteU8(m_last);
}

void
JypTag::Deserialize (TagBuffer i ) 
{
	m_last = i.ReadU8();
}
void
JypTag::Print(std::ostream &os) const
{
	os << "last "<< m_last;
}
void
JypTag::Set(bool last){
	m_last = last;
}
bool
JypTag::Get (void ) const
{
	return m_last;
}

}

