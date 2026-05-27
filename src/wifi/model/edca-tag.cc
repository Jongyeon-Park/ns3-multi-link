#include "ns3/assert.h"
#include "ns3/packet.h"
#include "ns3/uinteger.h"

#include "edca-tag.h"

namespace ns3 {
TypeId
EdcaTag::GetTypeId (void){
	static TypeId tid = TypeId ("ns3::EdcaTag")
		.SetParent<Tag>()
		.AddConstructor<EdcaTag>()
		/*.AddAttribute("EdcaParam", "",
				UintegerValue(0),
				MakeUintegerAccessor (&EdcaTag::Get, &EdcaTag::Set),
				MakeUintegerChecker<uint8_t> (0, 64))
				*/
		;
	return tid;
}
TypeId
EdcaTag::GetInstanceTypeId(void) const
{
	return GetTypeId();
}

EdcaTag::EdcaTag (void)
{
//		m_edca[i]=0;
	m_indx=0;
	m_edca=0;
}

uint32_t
EdcaTag::GetSerializedSize(void) const{
	return sizeof (uint32_t)*2;
}

void
EdcaTag::Serialize (TagBuffer i ) const
{
		i.WriteU32(m_indx);
		i.WriteU32(m_edca);
}
void
EdcaTag::Deserialize (TagBuffer i){
	m_indx = i.ReadU32();
		m_edca=i.ReadU32();
}
void
EdcaTag::Print (std::ostream &os ) const{
	os << "Contention window = " << m_edca;
}

void
EdcaTag::Set(uint8_t indx, uint8_t i){
	m_indx = indx;
	m_edca = m_edca << 8 | i;
}
uint32_t
EdcaTag::Get (uint8_t indx) const{
	if (indx == m_indx)
		return m_edca;
	else return 0;
}

}
