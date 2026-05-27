#ifndef ADDR_TAG_H
#define ADDR_TAG_H

#include <stdint.h>
#include <ostream>

namespace ns3 {

class AddrTag :public Tag
{
public:
	AddrTag ();
	static TypeId GetTypeId (void);
	virtual TypeId GetInstanceTypeId (void) const;

	virtual uint32_t GetSerializedSize (void) const;
	virtual void Serialize (TagBuffer i) const;
	virtual void Deserialize (TagBuffer i);
	virtual void Print (std::ostream &os) const;

	void Set (uint8_t addr);
	uint8_t Get (void) const;
private:
	uint8_t m_addr;


};
}

#endif

