#ifndef JYP_TAG_H
#define JYP_TAG_H

#include "ns3/boolean.h"
#include <ostream>


namespace ns3 {

class JypTag: public Tag
{
public:
	JypTag();
	static TypeId GetTypeId (void);
	virtual TypeId GetInstanceTypeId(void) const;

	virtual uint32_t GetSerializedSize(void) const;
	virtual void Serialize (TagBuffer i) const;
	virtual void Deserialize (TagBuffer i );
	virtual void Print (std::ostream &os) const;

	void Set(bool last);
	bool Get(void) const;
private:
	bool m_last;
};

}


#endif
