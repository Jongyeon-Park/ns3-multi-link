#ifndef STANDARD_TAG_H
#define STANDARD_TAG_H

#include <stdint.h>
#include <ostream>

namespace ns3{

class StandardTag : public Tag
{
	public:
		StandardTag ();
		static TypeId GetTypeId(void);
		virtual TypeId GetInstanceTypeId (void ) const;

		virtual uint32_t GetSerializedSize (void) const;
		virtual void Serialize (TagBuffer i ) const;
		virtual void Deserialize (TagBuffer i);

		void Print (std::ostream &os)const;
		void Set (uint8_t addr);
		uint8_t Get (void )const;
	private:
		uint8_t m_stand;
};
}
#endif
