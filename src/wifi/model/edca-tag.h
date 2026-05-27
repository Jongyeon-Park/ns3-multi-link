#ifndef EDCA_TAG_H
#define EDCA_TAG_H

#include <stdint.h>
#include <ostream>

namespace ns3 {

	class EdcaTag :public Tag 
	{
		public:
			EdcaTag (); 
			static TypeId GetTypeId (void);
			virtual TypeId GetInstanceTypeId (void) const;

			virtual uint32_t GetSerializedSize (void) const;
			virtual void Serialize (TagBuffer i) const;
			virtual void Deserialize (TagBuffer i); 
			virtual void Print (std::ostream &os) const;

			void Set (uint8_t indx, uint8_t i);
			uint32_t Get (uint8_t i ) const;
		private:
			uint32_t m_indx;
			uint32_t m_edca;


	};
}

#endif


