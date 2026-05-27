#include "multi-link-mac-tx-middle.h"
#include "ns3/nstime.h"
#include "ns3/simulator.h"

namespace ns3{

MultiLinkMacTxMiddle::~MultiLinkMacTxMiddle(){
}
uint16_t
MultiLinkMacTxMiddle::GetNextSequenceNumberfor (const WifiMacHeader *hdr)
{
  uint16_t retval;
  if (hdr->IsQosData ()
      && !hdr->GetAddr1 ().IsGroup ())
    {
      uint8_t tid = hdr->GetQosTid ();
      NS_ASSERT (tid < 16);
			Mac48Address upperAddr = m_infoTable->LowToHigh(hdr->GetAddr1());
      std::map<Mac48Address, uint16_t*>::iterator it = m_qosSequences.find (upperAddr);
      if (it != m_qosSequences.end ())
        {
          retval = it->second[tid];
          it->second[tid]++;
          it->second[tid] %= 4096;
        }
      else
        {
          retval = 0;
          std::pair <Mac48Address,uint16_t*> newSeq (upperAddr, new uint16_t[16]);
          std::pair <std::map<Mac48Address,uint16_t*>::iterator,bool> newIns = m_qosSequences.insert (newSeq);
          NS_ASSERT (newIns.second == true);
          for (uint8_t i = 0; i < 16; i++)
            {
              newIns.first->second[i] = 0;
            }
          newIns.first->second[tid]++;
        }
    }
  else
    {
      retval = m_sequence;
      m_sequence++;
      m_sequence %= 4096;
    }
  return retval;
}

uint16_t
MultiLinkMacTxMiddle::GetNextSeqNumberByTidAndAddress (uint8_t tid, Mac48Address addr) const
{
  NS_ASSERT (tid < 16);
  uint16_t seq = 0;

	Mac48Address upperAddr = m_infoTable->LowToHigh(addr);
  std::map <Mac48Address,uint16_t*>::const_iterator it = m_qosSequences.find (upperAddr);
  if (it != m_qosSequences.end ())
    {
      return it->second[tid];
    }
  return seq;
}
}
