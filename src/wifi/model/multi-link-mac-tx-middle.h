#ifndef MULTI_LINK_TX_MAC_TX_MIDDLE_H
#define MULTI_LINK_TX_MAC_TX_MIDDLE_H

#include "mac-tx-middle.h"
#include "multi-link-table.h"
namespace ns3 {

class MultiLinkMacTxMiddle :public MacTxMiddle{

	public:
		virtual ~MultiLinkMacTxMiddle();
		virtual uint16_t GetNextSequenceNumberfor (const WifiMacHeader *hdr);
		virtual uint16_t GetNextSeqNumberByTidAndAddress (uint8_t tid, Mac48Address addr) const;
		Ptr<MultiLinkTable> m_infoTable;
};
}


#endif



