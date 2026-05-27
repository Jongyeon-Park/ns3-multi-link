#ifndef MULTI_LINK_MAC_LOW_H
#define MULTI_LINK_MAC_LOW_H

#include "mac-low.h"
#include "edca-txop-n.h"
#include "qos-utils.h"
#include "ns3/wifi-mac.h"
#include "minstrel-wifi-manager.h"
#include "multi-link-controller.h"
/*
#ifndef MLD_LOG
#define MLD_LOG(ARGS) NS_LOG_UNCOND("FILENAME:"<<__FILE__\
		<<", FUNCNAME:"<<__FUNCTION__<<", "<<ARGS)
#define MLD_LOG(ARGS) NS_LOG_FUNCTION(ARGS)
#endif
*/


namespace ns3 {


class Dcf;
class MacLow;
class MacRxMiddle;
class DcfManager;

/**
* Dummy class to contorl the Multi link
**/
class MultiLinkMacLow : public MacLow{
	public:
		MultiLinkMacLow();
		MultiLinkMacLow(Ptr<MultiLinkMacLow> * (low));
		~MultiLinkMacLow();
		void SetRxCallback (Callback<void, Ptr<Packet>, const WifiMacHeader * > callback);
	
		//void DoDispose (void);
		void SetWifiRemoteStationManager (Ptr<WifiRemoteStationManager> manager);
		Ptr<WifiRemoteStationManager> SetWifiRemoteStationManager (std::string className, Ptr<WifiRemoteStationManager> manager);

		void SetMpduAggregator (Ptr<MpduAggregator> aggr, AcIndex ac);

		void SetEdcas(EdcaQueues edcas);
		void SetPhy (Ptr<WifiPhy> phy);
		void SetCtsToSelfSupported (bool enable);
		void SetSlotTime (Time slotTime);
		void SetSifs (Time sifs);
		void SetRifs (Time rifs);
		void SetPifs (Time pifs);
		Ptr<MacLow> GetMLow (uint8_t indx)const;
		void SetNumMLD(uint8_t num);
		void SetAckTimeout (Time ackTimeout);
		void SetBasicBlockAckTimeout (Time blockAckTimeout);
		void SetCompressedBlockAckTimeout (Time blockAckTimeout);
		void SetCtsTimeout (Time ctsTimeout);
		void SetAddress (Mac48Address ad);
		void SetBssid (Mac48Address ad);
		void SetPromisc (void);
		void SetDca (Ptr<DcaTxop> dca);
		void DestroyBlockAckAgreement (Mac48Address originator, uint8_t tid);
		void CreateBlockAckAgreement (const MgtAddBaResponseHeader *respHdr,
				Mac48Address originator, uint16_t startingSeq);
	private:
		Ptr<MacLow> m_low [MAX_LINK];
		void DoDispose(void);
		uint8_t m_mld_num;
		Ptr<DcaTxop> m_dca;
};


}

#endif /* MULTI_LINK_MAC_LOW_H */
