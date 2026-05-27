#ifndef MULTI_LINK_AP_WIFI_MAC_H
#define MULTI_LINK_AP_WIFI_MAC_H


#include "mac-low.h"
#include "edca-txop-n.h"
#include "qos-utils.h"
#include "ns3/wifi-mac.h"
#include "ap-wifi-mac.h"
#include "sta-wifi-mac.h"
#include "dca-txop.h"
#include "dcf-manager.h"
#include "yans-wifi-phy.h"

#include "multi-link-table.h"
#include "mgt-headers.h"
#include "multi-link-controller.h"
namespace ns3 {

class Dcf;
class MacLow;
class MacRxMiddle;
class MacTxMiddle;
class DcfManager;
class WifiMacQueue;
/*
struct MLDInfo{
	//Item ();
	bool m_link[MAX_LINK];
	Mac48Address Maddress;
	Mac48Address low [MAX_LINK];
};*/


class MultiLinkApWifiMac: public ApWifiMac{
	public:
		static TypeId GetTypeId (void);
		MultiLinkApWifiMac();
		virtual ~MultiLinkApWifiMac();
		void SetAddress (Mac48Address address); // set mac address for all mac low
		//void SetNumMLD(uint8_t num);
		
		const Mac48Address * GetLinkInfo() const;	

/**
 * before call Ap(Sta)WifiMac::Recieve, we set the mac low
 */
		void ForwardUp (Ptr<Packet> packet, Mac48Address from, Mac48Address to);
		void Receive (Ptr<Packet> packet, const WifiMacHeader * hdr);
		void Enqueue (Ptr<const Packet> packet, Mac48Address to, Mac48Address from);			

		void TxOk (const WifiMacHeader &hdr);
		void TxFailed (const WifiMacHeader &hdr);

		void SetWifiPhy (Ptr<WifiPhy> phy);
		void ForwardDown (Ptr<const Packet> packet, Mac48Address from, Mac48Address to);
		void ForwardDown (Ptr<const Packet> packet, Mac48Address from, Mac48Address to, uint8_t tid);
		
		void SendMultiLinkAssocResp (Mac48Address to, bool success);
		
		void SetOtherLinks (Mac48Address from, Ptr<WifiPhy> remote_phy, Ptr<WifiRemoteStationManager> remote_stationManager);

		virtual void SendOneBeacon(uint8_t indx); //IoTJ

	private:
		//struct MLDInfo;
		Ptr<MacLow> dummy_low;
		Ptr<DcaTxop> dummy_dca;
		Ptr<WifiPhy> dummy_phy;
		bool m_link[MAX_LINK];
		typedef std::map<Mac48Address, std::pair< uint8_t, bool> > MacAddrT;
		// typedef std::list<struct MLDInfo> DeviceTable;
		MacAddrT m_table;

		double m_wei; //IoTJ
	/*	
		struct MLDInfo{
			//Item ();
			bool m_link[MAX_LINK];
			Mac48Address low [MAX_LINK];
		};
*/	
		Ptr<MultiLinkTable> m_infoTable;
};

} // namespace ns3

#endif
