#ifndef MULTI_LINK_CONTROLLER_H
#define MULTI_LINK_CONTROLLER_H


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
#ifndef MAX_LINK
#define MAX_LINK 3
#endif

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

class MgtMultiLinkAssocResponseHeader : public MgtAssocResponseHeader{
};
class MgtMultiLinkAssocRequestHeader : public MgtAssocRequestHeader{
};

class MultiLinkStaWifiMac: public StaWifiMac{
	public:
		static TypeId GetTypeId (void);
		MultiLinkStaWifiMac();
		virtual ~MultiLinkStaWifiMac();
		void SetAddress (Mac48Address address); // set mac address for all mac low
		const Mac48Address * GetLinkInfo() const;	
		void Receive (Ptr<Packet> packet, const WifiMacHeader * hdr);

		void ForwardUp (Ptr<Packet> packet, Mac48Address from, Mac48Address to);
		void Enqueue (Ptr<const Packet> packet, Mac48Address to);

		void SetOtherLinks (Mac48Address from, Ptr<WifiPhy> remote_phy, Ptr<WifiRemoteStationManager> remote_stationManager);
		void SetWifiPhy (Ptr<WifiPhy> phy);
		void SetSTR(bool enable);
		void AssocRequestTimeout (void); 
		void SetBssColor(uint8_t color);

		void SetMsdTimerValue(double val);

		void SetEmlsr (bool b);
		void SetEmlsrRts (bool b);
		void SetEmlsrSwitchingDelay (double t);

		void SetEmlsrProposedFirst(bool b);
		void SetEmlsrProposedSecond(bool b);
	private:
		Ptr<MultiLinkTable> m_infoTable;
		Ptr<MacLow> dummy_low;
		Ptr<DcaTxop> dummy_dca;
		Ptr<WifiPhy> dummy_phy;
		typedef std::map<Mac48Address, std::pair< uint8_t, bool> > MacAddrT;
		MacAddrT m_table;
		bool m_str;

		bool m_comp;
		bool m_resol;
		uint8_t m_highC;
		bool m_eetaOn;
		bool m_contCW;
		bool m_discountSim;
		double m_division1; //IoTJ
		double m_division2;
		uint8_t m_aaa;

//	public:
//		struct MLDInfo GetMLDInfo() const;
//	private:		
//		struct MLDInfo m_MInfo;	
};

class MultiLinkDcfManager: public DcfManager{
	public:
		MultiLinkDcfManager();
		~MultiLinkDcfManager();
		void SetupLowListener(Ptr<MacLow> low);
		DcfManager * GetManager (uint8_t indx);
		void SetNonStr (void);	
	private:
		DcfManager * m_dcfManager[MAX_LINK];
		uint8_t m_mld_num;
	public:
		void SetNumMLD (uint8_t num);
		void SetupPhyListener (Ptr<WifiPhy> phy);
		void SetSlot (Time slotTime);
		void SetSifs (Time sifs);
		void SetEifsNoDifs (Time eifsNoDifs);
		void SetMultiLinkTx(DcfManager * obj, Time duration);
		void SetMultiLinkRx(DcfManager * obj, Time duration);
		void SetMultiLinkRxEnd(DcfManager * obj);
		void SetEarlyTx(DcfManager * obj, Time duration);
		Time GetSTT (DcfManager * obj, DcfLog::TimeLog * TL);
		void SetFlag (bool pScheme, bool resolveSTR,
				uint8_t update_indx, bool eeta,
				bool contCW, bool discountSim, double division1, double division2);
		void SetWeightedSum(double wei);
		void SetMsdTimerValue(double val);
		void DisableLink(uint8_t linkId, Time dur);
	
};

class MultiLinkDcaTxop: public DcaTxop{
	public:
		static TypeId GetTypeId (void);
		MultiLinkDcaTxop(bool beacon=false);
		~MultiLinkDcaTxop();
		void SetNumMLD(uint8_t num) ;
	private:
		Ptr<DcaTxop> m_dca[MAX_LINK];
		void DoDispose(void);
		uint8_t m_mld_num;
		Ptr<MultiLinkTable> m_infoTable;
	public:
		Ptr<DcaTxop> GetDca(uint8_t indx) const;

		void SetMLDTable (Ptr<MultiLinkTable> infoTable);

		void Queue (Ptr<const Packet> packet, const WifiMacHeader &hdr);
		void SetLow (Ptr<MacLow> low);
		void SetManager (DcfManager *manager);
		void SetWifiRemoteStationManager (Ptr<WifiRemoteStationManager> remoteManager);
		void SetTxMiddle (MacTxMiddle *txMiddle);

		void SetTxOkCallback (TxOk callback);
		void SetTxFailedCallback (TxFailed callback);

		void DoInitialize();

		void SetMinCw (uint32_t minCw);
		void SetMaxCw (uint32_t maxCw);
		void SetAifsn (uint32_t aifsn);
		uint32_t GetMinCw (void) const;
		uint32_t GetMaxCw (void) const;
		uint32_t GetAifsn (void) const;
};
class MultiLinkEdcaTxopN: public EdcaTxopN{
	public:
		static TypeId GetTypeId (void);
		MultiLinkEdcaTxopN();
		~MultiLinkEdcaTxopN();
		void SetNumMLD(uint8_t num) ;
	private:
		Ptr<EdcaTxopN> m_edca[MAX_LINK];
		//EdcaQueues m_edcas[MAX_LINK];
		uint8_t m_mld_num;
		Ptr<MultiLinkTable> m_infoTable;
	public:
		Ptr<EdcaTxopN> GetEdca(uint8_t indx) const;

		void SetMLDTable (Ptr<MultiLinkTable> infoTable);

		void Queue (Ptr<const Packet> packet, const WifiMacHeader &hdr);

		void SetAccessCategory (enum AcIndex ac);
		void SetLow (Ptr<MacLow> low);

		void SetManager (DcfManager *manager);
		void SetWifiRemoteStationManager (Ptr<WifiRemoteStationManager> remoteManager);
		void SetTxMiddle (MacTxMiddle *txMiddle);

		void SetTxOkCallback (TxOk callback);
		void SetTxFailedCallback (TxFailed callback);
		//void SetAccessCategory(enum AcIndex ac);
		void SetMaxPpduTime (Time maxPpduTime);
		void CompleteConfig();
		
		void SetImplicitBlockAckRequest (bool implicit);
		void SetBlockAckThreshold (uint8_t threshold);
		void SetBlockAckInactivityTimeout (uint16_t timeout);

		void DoInitialize(void);
		void DoDispose(void);

		void SetMinCw (uint32_t minCw);
		void SetMaxCw (uint32_t maxCw);
		void SetAifsn (uint32_t aifsn);

		void SetTypeOfStation (enum TypeOfStation type);
};

/******************* PHY *******************/
class MultiLinkWifiPhy: public YansWifiPhy{
	public:
		static TypeId GetTypeId (void);
		MultiLinkWifiPhy();
		MultiLinkWifiPhy(Ptr<WifiPhy> phy1, uint8_t num);
		~MultiLinkWifiPhy();
		void SetBssColor(uint8_t color);
		void SetTxPowerEnd(double end);
		void SetTxPowerStart(double start);
		void SetTxGain(double gain);
		void SetRxGain(double gain);
		void SetNumMLD(uint8_t num);
		void SetMacLow(Ptr<MacLow> mlow);
		Ptr<WifiPhy> GetPhy(uint8_t indx) const;
		Ptr<WifiPhy> GetPrimaryPhy() const;
		Ptr<WifiPhy> GetSecondaryPhy() const;
		void NotifyMultiLinkTx (Ptr<YansWifiPhy> p, Time dur);
		void NotifyMultiLinkRx (Ptr<YansWifiPhy> p, Time dur);
		void NotifyMultiLinkOperation (Ptr<YansWifiPhy> p, Time dur, uint8_t indx);
		void SetInfoTable(Ptr<MultiLinkTable> table);

	private:
		Ptr<WifiPhy> m_phy [MAX_LINK];
		uint8_t m_mld_num;

};

/******************** Dev ********************/
class MultiLinkWifiNetDevice: public WifiNetDevice{
	public:
		//MultiLinkWifiDevice();
		//~MultiLinkWifiDevice();
		uint8_t m_mld_indx;
		Ptr<WifiMac> GetMac();
		Ptr<Channel> GetChannel(void);

};

} // namespace ns3

#endif /* MULTI_LINK_CONTROLLER_H */
