#include "multi-link-controller.h"
#include "multi-link-mac-low.h"
#include "dcf-manager.h"

#include "ns3/assert.h"
#include "ns3/log.h"
#include "ns3/string.h"
#include "ns3/pointer.h"
#include "ns3/double.h"
#include "wifi-channel.h"
#include "wifi-mac-trailer.h"


#include "multi-link-table.h"
#include "multi-link-wifi-mac-queue.h"
#include "multi-link-ap-wifi-mac.h"

#include "wifi-mac-queue.h"

#include "mac-rx-middle.h"
#include "multi-link-mac-tx-middle.h"
NS_LOG_COMPONENT_DEFINE ("MultiLinkApWifiMac");

namespace ns3 {
NS_OBJECT_ENSURE_REGISTERED (MultiLinkApWifiMac);

TypeId
	MultiLinkApWifiMac::GetTypeId (void){
		static TypeId tid = TypeId ("ns3::MultiLinkApWifiMac")
			.SetParent<ApWifiMac> ()
			.AddConstructor<MultiLinkApWifiMac> ()
			.AddAttribute("Weight", "Weight for Sceheme",									DoubleValue(0),
									MakeDoubleAccessor (&MultiLinkApWifiMac::m_wei),
									MakeDoubleChecker<double>()); 
		return tid;
	}

MultiLinkApWifiMac::MultiLinkApWifiMac()
	: ApWifiMac(true)
{
	NS_LOG_FUNCTION(this);
	dummy_low = m_low;
	dummy_dca = m_dca;
	m_infoTable = CreateObject<MultiLinkTable>();

	for (uint8_t i = 0 ; i < MAX_LINK ; i++){
		dummy_dca->GetDca(i)->GetQueue()->GetObject<MultiLinkWifiMacQueue>()->SetMLDTable(m_infoTable);
		dummy_dca->GetDca(i)->GetQueue()->GetObject<MultiLinkWifiMacQueue>()->m_low = dummy_low->GetMLow(i);
	}
	for (uint8_t i = 0 ; i < 4 ; i++){
		dummy_edca[i]->GetObject<MultiLinkEdcaTxopN>()->SetMLDTable(m_infoTable);
	}
	dummy_dca->GetObject<MultiLinkDcaTxop>()->SetMLDTable(m_infoTable);

	for (EdcaQueues::iterator it = m_edca.begin(); it != m_edca.end(); ++it){
		for (uint8_t j = 0 ; j <MAX_LINK ; j++){
			it->second->GetEdca(j)->GetQueue()->GetObject<MultiLinkWifiMacQueue>()->SetMLDTable(m_infoTable);
			it->second->GetEdca(j)->GetQueue()->GetObject<MultiLinkWifiMacQueue>()
				->m_low = dummy_low->GetMLow(j);
		}
	}
}
MultiLinkApWifiMac::~MultiLinkApWifiMac()
{
}

void
MultiLinkApWifiMac::SetAddress (Mac48Address address){

	Mac48Address new_addr;
	ApWifiMac::SetAddress(address);
	for (int i = 0; i < m_mld_num; i++){ 
		new_addr = Mac48Address::Allocate();
		m_low->GetMLow(i)->SetAddress(new_addr);
		m_low->GetMLow(i)->SetBssid(new_addr);
		m_table.insert(std::make_pair(new_addr, std::make_pair(i,1)));
	}
	m_infoTable->is_AP = true;
	m_infoTable->m_addr[MAX_LINK] = address;
}

void
MultiLinkApWifiMac::ForwardUp (Ptr<Packet> packet, Mac48Address from, Mac48Address to){

	m_low = dummy_low;
	m_dca = dummy_dca;
	m_phy = dummy_phy;
	to = m_low->GetAddress();
	uint8_t j=0;
	for (EdcaQueues::iterator i = m_edca.begin (); i != m_edca.end(); ++i){
		i->second = dummy_edca[j];
		j++;
	}

	bool enable = m_table.find(from)->second.second;

	if (enable){
		from = m_infoTable->LowToHigh (from);
		to = m_infoTable->LowToHigh (to);
	}
	//forwardup:
	RegularWifiMac::ForwardUp(packet, from, dummy_low->GetAddress());

}
void
MultiLinkApWifiMac::SendMultiLinkAssocResp(Mac48Address to, bool success){
	NS_LOG_FUNCTION (this << to);
	WifiMacHeader hdr;
	hdr.SetMultiLinkAssocResp();
	hdr.SetAddr1 (to);
	hdr.SetAddr2 (GetAddress ());
	hdr.SetAddr3 (GetBssid ());
	hdr.SetDsNotFrom ();
	hdr.SetDsNotTo ();
	Ptr<Packet> packet = Create<Packet> ();
	MgtMultiLinkAssocResponseHeader assoc;
	StatusCode code;

	if (success){
		code.SetSuccess ();
	}else{
		code.SetFailure ();
	}
	assoc.SetSupportedRates (GetSupportedRates ());
	assoc.SetStatusCode (code);
	assoc.SetBssColor (GetBssColor());
	if (m_htSupported){
		assoc.SetHtCapabilities (GetHtCapabilities());
		hdr.SetNoOrder();
	}
	packet->AddHeader (assoc);
	m_dca->Queue (packet, hdr);
}

void
MultiLinkApWifiMac::Receive(Ptr<Packet> packet, const WifiMacHeader * hdr){
	NS_LOG_FUNCTION(this);
	/* Notice!!
	 * Here, we didn't consider broadcast packet
	 * because AP wifi mac doesn't receive broadcast.
	 * Thus, we select mac by using the destinaiton address.
	 * So, if it is needed to controll broadcast packet in high layer,
	 * you need additional process.
	 */ 
	WifiMacHeader mod_hdr (*hdr);
	
	NS_ASSERT(m_low == dummy_low);

	MacAddrT::iterator mapping = m_table.find(hdr->GetAddr1());
	std::pair<uint8_t, bool> dev = mapping->second;	
	if (mapping == m_table.end()){
		ApWifiMac::Receive(packet, hdr);
	}
	uint8_t indx = dev.first;

	/* 	 * Set other links parameter
	 */ 

	m_low = dummy_low->GetMLow(indx);	
	if (hdr->GetAddr1 () == GetAddress())
	{
		if (hdr->IsAssocReq ())
		{
			Ptr<YansWifiPhy> testPhy = dummy_phy->GetPhy(indx)->GetObject<YansWifiPhy>();
			Ptr<YansWifiChannel> testChannel = testPhy->GetChannel()->GetObject<YansWifiChannel>();	
			for (uint32_t k = 0 ; k < testChannel->GetNDevices() ; k++){
				Ptr<WifiNetDevice> testWifiNetDevice = testChannel->GetDevice(k)->GetObject<WifiNetDevice>();
				if(testChannel->GetMac(k)->GetObject<MacLow>()->GetAddress() == hdr->GetAddr2()) {
					if (testWifiNetDevice->GetMLDEnable()){
						Ptr<MultiLinkStaWifiMac> RemoteWifiMac = testWifiNetDevice->GetMac()
							->GetObject<MultiLinkStaWifiMac>();
						for (uint8_t j = 0 ; j < RemoteWifiMac->GetNumMLD() ; j ++){
							Ptr<YansWifiPhy> RemotePhy = RemoteWifiMac->GetWifiPhy()->GetPhy(j)->GetObject<YansWifiPhy>();
							if(RemoteWifiMac->GetMacLow()->GetMLow(j)->GetAddress() == hdr->GetAddr2())continue;
							uint8_t link_id = RemotePhy ->GetLinkIndx();
							uint8_t jj;
							for (jj = 0 ; jj < m_mld_num; jj++){
								if(dummy_phy->GetPhy(jj)->GetObject<YansWifiPhy>()->GetLinkIndx() == link_id)break;
							}if (jj == m_mld_num) NS_ASSERT(false); 
							m_low = dummy_low->GetMLow(jj);	
							m_dca = dummy_dca->GetDca(jj);
							m_phy = dummy_phy->GetPhy(jj);
							m_stationManager = m_low->GetWifiRemoteStationManager();

							SetOtherLinks (RemoteWifiMac->GetMacLow()->GetMLow(j)->GetAddress(), RemotePhy,
									RemoteWifiMac->GetMacLow()->GetMLow(j)->GetWifiRemoteStationManager());											
						}				
					}	
					break;
				}
			}						
		}
	}

	m_low = dummy_low->GetMLow(indx);	
	m_dca = dummy_dca->GetDca(indx);
	m_phy = dummy_phy->GetPhy(indx);
	m_stationManager = m_low->GetWifiRemoteStationManager();

	uint8_t j = 0;
	for (EdcaQueues::iterator i = m_edca.begin (); i != m_edca.end(); ++i){
		i->second = dummy_edca[j] -> GetEdca(indx);
		NS_LOG_DEBUG (dummy_edca[j]->GetEdca(0) << dummy_edca[j]->GetEdca(1));
		j++;
	}
	NS_LOG_DEBUG(this<<mod_hdr);

	ApWifiMac::Receive(packet, hdr);

	m_low = dummy_low;
	m_dca = dummy_dca;
	m_phy = dummy_phy;
	j=0;
	for (EdcaQueues::iterator i = m_edca.begin (); i != m_edca.end(); ++i){
		i->second = dummy_edca[j];
		j++;
	}
}

	void
MultiLinkApWifiMac::ForwardDown (Ptr<const Packet> packet, Mac48Address from,
		Mac48Address to)
{
	NS_LOG_FUNCTION (this << packet << from << to);
	uint8_t tid = 0;

	if (m_qosSupported){
		tid = QosUtilsGetTidForPacket (packet);
		if (tid >= 7){
			tid = 0 ;
		}
	}
	MultiLinkApWifiMac::ForwardDown (packet, from, to, tid);
}

void
MultiLinkApWifiMac::ForwardDown (Ptr<const Packet> packet, Mac48Address from,
		Mac48Address to, uint8_t tid) {
	NS_LOG_FUNCTION (this << packet << from << to << static_cast<uint32_t> (tid));

		

	WifiMacHeader hdr;
	if (m_qosSupported)
	{
		hdr.SetType (WIFI_MAC_QOSDATA);
		hdr.SetQosAckPolicy (WifiMacHeader::NORMAL_ACK);
		hdr.SetQosNoEosp ();
		hdr.SetQosNoAmsdu ();
		// Transmission of multiple frames in the same TXOP is not
		// supported for now
		hdr.SetQosTxopLimit (0);
		// Fill in the QoS control field in the MAC header
		hdr.SetQosTid (tid);
	}
	else
	{
		hdr.SetTypeData ();
	}

	if (m_htSupported)
		hdr.SetNoOrder();

	hdr.SetAddr1 (to);
	hdr.SetAddr2 (GetAddress ());
	hdr.SetAddr3 (from);
	hdr.SetDsFrom ();
	hdr.SetDsNotTo ();

uint8_t j = 0;
			for (EdcaQueues::iterator i = m_edca.begin (); i != m_edca.end(); ++i){
				i->second = dummy_edca[j];
				j++;
			}
	if (m_qosSupported)
	{
		// Sanity check that the TID is valid
		NS_ASSERT (tid < 8);
		m_edca[QosUtilsMapTidToAc (tid)]->Queue (packet, hdr);
	}
	else
	{
		m_dca->Queue (packet, hdr );
	}

}

void
MultiLinkApWifiMac::Enqueue (Ptr<const Packet> packet, Mac48Address to, Mac48Address from){

	NS_LOG_FUNCTION ("Enqueue "<<to <<from);
	NS_ASSERT(m_low == dummy_low);
	std::pair<uint8_t, bool> dev = m_table.find(to)->second;	
	uint8_t indx = dev.first;
	NS_LOG_DEBUG(dev.second);

	if (to == Mac48Address::GetBroadcast()){
		uint8_t thr = m_mld_num;
		indx = 0;
		while ( indx < thr){	
			m_low = dummy_low->GetMLow(indx);	
			m_dca = dummy_dca->GetDca(indx);
			m_phy = dummy_phy->GetPhy(indx);
			from = m_low->GetAddress();
			m_stationManager = m_low->GetWifiRemoteStationManager();
			uint8_t j = 0;
			for (EdcaQueues::iterator i = m_edca.begin (); i != m_edca.end(); ++i){
				i->second = dummy_edca[j] -> GetEdca(indx);
				j++;
			}
			ApWifiMac::Enqueue(packet, to, m_low->GetAddress());
			indx++;
		}
	}else if(dev.second){
		NS_LOG_FUNCTION (this << packet << to <<from << m_stationManager->IsAssociated(to));		
		m_stationManager = dummy_low->GetMLow(0)->GetWifiRemoteStationManager();
		if (m_stationManager->IsAssociated(to)){	
			/*
			 * to/from will be changed at low layer when they transmit
			 */
		/*	uint8_t indx = 1;
			m_low = dummy_low->GetMLow(indx);	
			m_dca = dummy_dca->GetDca(indx);
			m_phy = dummy_phy->GetPhy(indx);
			m_stationManager = m_low->GetWifiRemoteStationManager();
			uint8_t j = 0;
			for (EdcaQueues::iterator i = m_edca.begin (); i != m_edca.end(); ++i){
				i->second = dummy_edca[j] -> GetEdca(indx);
				j++;
			}
			ApWifiMac::Enqueue(packet, to , m_low->GetAddress());
		*/

			MultiLinkApWifiMac::ForwardDown (packet, from, to);	
		}else{
			NS_ASSERT(false);
		}
	}else{
		m_low = dummy_low->GetMLow(indx);	
		m_dca = dummy_dca->GetDca(indx);
		m_phy = dummy_phy->GetPhy(indx);
		m_stationManager = m_low->GetWifiRemoteStationManager();
		if (m_stationManager->IsAssociated(to)){
			from = m_low->GetAddress();
			uint8_t j = 0;
			for (EdcaQueues::iterator i = m_edca.begin (); i != m_edca.end(); ++i){
				i->second = dummy_edca[j] -> GetEdca(indx);
				j++;
			}
			ApWifiMac::Enqueue(packet, to , m_low->GetAddress());
		}
	}
	uint8_t j = 0;
	for (EdcaQueues::iterator i = m_edca.begin (); i != m_edca.end(); ++i){
		i->second = dummy_edca[j];
		j++;
	}
	m_low = dummy_low;
	m_dca = dummy_dca;
	m_phy = dummy_phy;
}

/* 
 * For Multi Link set
 * After Receive Association resquest, set the rate, and etc., for other links
 */ 
void
MultiLinkApWifiMac::SetOtherLinks (Mac48Address from, Ptr<WifiPhy> remote_phy, Ptr<WifiRemoteStationManager> remote_stationManager) {

	NS_LOG_FUNCTION(this);
	/***** Set Rmote Phy rates ******/
	SupportedRates rates;
	if (m_htSupported){
		for (uint32_t i = 0 ; i < remote_phy->GetNBssMembershipSelectors(); i++){
			rates.SetBasicRate(remote_phy->GetBssMembershipSelector(i));
		}
	}	
	for (uint32_t i = 0 ; i < remote_phy->GetNModes (); i++){
		WifiMode mode = remote_phy->GetMode(i);
		rates.AddSupportedRate (mode.GetDataRate ());
	}
 /*****************************/
	bool problem = false;
	for (uint32_t i = 0 ; i < m_stationManager->GetNBasicModes (); i++){
		WifiMode mode = m_stationManager->GetBasicMode (i);	
		if (!rates.IsSupportedRate (mode.GetDataRate ()))
		{
			NS_LOG_UNCOND("CHECK -1 ");
			problem = true;
			break;
		}
	}
	HtCapabilities htcapabilities;
	if (m_htSupported){
		htcapabilities.SetHtSupported(1);
		htcapabilities.SetLdpc (remote_phy->GetLdpc());
		htcapabilities.SetShortGuardInterval20 (remote_phy->GetGuardInterval());
		htcapabilities.SetGreenfield (remote_phy->GetGreenfield());
		

		for (uint8_t i = 0 ; i < remote_phy->GetNMcs() ; i++){
			htcapabilities.SetRxMcsBitmask(remote_phy->GetMcs(i));
		}	
		htcapabilities.SetNRxAntenna(remote_phy->GetNumberOfReceiveAntennas());
		htcapabilities.SetOperationalBandwidth (remote_phy->GetOperationalBandwidth());

		for (uint32_t i = 0 ; i < m_stationManager->GetNBasicMcs (); i++){
			uint8_t mcs = m_stationManager->GetBasicMcs (i);
			if (!htcapabilities.IsSupportedMcs (mcs)){
			NS_LOG_UNCOND("CHECK -2 ");
				problem = true;
				break;
			}
		}
		if (problem) {NS_LOG_UNCOND("Problem" );return;}
		else{
			for (uint32_t j = 0; j < m_phy->GetNModes (); j++){
				WifiMode mode = m_phy->GetMode(j);
				if (rates.IsSupportedRate (mode.GetDataRate ())){
					m_stationManager->AddSupportedMode (from, mode);
				}
			}
			if (m_htSupported){
				m_stationManager->AddStationHtCapabilities (from, htcapabilities);				
				for (uint32_t j = 0 ; j < m_phy->GetNMcs (); j++){
					uint8_t mcs = m_phy->GetMcs (j);
					if (htcapabilities.IsSupportedMcs (mcs)){
						m_stationManager->AddSupportedMcs (from, mcs);
					}
				}
			}
			m_stationManager->RecordWaitAssocTxOk (from);
		}
	}
}
/*
 * TxOk & Txfailed
 & TxOk: performa original ApWifiMac::TxOk + new operation to mld
 */
void
MultiLinkApWifiMac::TxOk (const WifiMacHeader & hdr){

	NS_LOG_FUNCTION (this << hdr.GetAddr2());
	RegularWifiMac::TxOk (hdr);

	uint8_t indx = m_table.find(hdr.GetAddr2())->second.first;
	NS_ASSERT(m_low == dummy_low);
	m_low = dummy_low->GetMLow(indx);
	m_stationManager = m_low->GetWifiRemoteStationManager();

	if (hdr.IsAssocResp ()
			&& m_stationManager->IsWaitAssocTxOk (hdr.GetAddr1()))
	{
		NS_LOG_DEBUG ("associated with sta =" << hdr.GetAddr1() << " with " << static_cast<int>(indx) << "-th mac");

		/**
		 *	Record information of STA for multi-link
		 * 	
		 */	 
		Ptr<YansWifiPhy> testPhy = dummy_phy->GetPhy(indx)->GetObject<YansWifiPhy>();
		Ptr<YansWifiChannel> testChannel = testPhy->GetChannel()->GetObject<YansWifiChannel>();	
		for (uint32_t k = 0 ; k < testChannel->GetNDevices() ; k++){
			Ptr<WifiNetDevice> testWifiNetDevice = testChannel->GetDevice(k)->GetObject<WifiNetDevice>();
			if(testChannel->GetMac(k)->GetObject<MacLow>()->GetAddress() == hdr.GetAddr1()) {
				if (testWifiNetDevice->GetMLDEnable()){
					Ptr<MultiLinkStaWifiMac> RemoteWifiMac = testWifiNetDevice->GetMac()
						->GetObject<MultiLinkStaWifiMac>();
					m_infoTable->ElementInsert(RemoteWifiMac->GetLinkInfo());	
					for (uint8_t j = 0 ; j < RemoteWifiMac->GetNumMLD() ; j ++){
							Ptr<YansWifiPhy> RemotePhy = RemoteWifiMac->GetWifiPhy()->GetPhy(j)->GetObject<YansWifiPhy>();
							uint8_t link_id = RemotePhy ->GetLinkIndx();
							uint8_t jj;
							for (jj = 0 ; jj < m_mld_num; jj++){
								if(dummy_phy->GetPhy(jj)->GetObject<YansWifiPhy>()->GetLinkIndx() == link_id)break;
							}if (jj == m_mld_num) NS_ASSERT(false); 
							dummy_low->GetMLow(jj)->GetWifiRemoteStationManager()->RecordGotAssocTxOk(
									RemoteWifiMac->GetMacLow()->GetMLow(j)->GetAddress());	
							dummy_low->GetMLow(jj)->GetWifiRemoteStationManager()->RecordGotAssocTxOk(
									m_infoTable->LowToHigh(hdr.GetAddr1()));
									//RemoteWifiMac->GetMacLow()->GetMLow(j)->GetAddress());
							m_table.insert(std::make_pair(RemoteWifiMac->GetMacLow()->GetMLow(j)->GetAddress(), std::make_pair(jj,1)) );

						}	
					NS_LOG_DEBUG(m_infoTable->LowToHigh(hdr.GetAddr1()));
					m_table.insert(std::make_pair(m_infoTable->LowToHigh(hdr.GetAddr1()), std::make_pair(0,1) ));

					break;
				}else{
					Mac48Address testAddress[MAX_LINK+1]; 								
					testAddress[testChannel->GetPhy(k)->GetObject<YansWifiPhy>()->GetLinkIndx()] = hdr.GetAddr1();	
					testAddress[MAX_LINK] = hdr.GetAddr1();	
					m_infoTable->ElementInsert(&testAddress[0]);
					m_stationManager->RecordGotAssocTxOk (hdr.GetAddr1());
					m_table.insert(std::make_pair(hdr.GetAddr1(), std::make_pair(indx,0) ) );
					break;
				}
			}
		}
	}
	m_low = dummy_low;
}

const Mac48Address *
MultiLinkApWifiMac::GetLinkInfo() const{
	return m_infoTable->GetInfo();
}

void
MultiLinkApWifiMac::TxFailed (const WifiMacHeader & hdr){

	NS_LOG_FUNCTION (this);
	RegularWifiMac::TxFailed(hdr);

	uint8_t indx = m_table.find(hdr.GetAddr2())->second.first;
	NS_ASSERT(m_low == dummy_low);
	m_low = dummy_low->GetMLow(indx);
	m_stationManager = m_low->GetWifiRemoteStationManager();

	if (hdr.IsAssocResp()
			&& m_stationManager->IsWaitAssocTxOk (hdr.GetAddr1()))
	{
		NS_LOG_DEBUG ("assoc failed with sta=" <<hdr.GetAddr1());
		m_stationManager->RecordGotAssocTxFailed (hdr.GetAddr1());
	}
	m_low = dummy_low;
}

void
MultiLinkApWifiMac::SetWifiPhy (Ptr<WifiPhy> phy){
	dummy_phy = phy;
	for (uint8_t i = 0 ; i < m_mld_num ; i ++){
		m_link[phy->GetObject<YansWifiPhy>()->GetLinkIndx()] = 1;	

		m_infoTable->m_addr[phy->GetPhy(i)->GetObject<YansWifiPhy>()->GetLinkIndx()] =m_low->GetMLow(i)->GetAddress(); 
		((MultiLinkDcfManager *)(m_dcfManager))->SetWeightedSum(m_wei);
	}
	phy->GetObject<MultiLinkWifiPhy>()->SetInfoTable(m_infoTable);	
	RegularWifiMac::SetWifiPhy(phy);
}

void
MultiLinkApWifiMac::SendOneBeacon(uint8_t indx){

	uint8_t j = 0 ;
	for (uint8_t k = 0 ; k < 2; k++){
		if (k==indx)continue;
		for (EdcaQueues::iterator i = m_edca.begin (); i != m_edca.end(); ++i){
			i->second = dummy_edca[j] -> GetEdca(k);
			Time temp2 = m_edca[QosUtilsMapTidToAc(0)]->GetIdleTime();
			for (int kk =1 ; kk<3 ; kk++){
				Time temp = m_edca[QosUtilsMapTidToAc(0)]->GetIdleTimeForMLD(k);
				 m_w[kk] = (((double)temp.GetMicroSeconds())/temp2.GetMicroSeconds()*16) - 
							ceil(((double)temp.GetMicroSeconds())/temp2.GetMicroSeconds()*16);
			}
			j++;
		}
	}

	j=0;
	for (EdcaQueues::iterator i = m_edca.begin (); i != m_edca.end(); ++i){
		i->second = dummy_edca[j] -> GetEdca(indx);
			
		j++;
	}
	m_phy = dummy_phy->GetPhy(indx);



	ApWifiMac::SendOneBeacon (indx);

	j = 0;
	for (EdcaQueues::iterator i = m_edca.begin (); i != m_edca.end(); ++i){
		i->second = dummy_edca[j];
		j++;
	}
	m_phy=dummy_phy;

}

} // namespace ns3
