#include "multi-link-controller.h"
#include "multi-link-mac-low.h"
#include "dcf-manager.h"
#include "multi-link-ap-wifi-mac.h"
#include "ns3/boolean.h"
#include "ns3/integer.h"
#include "ns3/double.h"

#include "ns3/assert.h"
#include "ns3/log.h"
#include "ns3/string.h"
#include "ns3/pointer.h"
#include "ns3/double.h"
#include "wifi-channel.h"
#include "wifi-mac-trailer.h"
#include "ns3/packet.h"
#include "ns3/simulator.h"



#include "multi-link-table.h"
#include "multi-link-wifi-mac-queue.h"
#include "multi-link-mac-tx-middle.h"

#include "wifi-mac-queue.h"
#include "mac-rx-middle.h"

NS_LOG_COMPONENT_DEFINE ("MultiLinkController");

namespace ns3 {
/****************** STA ********************/

NS_OBJECT_ENSURE_REGISTERED (MultiLinkStaWifiMac);
TypeId
MultiLinkStaWifiMac::GetTypeId (void){
	static TypeId tid = TypeId ("ns3::MultiLinkStaWifiMac")
		.SetParent<StaWifiMac> ()
		.AddConstructor<MultiLinkStaWifiMac> ()
		.AddAttribute("non-STR", "Set non-STR",
									BooleanValue (false),
									MakeBooleanAccessor (&MultiLinkStaWifiMac::SetSTR),
									MakeBooleanChecker())
		.AddAttribute("BC_Compensation", "Compensate for lost opportunity by reducing backoff counter",
									BooleanValue(false),
									MakeBooleanAccessor (&MultiLinkStaWifiMac::m_comp),
									MakeBooleanChecker())
		.AddAttribute("resolveSTR", "Wait until other link goes to idle for resoving the STR situation",
									BooleanValue(false),
									MakeBooleanAccessor (&MultiLinkStaWifiMac::m_resol),
									MakeBooleanChecker())
		.AddAttribute("highCapacityLinkIndx", "Select the link which go behind for other link(s)",
									UintegerValue(3),
									MakeUintegerAccessor (&MultiLinkStaWifiMac::m_highC),
									MakeUintegerChecker<uint8_t>())
		.AddAttribute("EnhancedEndTimeAlignment", "",
									UintegerValue(false),
									MakeBooleanAccessor (&MultiLinkStaWifiMac::m_eetaOn),
									MakeBooleanChecker())
		.AddAttribute("ControlCW", "",
									UintegerValue(false),
									MakeBooleanAccessor (&MultiLinkStaWifiMac::m_contCW),
									MakeBooleanChecker())
		.AddAttribute("DiscountAtOnce", "",
									UintegerValue(false),
									MakeBooleanAccessor (&MultiLinkStaWifiMac::m_discountSim),
									MakeBooleanChecker())
		.AddAttribute("Divide1", "Divide Backoff counter (NewBC or default) for compensation",
									DoubleValue(1),
									MakeDoubleAccessor (&MultiLinkStaWifiMac::m_division1),
									MakeDoubleChecker<double>()) // IoTJ
		.AddAttribute("Divide2", "Divide Backoff counter (NewBC or default) for compensation",
									DoubleValue(1),
									MakeDoubleAccessor (&MultiLinkStaWifiMac::m_division2),
									MakeDoubleChecker<double>())
		.AddAttribute("MsdTimer", "Msd timer value (us)",
									DoubleValue(5484),
									MakeDoubleAccessor (&MultiLinkStaWifiMac::SetMsdTimerValue),
									MakeDoubleChecker<double>())
		.AddAttribute("Emlsr", "Set EMLSR",
									BooleanValue (false),
									MakeBooleanAccessor (&MultiLinkStaWifiMac::SetEmlsr),
									MakeBooleanChecker())
		.AddAttribute("EmlsrRts", "Set EMLSR",
									BooleanValue (false),
									MakeBooleanAccessor (&MultiLinkStaWifiMac::SetEmlsrRts),
									MakeBooleanChecker())
		.AddAttribute("EmlsrSwitchingDelay", "Set EMLSR switching delay (us)",
									DoubleValue(0),
									MakeDoubleAccessor (&MultiLinkStaWifiMac::SetEmlsrSwitchingDelay),
									MakeDoubleChecker<double>())
	.AddAttribute("EmlsrPropStart", "Set CTS-to-self",
									BooleanValue (false),
									MakeBooleanAccessor (&MultiLinkStaWifiMac::SetEmlsrProposedFirst),
									MakeBooleanChecker())
	.AddAttribute("EmlsrPropEnd", "Set padding for end",
									BooleanValue (false),
									MakeBooleanAccessor (&MultiLinkStaWifiMac::SetEmlsrProposedSecond),
									MakeBooleanChecker())
		;

	return tid;
}

void
MultiLinkStaWifiMac::SetSTR(bool enable){
	if(enable){
		((MultiLinkDcfManager *)(m_dcfManager))->SetNonStr(); 
		m_str = false;
	}
}

void
MultiLinkStaWifiMac::SetMsdTimerValue(double val){
	((MultiLinkDcfManager *)(m_dcfManager))->SetMsdTimerValue(val); 
}

MultiLinkStaWifiMac::MultiLinkStaWifiMac()
	: StaWifiMac(true), m_str(true), m_comp(false), m_resol(false), m_highC(3), m_eetaOn(false), m_contCW(false)
{
	dummy_low = m_low;
	dummy_dca = m_dca;
	m_infoTable = CreateObject<MultiLinkTable>();

	//((MultiLinkMacRxMiddle *)m_rxMiddle)->m_infoTable = m_infoTable;
	//((MultiLinkMacTxMiddle *)m_txMiddle)->m_infoTable = m_infoTable;
	
	for (uint8_t i = 0 ; i <MAX_LINK ; i++){
		dummy_dca->GetDca(i)->GetQueue()->GetObject<MultiLinkWifiMacQueue>()->SetMLDTable(m_infoTable);
		//IoTJ
		dummy_dca->GetDca(i)->GetQueue()->GetObject<MultiLinkWifiMacQueue>()
			->m_low = dummy_low->GetMLow(i);
	}	
	for (uint8_t i = 0 ; i < 4 ; i ++){
		dummy_edca[i]->GetObject<MultiLinkEdcaTxopN>()->SetMLDTable(m_infoTable);
	}
	dummy_dca->GetObject<MultiLinkDcaTxop>()->SetMLDTable(m_infoTable);

	for (EdcaQueues::iterator it = m_edca.begin(); it != m_edca.end(); ++it){
		for (uint8_t j = 0 ; j < MAX_LINK ; j++){
			it->second->GetEdca(j)->GetQueue()->GetObject<MultiLinkWifiMacQueue>()->SetMLDTable(m_infoTable);
			it->second->GetEdca(j)->GetQueue()->GetObject<MultiLinkWifiMacQueue>()
				->m_low = dummy_low->GetMLow(j);
		}
	}
}
MultiLinkStaWifiMac::~MultiLinkStaWifiMac()
{
}
void
MultiLinkStaWifiMac::SetAddress (Mac48Address address){

	Mac48Address new_addr;
	StaWifiMac::SetAddress(address);
	Haddr = address;
	for (int i = 0; i < m_mld_num; i++){ 
		new_addr = Mac48Address::Allocate();
		m_low->GetMLow(i)->SetAddress(new_addr);
		m_table.insert(std::make_pair(new_addr, std::make_pair(i,1)));
	}
	m_infoTable->is_AP = false;
	m_infoTable->m_addr[MAX_LINK] = address;

	/*
	uint8_t buf[6];
	Haddr.CopyTo (buf);
	if (buf[5] %2 ==0){
		((MultiLinkDcfManager *)(m_dcfManager))->SetMsdTimerValue(540000, 0); 

	}else{

		((MultiLinkDcfManager *)(m_dcfManager))->SetMsdTimerValue(540000, 1); 
	}*/

}

const Mac48Address *
MultiLinkStaWifiMac::GetLinkInfo () const{
	return m_infoTable->GetInfo(); 
}
/*
void
MultiLinkStaWifiMac::SetState (MacState vlaue){

m_state = value;
}

void
MultiLinkStaWifiMac::SendMultiLinkAssocReq(){

}*/

void
MultiLinkStaWifiMac::ForwardUp (Ptr<Packet> packet, Mac48Address from, Mac48Address to){
	m_low = dummy_low;
	m_dca = dummy_dca;
	m_phy = dummy_phy;
	to = m_low->GetAddress();

	bool enable = m_table.find(from)->second.second;
	

	if (enable){
		from = m_infoTable->LowToHigh (from);
		to = m_infoTable->LowToHigh (to);
	}
	NS_LOG_DEBUG("From MLD? "<<enable);
	NS_LOG_DEBUG(from<<to);
	RegularWifiMac::ForwardUp (packet, from, to);
}

void
MultiLinkStaWifiMac::SetOtherLinks (Mac48Address from, Ptr<WifiPhy> remote_phy, Ptr<WifiRemoteStationManager> remote_stationManager){
	NS_LOG_FUNCTION(this);
	SupportedRates rates;
	if (m_htSupported){
		for (uint32_t i = 0 ; i < remote_phy->GetNBssMembershipSelectors(); i++){
			rates.SetBasicRate(remote_phy->GetBssMembershipSelector(i));
		}
	}
	for (uint32_t i = 0 ; i < remote_phy->GetNModes (); i++){
		WifiMode mode = remote_phy->GetMode (i);
		rates.AddSupportedRate (mode.GetDataRate());
	}
	for (uint32_t j = 0 ; j < remote_stationManager->GetNBasicModes (); j++){
		WifiMode mode = remote_stationManager->GetBasicMode (j);
		rates.SetBasicRate (mode.GetDataRate ());
	}

	HtCapabilities htcapabilities;
	if (m_htSupported){
		htcapabilities.SetHtSupported(1);
		htcapabilities.SetLdpc (remote_phy->GetLdpc());
		htcapabilities.SetShortGuardInterval20 (remote_phy->GetGuardInterval ());
		htcapabilities.SetGreenfield (remote_phy->GetGreenfield());
		for (uint8_t i = 0 ; i < remote_phy->GetNMcs(); i ++){
			htcapabilities.SetRxMcsBitmask (remote_phy->GetMcs(i));
		}
		htcapabilities.SetNRxAntenna (remote_phy->GetNumberOfReceiveAntennas());
		htcapabilities.SetOperationalBandwidth (remote_phy->GetOperationalBandwidth());

		m_stationManager->AddStationHtCapabilities (from, htcapabilities);
	}
	for (uint32_t i = 0; i < m_phy->GetNModes (); i++){
		WifiMode mode = m_phy->GetMode(i);
		if (rates.IsSupportedRate (mode.GetDataRate ())){
			m_stationManager->AddSupportedMode (from, mode);
			if (rates.IsBasicRate (mode.GetDataRate ())){
				m_stationManager->AddBasicMode (mode);
			}
		}	
	}
	if(m_htSupported){
		for (uint32_t i = 0 ; i < m_phy->GetNMcs(); i++){
			uint8_t mcs=m_phy->GetMcs(i);
			if (htcapabilities.IsSupportedMcs (mcs)){
				m_stationManager->AddSupportedMcs (from, mcs);
			}
		}	
	}

}

void
MultiLinkStaWifiMac::Receive (Ptr<Packet> packet, const WifiMacHeader * hdr){
	NS_LOG_FUNCTION(this);
	NS_ASSERT(m_low == dummy_low);
	/*
	 * We assume that there is no borad(multi)cast. (except beacon)
	 */ 

	Mac48Address from = hdr->GetAddr2();
	Mac48Address to   = hdr->GetAddr1();
	NS_LOG_FUNCTION(this<<from<<to);

	if (to == Mac48Address::GetBroadcast()){
		if (hdr->IsBeacon()){
			uint8_t indx = m_table.find (from)->second.first;
			m_low = dummy_low->GetMLow(indx);
			m_phy = dummy_phy->GetPhy(indx);
			m_dca = dummy_dca->GetDca(indx);
			m_stationManager = m_low->GetWifiRemoteStationManager();
			uint8_t j = 0 ; 
			for (EdcaQueues::iterator i = m_edca.begin (); i != m_edca.end(); ++i){
				i->second = dummy_edca[j] -> GetEdca(indx);
				j++;
			}
			StaWifiMac::Receive (packet, hdr);
			m_low = dummy_low;
			m_phy = dummy_phy;
			j = 0;
			for (EdcaQueues::iterator i = m_edca.begin (); i != m_edca.end(); ++i){
				i->second = dummy_edca[j];
				j++;
			}
			return;
		}
	}

	MacAddrT::iterator mapping = m_table.find(to);
	if (mapping == m_table.end()) { // broadcasting
		StaWifiMac::Receive (packet, hdr);
	}
	uint8_t indx = mapping->second.first;

	//		StaWifiMac::Receive(packet, hdr);	 // this packet will be drop at StaWifiMac::Receive()
	if (hdr->IsAssocResp()){
		if (IsWaitAssocResp()){
			MgtAssocResponseHeader assocResp;
			packet->PeekHeader(assocResp);
			NS_LOG_DEBUG("CHECK" << assocResp.GetStatusCode().IsSuccess());
			if (assocResp.GetStatusCode ().IsSuccess ()){
				//SetBssColor (assocResp.GetBssColor());
				Ptr<YansWifiPhy> testPhy = dummy_phy->GetPhy(indx)->GetObject<YansWifiPhy>();
				Ptr<YansWifiChannel> testChannel = testPhy->GetChannel()->GetObject<YansWifiChannel> ();		
				for (uint32_t k = 0 ; k < testChannel->GetNDevices(); k++){
					NS_LOG_DEBUG("CHECK-1");
					Ptr<WifiNetDevice> testWifiNetDevice = testChannel->GetDevice(k)->GetObject<WifiNetDevice>();
					NS_LOG_DEBUG(testChannel->GetMac(k)->GetObject<MacLow>()->GetAddress());
					if (testChannel->GetMac(k)->GetObject<MacLow>()->GetAddress() == hdr->GetAddr2()) {
						if(testWifiNetDevice->GetMLDEnable()){
							Ptr<MultiLinkApWifiMac> RemoteWifiMac = testWifiNetDevice->GetMac()
								->GetObject<MultiLinkApWifiMac>();
							for (uint8_t j = 0 ; j < RemoteWifiMac->GetNumMLD() ; j++){
								NS_LOG_DEBUG("CHECK-2");
								Ptr<YansWifiPhy> RemotePhy = RemoteWifiMac->GetWifiPhy()->GetPhy(j)->GetObject<YansWifiPhy>();
								uint8_t link_id = RemotePhy->GetLinkIndx();
								uint8_t jj;
								for (jj = 0 ; jj < m_mld_num; jj++){
									NS_LOG_DEBUG("CHECK-3");
									if (dummy_phy->GetPhy(jj)->GetObject<YansWifiPhy>()->GetLinkIndx() == link_id)break;
								}if (jj == m_mld_num) NS_ASSERT(false);
								m_low = dummy_low->GetMLow(jj);
								m_dca = dummy_dca->GetDca(jj);
								m_phy = dummy_phy->GetPhy(jj);
								m_stationManager = m_low->GetWifiRemoteStationManager();
								
								m_table.insert(std::make_pair(RemoteWifiMac->GetMacLow()->GetMLow(j)->GetAddress(), std::make_pair(jj,1)));
								m_low->SetBssid(RemoteWifiMac->GetMacLow()->GetMLow(j)->GetBssid());
								dummy_low->SetBssid(RemoteWifiMac->GetMacLow()->GetMLow(j)->GetBssid());
									m_low -> m_pairLow = RemoteWifiMac->GetMacLow()->GetMLow(j);
								if(RemoteWifiMac->GetMacLow()->GetMLow(j)->GetAddress() == hdr->GetAddr2())continue;

								SetOtherLinks (RemoteWifiMac->GetMacLow()->GetMLow(j)->GetAddress(), RemotePhy,
										RemoteWifiMac->GetMacLow()->GetMLow(j)->GetWifiRemoteStationManager());
								m_phy->ResumeFromSleep ();
							}
							NS_LOG_DEBUG("Finish Association"<<RemoteWifiMac->GetAddress());
							m_table.insert(std::make_pair(RemoteWifiMac->GetAddress(), std::make_pair(0,1)));
							m_infoTable->ElementInsert(RemoteWifiMac->GetLinkInfo());
							
						}
						break;	
					}
				}
			}
		}
	}
	m_low = dummy_low->GetMLow(indx);
	m_dca = dummy_dca->GetDca(indx);
	m_phy = dummy_phy->GetPhy(indx);
	m_stationManager = m_low->GetWifiRemoteStationManager();
	
	uint8_t j = 0;
	for (EdcaQueues::iterator i = m_edca.begin (); i != m_edca.end(); i++){
		i->second = dummy_edca[j]->GetEdca(indx);
		j++;	
	}
	StaWifiMac::Receive(packet, hdr);
	
	m_low = dummy_low;
	m_dca = dummy_dca;
	m_phy = dummy_phy;
	j=0;
	for (EdcaQueues::iterator i = m_edca.begin(); i !=m_edca.end(); ++i){
		i->second = dummy_edca[j];
		j++;
	}
}

void
MultiLinkStaWifiMac::Enqueue (Ptr<const Packet> packet, Mac48Address to){
	NS_LOG_FUNCTION(this<< to);
	NS_ASSERT (m_low == dummy_low);

	MacAddrT::iterator mapping = m_table.find(to);
	if (mapping == m_table.end()) {
		if (to != Mac48Address::GetBroadcast())
			NS_ASSERT(false);
	}

	uint8_t indx = mapping->second.first;

	if (to == Mac48Address::GetBroadcast()){
		uint8_t thr = m_mld_num;
		indx = 0;
		while ( indx < thr){	
			m_low = dummy_low->GetMLow(indx);	
			m_dca = dummy_dca->GetDca(indx);
			m_phy = dummy_phy->GetPhy(indx);
			//from = m_low->GetAddress();
			m_stationManager = m_low->GetWifiRemoteStationManager();
			uint8_t j = 0;
			for (EdcaQueues::iterator i = m_edca.begin (); i != m_edca.end(); ++i){
				i->second = dummy_edca[j] -> GetEdca(indx);
				j++;
			}
			StaWifiMac::Enqueue(packet, to);
			indx++;
		}
	}else if(mapping->second.second){
		NS_LOG_DEBUG (this << packet << to << "To multilink device");		
		NS_LOG_DEBUG ("Associated ? "<< IsAssociated());
		if (!IsAssociated()){	
			StaWifiMac::Enqueue(packet, to);
		}else{
			/*
			 * to/from will be changed at low layer when they transmit
			 */
			WifiMacHeader hdr;
			uint8_t tid = 0;

			if (m_qosSupported){
				hdr.SetType (WIFI_MAC_QOSDATA);
				hdr.SetQosAckPolicy (WifiMacHeader::NORMAL_ACK);
				hdr.SetQosNoEosp();
				hdr.SetQosNoAmsdu();
				hdr.SetQosTxopLimit(0);

				tid = QosUtilsGetTidForPacket (packet);
				if (tid >= 7){
					tid = 0;
				}
				hdr.SetQosTid (tid);
			}else{
				hdr.SetTypeData();
			}
			if (m_htSupported){
				hdr.SetNoOrder();
			}
			hdr.SetAddr1 (m_low->GetBssid());
			hdr.SetAddr2 (m_low->GetAddress ());
			hdr.SetAddr3 (to);
			hdr.SetDsNotFrom ();
			hdr.SetDsTo ();
			if (m_qosSupported){
				NS_ASSERT (tid <8);
				NS_LOG_DEBUG("Before call EDCA::Queue " << dummy_edca[0]<< "::"<<static_cast<int>(QosUtilsMapTidToAc(tid)));
				dummy_edca[QosUtilsMapTidToAc (tid)] ->Queue (packet, hdr);
			}
			else {
				NS_LOG_DEBUG("Before call DCA::Queue");
				dummy_dca->Queue (packet, hdr);
			}
		}		
	}else{
		m_low = dummy_low->GetMLow(indx);	
		m_dca = dummy_dca->GetDca(indx);
		m_phy = dummy_phy->GetPhy(indx);
		m_stationManager = m_low->GetWifiRemoteStationManager();
		if (m_stationManager->IsAssociated(to)){
			//from = m_low->GetAddress();
			uint8_t j = 0;
			for (EdcaQueues::iterator i = m_edca.begin (); i != m_edca.end(); ++i){
				i->second = dummy_edca[j] -> GetEdca(indx);
				j++;
			}
			StaWifiMac::Enqueue(packet, to);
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

void
MultiLinkStaWifiMac::SetWifiPhy (Ptr<WifiPhy> phy){
	dummy_phy = phy;
	for (uint8_t i = 0 ; i < m_mld_num ; i++){
		m_infoTable->m_addr[phy->GetPhy(i)->GetObject<YansWifiPhy>()->GetLinkIndx()] = m_low->GetMLow(i)->GetAddress();
		if (!m_str){
			phy->GetPhy(i)->GetObject<YansWifiPhy>()->SetNonStr();	
			//((MultiLinkDcfManager *)(m_dcfManager))->SetFlag(m_comp, m_resol, m_highC, m_eetaOn); 
		}
	}
	if (!m_str)
		((MultiLinkDcfManager *)(m_dcfManager))->SetFlag(m_comp, m_resol, m_highC, m_eetaOn,
		m_contCW, m_discountSim, m_division1, m_division2);
	for (uint8_t i = 1 ; i < m_mld_num ; i++){
		phy->GetPhy(i)->SetSleepMode();	
	}
	RegularWifiMac::SetWifiPhy(phy);
}

void
MultiLinkStaWifiMac::AssocRequestTimeout(void){
	m_low = dummy_low->GetMLow(0);
	m_dca = dummy_dca->GetDca(0);
	StaWifiMac::AssocRequestTimeout();
	m_low = dummy_low;
}

void
MultiLinkStaWifiMac::SetBssColor(uint8_t color){
	Ptr<WifiPhy> temp = m_phy;
	m_phy = dummy_phy;
	StaWifiMac::SetBssColor(color);
	m_phy = temp;
}

void
MultiLinkStaWifiMac::SetEmlsr(bool b){
	for (uint8_t i = 0; i <m_mld_num; i++){
		m_low->GetMLow(i)->m_emlsrLike = b;
	}
}

void
MultiLinkStaWifiMac::SetEmlsrRts(bool b){
	for (uint8_t i = 0; i <m_mld_num; i++){
		m_low->GetMLow(i)->m_emlsrRtsOn = b;
	}
}

void 
MultiLinkStaWifiMac::SetEmlsrSwitchingDelay (double t){
	for (uint8_t i = 0; i <m_mld_num; i++){
		m_low->GetMLow(i)->m_emlsrSwitchingDelay = MicroSeconds(t);
	}
}

void
MultiLinkStaWifiMac::SetEmlsrProposedFirst(bool b){
	for (uint8_t i = 0; i <m_mld_num; i++){
		m_low->GetMLow(i)->m_emlsrPropStart = b;
	}
}

void
MultiLinkStaWifiMac::SetEmlsrProposedSecond(bool b){
	for (uint8_t i = 0; i <m_mld_num; i++){
		m_low->GetMLow(i)->m_emlsrPropEnd = b;
	}
}
/*
struct MLDInfo
MultiLinkStaWifiMac::GetMLDInfo() const{
return m_MInfo;
}*/

/*
MultiLinkController::CreateBlockAckAgreement(const MgtAddBaResponseHeader *respHdr, Mac48Address originator,
uint16_t startingSeq) {
for (int i =0; i<mld_num; i++)
m_low[i]->CreateBlockAckAgreement(respHdr, originator, staringSeq);

}
MultiLinkController::DestroyBlockAckAgreement(Mac48Address originator, uint8_t tid){
for (int i =0; i<mld_num; i++)
m_low[i]->DestroyBlockAckAgreement(originator, tid);
}
*/


/****************** DCF ********************/
MultiLinkDcfManager::MultiLinkDcfManager():m_mld_num(MAX_LINK){
	NS_LOG_FUNCTION(this);
	for (int i = 0; i <m_mld_num; i++){
		m_dcfManager[i] = new DcfManager();
		//m_dcfManager[i]->SetMLTxCallback(MakeCallback (&MultiLinkDcfManager::SetMultiLinkTx,this));
		//m_dcfManager[i]->SetMLRxCallback(MakeCallback (&MultiLinkDcfManager::SetMultiLinkRx,this));
		m_dcfManager[i]->SetEarlyTxCallback(MakeCallback (&MultiLinkDcfManager::SetEarlyTx,this));
		m_dcfManager[i]->SetSTTCallback (MakeCallback (&MultiLinkDcfManager::GetSTT, this));
	}
}
MultiLinkDcfManager::~MultiLinkDcfManager(){
	for (int i = 0 ; i <m_mld_num ; i++)
		delete m_dcfManager[i];
	NS_LOG_FUNCTION(this);
}
DcfManager *
MultiLinkDcfManager::GetManager (uint8_t indx){
	return m_dcfManager[indx];
}

void
MultiLinkDcfManager::SetNonStr(){
	for (int i = 0 ; i < m_mld_num; i ++){
		m_dcfManager[i]->SetNSTR();
	}
}

void
MultiLinkDcfManager::SetMsdTimerValue(double val){
	for (int i = 0 ; i < m_mld_num; i ++){
		m_dcfManager[i]->m_msdTimerVal=val;
	}
}
void
MultiLinkDcfManager::DisableLink(uint8_t linkId, Time dur){
		m_dcfManager[linkId]->DisableLink(dur);
}

void
MultiLinkDcfManager::SetFlag(bool pScheme, bool resolveSTR, uint8_t update_indx,
		bool eeta, bool contCW, bool discountSim, double division1, double division2){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num; i ++){
		m_dcfManager[i]->SetFlag (pScheme, resolveSTR, update_indx, eeta, contCW,
				discountSim, division1, division2);
	}
}
void
MultiLinkDcfManager::SetWeightedSum(double wei){ 
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num; i ++){
		m_dcfManager[i]->SetWeightedSum (wei);
	}
}

void
MultiLinkDcfManager::SetNumMLD(uint8_t num){
	m_mld_num = num;
	for (int i = 0 ; i < num-1; i++){
		m_dcfManager[i]->next = m_dcfManager[i+1];
	}
	m_dcfManager[num-1]->next = m_dcfManager[0];
}

void
MultiLinkDcfManager::SetupLowListener(Ptr<MacLow> low){
	NS_LOG_FUNCTION(this<<"::"<<m_mld_num);
	for (int i = 0; i < m_mld_num; i++)
		m_dcfManager[i]->SetupLowListener(low->GetMLow(i));
}

void
MultiLinkDcfManager::SetupPhyListener (Ptr<WifiPhy> phy){
	NS_LOG_FUNCTION(this<<phy);
	for (int i = 0 ; i < m_mld_num; i++)
		m_dcfManager[i]->SetupPhyListener(phy->GetPhy(i));

}

void 
MultiLinkDcfManager::SetSlot (Time slotTime){
	NS_LOG_FUNCTION(this);
	for (int i = 0; i < m_mld_num ; i++)
		m_dcfManager[i]->SetSlot(slotTime);	
}

void
MultiLinkDcfManager::SetSifs (Time sifs){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i++)
		m_dcfManager[i] -> SetSifs(sifs);
}

void
MultiLinkDcfManager::SetEifsNoDifs (Time eifsNoDifs){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i++)
		m_dcfManager[i]->SetEifsNoDifs(eifsNoDifs);
}

void
MultiLinkDcfManager::SetMultiLinkTx(DcfManager * obj, Time duration){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i++){
		if (m_dcfManager[i] == obj)continue;
		m_dcfManager[i]->NotifyMultiLinkTxStartNow(duration);			
	}
}

void
MultiLinkDcfManager::SetMultiLinkRx(DcfManager * obj, Time duration){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i++){
		if (m_dcfManager[i] == obj)continue;
		m_dcfManager[i]->NotifyMultiLinkRxStartNow(duration);			
	}
}

void
MultiLinkDcfManager::SetMultiLinkRxEnd(DcfManager * obj){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i++){
		if (m_dcfManager[i] == obj)continue;
		m_dcfManager[i]->NotifyMultiLinkRxEndNow();			
	}
}

void
MultiLinkDcfManager::SetEarlyTx(DcfManager * obj, Time duration){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i++){
		if (m_dcfManager[i] == obj)continue;
		m_dcfManager[i]->NotifyEarlyTx(duration);			
	}
}

// IoTJ
Time
MultiLinkDcfManager::GetSTT(DcfManager * obj, DcfLog::TimeLog * TL){
	NS_LOG_FUNCTION(this);
	Time a = Simulator::Now()-MicroSeconds(1);
	for (int i = 0 ; i < m_mld_num; i++){
		if (m_dcfManager[i] == obj) continue;
		Time b = m_dcfManager[i]->UpdateMLDBackoff (TL);
		a = Max (a, b);
	}		
		
	return a;
}


/****************** DCA ********************/
TypeId
MultiLinkDcaTxop::GetTypeId (void){
	static TypeId tid = TypeId ("ns3::MultiLinkDcaTxop")
		.SetParent<DcaTxop> ()
		.AddConstructor<MultiLinkDcaTxop> ();
	return tid;
}
MultiLinkDcaTxop::MultiLinkDcaTxop(bool beacon) : m_mld_num(MAX_LINK){
	NS_LOG_FUNCTION(this);
	uint32_t *s = GetQueue()->GetSizePointer();
	for (int i = 0 ; i < m_mld_num; i ++)
		if (!beacon)
			m_dca[i] = CreateObject<DcaTxop>(GetQueue()->GetQueue(), s);
		else
			m_dca[i] = CreateObject<DcaTxop>();

}

void
MultiLinkDcaTxop::Queue (Ptr<const Packet> packet, const WifiMacHeader &hdr){
	NS_LOG_FUNCTION(this);
	WifiMacTrailer fcs;
	uint32_t fullPacketSize = hdr.GetSerializedSize () + packet->GetSize () + fcs.GetSerializedSize ();

	Mac48Address testAddress[MAX_LINK];
	m_infoTable->CheckLinkWithoutChange(hdr, testAddress);
	m_dca[0]->GetQueue()->Enqueue (packet, hdr);
	for (int i = 0; i < m_mld_num ; i++){
		uint8_t link = m_low->GetMLow(i)->GetPhy()->GetObject<YansWifiPhy>()->GetLinkIndx();
		if (testAddress[link]=="00:00:00:00:00:00") continue;
		m_dca[i]->GetStationManager()->PrepareForQueue (testAddress[link], & hdr, packet, fullPacketSize);
		m_dca[i]->StartAccessIfNeeded ();		
	}
}

void
MultiLinkDcaTxop::SetMLDTable(Ptr<MultiLinkTable> table){
	m_infoTable = table;
}

MultiLinkDcaTxop::~MultiLinkDcaTxop(){
	NS_LOG_FUNCTION(this);
}

Ptr<DcaTxop>
MultiLinkDcaTxop::GetDca (uint8_t indx) const{
	NS_LOG_FUNCTION(this<<static_cast<int>(indx));
	return m_dca[indx];
}

void
MultiLinkDcaTxop::SetLow (Ptr<MacLow> low){
	NS_LOG_FUNCTION(this<<"::" << static_cast<int>(m_mld_num));
	for (int i = 0 ; i < m_mld_num ; i++){
		m_dca[i]->SetLow(low->GetMLow(i));
	}	
}

void
MultiLinkDcaTxop::SetManager (DcfManager *manager){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i++){
		m_dca[i]->SetManager(manager->GetManager(i));
	}
}

void
MultiLinkDcaTxop::SetWifiRemoteStationManager (Ptr<WifiRemoteStationManager> remoteManager){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num; i++){
		m_dca[i]->SetWifiRemoteStationManager(remoteManager);
		remoteManager = remoteManager->next;
	}
}

void
MultiLinkDcaTxop::SetTxMiddle (MacTxMiddle *txMiddle){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num; i++)
		m_dca[i]->SetTxMiddle(txMiddle);
}

void
MultiLinkDcaTxop::SetMinCw (uint32_t minCw){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i++)
		m_dca[i]->SetMinCw(minCw);
}

void 
MultiLinkDcaTxop::SetTxOkCallback (TxOk callback){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num; i++)
		m_dca[i]->SetTxOkCallback (callback);
}

void 
MultiLinkDcaTxop::SetTxFailedCallback (TxFailed callback){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i ++)
		m_dca[i]->SetTxFailedCallback (callback);	
}

void
MultiLinkDcaTxop::SetMaxCw (uint32_t maxCw){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i++)
		m_dca[i]->SetMaxCw(maxCw);
}

void
MultiLinkDcaTxop::SetAifsn (uint32_t aifsn){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i++)
		m_dca[i]->SetAifsn(aifsn);
}

uint32_t
MultiLinkDcaTxop::GetMinCw (void) const{
	NS_LOG_FUNCTION(this);
	return 0;
}
uint32_t
MultiLinkDcaTxop::GetMaxCw (void) const{
	NS_LOG_FUNCTION(this);
	return 0;
}
uint32_t
MultiLinkDcaTxop::GetAifsn (void) const{
	NS_LOG_FUNCTION(this);
	return 0;
}

void
MultiLinkDcaTxop::SetNumMLD (uint8_t num){
	NS_LOG_FUNCTION(this);
	m_mld_num = num;
	for (int i = 0 ; i < num ; i++){
		m_dca[i]->SetLinkId(i);
	}
}

void
MultiLinkDcaTxop::DoInitialize(){
	for (int i = 0 ; i < m_mld_num ; i++)
		m_dca[i]->Initialize();
}
void
MultiLinkDcaTxop::DoDispose(void){
	for (int i = 0 ; i < m_mld_num ; i++){
		m_dca[i]->Dispose();
	}
}

/************** EDCA **************/
TypeId
MultiLinkEdcaTxopN::GetTypeId (void){
	static TypeId tid = TypeId ("ns3::MultiLinkDcaTxopN")
		.SetParent<EdcaTxopN>()
		.AddConstructor<MultiLinkEdcaTxopN> ();
	return tid;
}

MultiLinkEdcaTxopN::MultiLinkEdcaTxopN() :m_mld_num(MAX_LINK){
	NS_LOG_FUNCTION(this);
	//m_edca[0] = CreateObject<EdcaTxopN> ();
	void * q = GetQueue()->GetQueue();
	uint32_t *s = GetQueue()->GetSizePointer();
	//void * temp = m_edca[0]->GetQueue()->GetQueue();
	for (int i = 0 ; i < m_mld_num; i ++){
		//m_edca[i] = CreateObject<EdcaTxopN>(temp);
		m_edca[i] = CreateObject<EdcaTxopN>(q, s);
	}
}

MultiLinkEdcaTxopN::~MultiLinkEdcaTxopN(){
}

void
MultiLinkEdcaTxopN::Queue (Ptr<const Packet> packet, const WifiMacHeader &hdr){
	NS_LOG_FUNCTION(this);
	WifiMacTrailer fcs;
	uint32_t fullPacketSize = hdr.GetSerializedSize () + packet->GetSize () + fcs.GetSerializedSize ();

	Mac48Address testAddress[MAX_LINK];
	m_infoTable->CheckLinkWithoutChange(hdr, testAddress);
	for (int i = 0; i < m_mld_num ; i++){
		uint8_t link = m_low->GetMLow(i)->GetPhy()->GetObject<YansWifiPhy>()->GetLinkIndx();
		if (testAddress[link]=="00:00:00:00:00:00") continue;
		m_edca[i]->GetStationManager ()->PrepareForQueue (testAddress[link], & hdr, packet, fullPacketSize);
	}

	m_edca[0]->GetQueue()->Enqueue (packet, hdr);
	NS_LOG_DEBUG("Is Empty? "  <<m_edca[0]->GetQueue()->IsEmpty () << ", Size ? " << 
			static_cast<int>(m_edca[0]->GetQueue()->GetSize()));
	if (m_edca[0]->GetQueue ()->IsEmpty()){
		//m_edca[0]->GetQueue()->PrintQueue(5);
	}
for (int i = 0; i < m_mld_num ; i++){
		uint8_t link = m_low->GetMLow(i)->GetPhy()->GetObject<YansWifiPhy>()->GetLinkIndx();
		if (testAddress[link]=="00:00:00:00:00:00") continue;
		m_edca[i]->StartAccessIfNeeded ();		
	}
}

void
MultiLinkEdcaTxopN::SetMLDTable(Ptr<MultiLinkTable> table){
	m_infoTable = table;
}


Ptr<EdcaTxopN> 
MultiLinkEdcaTxopN::GetEdca(uint8_t indx) const{
	return m_edca[indx];
}
void
MultiLinkEdcaTxopN::SetLow(Ptr<MacLow> low){
	NS_LOG_FUNCTION(this);
	EdcaTxopN::SetLow(low);	
	for (int i = 0 ; i < m_mld_num; i++)
		m_edca[i]->SetLow(low->GetMLow(i));
}

void
MultiLinkEdcaTxopN::SetManager (DcfManager *manager){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num; i++)
		m_edca[i]->SetManager(manager->GetManager(i));
}

void
MultiLinkEdcaTxopN::SetWifiRemoteStationManager (Ptr<WifiRemoteStationManager> remoteManager){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num; i++){
		m_edca[i]->SetWifiRemoteStationManager(remoteManager);
		remoteManager = remoteManager->next;
	}
}

void
MultiLinkEdcaTxopN::SetTxMiddle (MacTxMiddle *txMiddle){
	NS_LOG_FUNCTION(this);
	//((MultiLinkMacTxMiddle *)txMiddle)->m_infoTable = m_infoTable;
	for (int i = 0 ; i < m_mld_num; i++)
		m_edca[i]->SetTxMiddle(txMiddle);
}
void
MultiLinkEdcaTxopN::SetTxOkCallback (TxOk callback){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num; i++)
		m_edca[i]->SetTxOkCallback(callback);
}

void
MultiLinkEdcaTxopN::SetTxFailedCallback (TxFailed callback){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num; i++)
		m_edca[i]->SetTxFailedCallback(callback);
}

void
MultiLinkEdcaTxopN::SetMaxPpduTime (Time maxPpduTime){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num; i++)
		m_edca[i]->SetMaxPpduTime(maxPpduTime);
}

void
MultiLinkEdcaTxopN::SetImplicitBlockAckRequest (bool implicit){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i++)
		m_edca[i]->SetImplicitBlockAckRequest(implicit);
}

void
MultiLinkEdcaTxopN::SetBlockAckThreshold (uint8_t threshold){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i++)
		m_edca[i]->SetBlockAckThreshold (threshold);
}

void
MultiLinkEdcaTxopN::SetBlockAckInactivityTimeout (uint16_t timeout){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i++)
		m_edca[i]->SetBlockAckInactivityTimeout(timeout);
}


void
MultiLinkEdcaTxopN::SetMinCw (uint32_t minCw){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num; i++)
		m_edca[i]->SetMinCw (minCw);
}

void
MultiLinkEdcaTxopN::SetMaxCw (uint32_t maxCw){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i++)
		m_edca[i]->SetMaxCw(maxCw);
}

void
MultiLinkEdcaTxopN::SetAifsn (uint32_t aifsn){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i++)
		m_edca[i]->SetAifsn(aifsn);
}	

void
MultiLinkEdcaTxopN::DoInitialize(void){
	for (int i = 0 ; i < m_mld_num ; i++)
		m_edca[i]->Initialize();
}
void
MultiLinkEdcaTxopN::DoDispose(void){
	for (int i = 0 ; i < m_mld_num ; i++){
		m_edca[i]->Dispose();
	}
}

void
MultiLinkEdcaTxopN::SetNumMLD (uint8_t num){
	m_mld_num = num;
	Ptr<EdcaTxopN> nextEdca;
	for (int i = 0 ; i < num ; i++){
		m_edca[i]->SetLinkId(i);
		if (i!=0){
			m_edca[i]->next = nextEdca;
		}
		nextEdca = m_edca[i];
	}
	m_edca[0]->next = m_edca[num-1];

}

void 
MultiLinkEdcaTxopN::CompleteConfig(void){
	for (int i = 0 ; i < m_mld_num ; i++){
		m_edca[i]->CompleteConfig();
	}
}

void
MultiLinkEdcaTxopN::SetAccessCategory (enum AcIndex ac){
	for (int i = 0 ; i < m_mld_num ; i++)
		m_edca[i]->SetAccessCategory(ac);	
}

void
MultiLinkEdcaTxopN::SetTypeOfStation (enum TypeOfStation type){
	for (int i = 0 ; i < m_mld_num ; i++)
		m_edca[i]->SetTypeOfStation(type);	
}
/************** PHY ***************/
MultiLinkWifiPhy::MultiLinkWifiPhy(){

}

NS_OBJECT_ENSURE_REGISTERED (MultiLinkWifiPhy);
TypeId
MultiLinkWifiPhy::GetTypeId (void)
{
	static TypeId tid = TypeId ("ns3::MultiLinkWifiPhy")
		.SetParent<YansWifiPhy> ()
		.AddConstructor<MultiLinkWifiPhy> ()
		.AddAttribute ("Phy0", "???",
				PointerValue (),
				MakePointerAccessor (&MultiLinkWifiPhy::GetPrimaryPhy),
				MakePointerChecker<WifiPhy> ())
		.AddAttribute ("Phy1", "???",
				PointerValue (),
				MakePointerAccessor (&MultiLinkWifiPhy::GetSecondaryPhy),
				MakePointerChecker<WifiPhy> ())
		;

	return tid;
}

MultiLinkWifiPhy::MultiLinkWifiPhy(Ptr<WifiPhy> phy1, uint8_t num){
	MLD_LOG(this<<phy1);
	Ptr<WifiPhy> head = phy1;
	uint8_t indx=0; 
	while (head!=NULL){
		m_phy[indx] = head;
		head->GetObject<YansWifiPhy>()->SetMLDCallback(MakeCallback (&MultiLinkWifiPhy::NotifyMultiLinkRx, this),
			 	MakeCallback(&MultiLinkWifiPhy::NotifyMultiLinkTx, this),
				MakeCallback(&MultiLinkWifiPhy::NotifyMultiLinkOperation, this));
		head->GetObject<YansWifiPhy>()->m_mldOn=true;
		head = head->next;
		indx ++;
	}	
	m_mld_num = indx;
}


MultiLinkWifiPhy::~MultiLinkWifiPhy(){
}

void
MultiLinkWifiPhy::SetBssColor(uint8_t color){
	for (int i = 0 ; i < m_mld_num ; i ++)
		m_phy[i]->SetBssColor(color);
}

void
MultiLinkWifiPhy::SetTxPowerEnd(double end){
	for (int i = 0 ; i < m_mld_num ; i++)
		m_phy[i]->SetTxPowerEnd(end);
}

void
MultiLinkWifiPhy::SetTxPowerStart(double start){
	for (int i = 0 ; i < m_mld_num ; i++)
		m_phy[i]->SetTxPowerStart(start);
}

void
MultiLinkWifiPhy::SetTxGain(double gain){
	for (int i = 0 ; i < m_mld_num ; i++)
		m_phy[i]->SetTxGain(gain);
}

void
MultiLinkWifiPhy::SetRxGain(double gain){
	for (int i = 0 ; i < m_mld_num ; i++)
		m_phy[i]->SetRxGain(gain);
}

void
MultiLinkWifiPhy::SetNumMLD(uint8_t num){
	m_mld_num = num;
}

Ptr<WifiPhy>
MultiLinkWifiPhy::GetPhy(uint8_t indx)const {
	return m_phy[indx];
}

Ptr<WifiPhy>
MultiLinkWifiPhy::GetPrimaryPhy () const{
	return m_phy[0];
}

Ptr<WifiPhy>
MultiLinkWifiPhy::GetSecondaryPhy () const{
	return m_phy[1];
}


void
MultiLinkWifiPhy::SetMacLow(Ptr<MacLow> mlow){
	for (int i = 0 ; i < m_mld_num ; i++)
		m_phy[i]->SetMacLow(mlow->GetMLow(i));
}

/********* 2103** *****************/
void
MultiLinkWifiPhy::NotifyMultiLinkTx(Ptr<YansWifiPhy> p, Time dur){
	for (int i = 0 ; i < m_mld_num; i++){
		if (m_phy[i] == p ) continue;
		m_phy[i]->GetObject<YansWifiPhy>()->SwitchToOtherLinkTx(dur);
	}
}

void
MultiLinkWifiPhy::NotifyMultiLinkRx(Ptr<YansWifiPhy> p , Time dur){
	for (int i = 0 ; i < m_mld_num; i++){
		if (m_phy[i] == p ) continue;
		m_phy[i]->GetObject<YansWifiPhy>()->SwitchToOtherLinkRx(dur);
	}
}

void
MultiLinkWifiPhy::NotifyMultiLinkOperation (Ptr<YansWifiPhy> p, Time dur, uint8_t indx){
	for (int i = 0 ; i < m_mld_num ; i++){
		if (m_phy[i] == p) continue;
		m_phy[i]->GetObject<YansWifiPhy>()->SwitchToOtherLink (dur, indx);
	}
}
// IoTJ
void
MultiLinkWifiPhy::SetInfoTable(Ptr<MultiLinkTable> table){
	for (int i = 0 ; i < m_mld_num ; i++){
		m_phy[i]->GetObject<YansWifiPhy>()->m_infoTable = table;
	}	
}

/******************** Wifi Net Device ******************/

Ptr<WifiMac>
MultiLinkWifiNetDevice::GetMac(){
	NS_LOG_UNCOND("Plz");
	return NULL;
}
Ptr<Channel>
MultiLinkWifiNetDevice::GetChannel(){
	NS_ASSERT(false);
	return NULL;
}

} // namespace ns3
