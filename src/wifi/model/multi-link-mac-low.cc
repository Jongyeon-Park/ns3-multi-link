#include "multi-link-mac-low.h"
#include "ns3/boolean.h"
#include "ns3/pointer.h"
#include "dcf-manager.h"
#include "ns3/log.h"
#include "edca-txop-n.h"
#include "regular-wifi-mac.h"
#include "multi-link-wifi-mac-queue.h"

NS_LOG_COMPONENT_DEFINE ("MultiLinkMacLow");
namespace ns3 {

MultiLinkMacLow::MultiLinkMacLow ()
{
	NS_LOG_FUNCTION (this);
	m_mld_num = MAX_LINK;
	for (int i =0; i < MAX_LINK; i++){
		m_low[i]= CreateObject<MacLow> ();
		m_low[i] -> m_multiMac = this;
	}
}
MultiLinkMacLow::MultiLinkMacLow(Ptr<MultiLinkMacLow> * (low))
:MacLow()
{
}

MultiLinkMacLow::~MultiLinkMacLow (){
	NS_LOG_FUNCTION (this);
}

void
MultiLinkMacLow::SetRxCallback (Callback<void,Ptr<Packet>,const WifiMacHeader *> callback){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num; i++)
		m_low[i]->MacLow::SetRxCallback(callback);
}



void
MultiLinkMacLow::SetWifiRemoteStationManager (Ptr<WifiRemoteStationManager> manager){
	MLD_LOG(m_mld_num);
	for (int i = 0 ; i < m_mld_num; i++){
		m_low[i]->MacLow::SetWifiRemoteStationManager(manager);
		manager = manager->next;
	}
}

void
MultiLinkMacLow::SetEdcas(EdcaQueues edcas){
	NS_LOG_FUNCTION(this<<&edcas<<static_cast<int>(m_mld_num));
	m_edcas = edcas;
	Ptr<EdcaTxopN> t_edca[4];	
	uint8_t j = 0;
	for (EdcaQueues::iterator i = edcas.begin (); i != edcas.end(); ++i){
		t_edca[j] = i->second;
		j++;
	}
	for (uint8_t k = 0 ; k < m_mld_num; k++){
		j = 0; 
		for (EdcaQueues::iterator i = edcas.begin (); i != edcas.end(); ++i){
			i->second = t_edca[j] -> GetEdca(k);
			j++;
		}
		m_low[k]->SetEdcas(edcas);
	}
	for (uint8_t k = 0 ; k < m_mld_num; k++){
			NS_LOG_DEBUG("Print "<<k<<"-mac low edca");
			m_low[k]->PrintEdca();
	}
}

Ptr<MacLow>
MultiLinkMacLow::GetMLow (uint8_t indx)const{
	MLD_LOG(this<<"::"<<m_low[indx]);
	return m_low[indx];
}

void
MultiLinkMacLow::SetNumMLD(uint8_t num){
	MLD_LOG(this);
	m_mld_num = num;
	for (int i = 0 ; i < num-1 ; i++){
		m_low[i]->next = m_low[i+1];	
		m_low[i]->SetNumMLD(num);	
	}
	m_low[num-1]->SetNumMLD(num);
	m_low[num-1]->next = m_low[0];
}

void
MultiLinkMacLow::SetPhy (Ptr<WifiPhy> phy){
	MLD_LOG(this);
	for (int i = 0 ; i < m_mld_num; i++){
		m_low[i]->MacLow::SetPhy(phy->GetPhy(i));
	
		m_dca->GetDca(i)->GetQueue()->GetObject<MultiLinkWifiMacQueue>()
			-> SetMLDIndex(phy->GetPhy(i)->GetObject<YansWifiPhy>()->GetLinkIndx());
	}
	
	for (EdcaQueues::iterator  i = m_edcas.begin (); i != m_edcas.end() ; i++){
		for (int j = 0 ; j < m_mld_num; j++){
			i->second->GetEdca(j)->GetQueue()
				->GetObject<MultiLinkWifiMacQueue>()
				->SetMLDIndex(phy->GetPhy(j)->GetObject<YansWifiPhy>()->GetLinkIndx());		
		}
	}
}

void
MultiLinkMacLow::SetDca (Ptr<DcaTxop> dca){
	MLD_LOG(this);
	m_dca = dca;

}
void
MultiLinkMacLow::SetCtsToSelfSupported (bool enable){
	MLD_LOG(this);
	for (int i = 0 ; i <m_mld_num; i++)
		m_low[i]->MacLow::SetCtsToSelfSupported (enable);

}

void
MultiLinkMacLow::SetSlotTime (Time slotTime){
	MLD_LOG(this);
	for (int i = 0 ; i <m_mld_num; i++)
		m_low[i]->MacLow::SetSlotTime(slotTime);
}

void
MultiLinkMacLow::SetSifs (Time sifs){
	MLD_LOG(this);
	for (int i = 0 ; i <m_mld_num; i++)
		m_low[i]->MacLow::SetSifs(sifs);
}

void
MultiLinkMacLow::SetRifs (Time rifs){
	MLD_LOG(this);
	for (int i = 0 ; i <m_mld_num; i++)
		m_low[i]->MacLow::SetRifs(rifs);
}

void
MultiLinkMacLow::SetPifs (Time pifs){
	MLD_LOG(this);
	for (int i = 0 ; i <m_mld_num; i++)
		m_low[i]->MacLow::SetPifs (pifs);
}

void
MultiLinkMacLow::SetAckTimeout (Time ackTimeout){
	MLD_LOG(this);
	for (int i = 0 ; i <m_mld_num; i++)
		m_low[i]->MacLow::SetAckTimeout(ackTimeout);
}

void
MultiLinkMacLow::SetBasicBlockAckTimeout (Time blockAckTimeout){
	MLD_LOG(this);
	for (int i = 0 ; i <m_mld_num; i++)
		m_low[i]->MacLow::SetBasicBlockAckTimeout (blockAckTimeout);
}

void
MultiLinkMacLow::SetCompressedBlockAckTimeout (Time blockAckTimeout){
	MLD_LOG(this);
	for (int i = 0 ; i <m_mld_num; i++)
		m_low[i]->MacLow::SetCompressedBlockAckTimeout(blockAckTimeout);
}

void
MultiLinkMacLow::SetCtsTimeout (Time ctsTimeout){
	MLD_LOG(this);
	for (int i =0 ; i < m_mld_num; i++)
		m_low[i]->MacLow::SetCtsTimeout(ctsTimeout);
}

void
MultiLinkMacLow::SetAddress (Mac48Address ad){
	NS_LOG_FUNCTION(this << ad);
	MacLow::SetAddress(ad);
}

void
MultiLinkMacLow::SetBssid (Mac48Address ad){
	MLD_LOG(this);
	MacLow::SetBssid(ad);
}

void 
MultiLinkMacLow::SetPromisc (void){
	MLD_LOG(this);
	for (int i = 0 ; i < m_mld_num ; i++)
		m_low[i]->MacLow::SetPromisc();
}

void
MultiLinkMacLow::DestroyBlockAckAgreement (Mac48Address originator, uint8_t tid){
	MLD_LOG(this);
	for (int i = 0 ; i < m_mld_num ; i++)
		m_low[i]->MacLow::DestroyBlockAckAgreement (originator, tid);
}

void 
MultiLinkMacLow::CreateBlockAckAgreement (const MgtAddBaResponseHeader *respHdr,
		Mac48Address originator, uint16_t startingSeq)
{
	MLD_LOG(this);
	for (int i = 0 ; i < m_mld_num ; i++)
		m_low[i]->MacLow::CreateBlockAckAgreement (respHdr, originator, startingSeq);
}

void
MultiLinkMacLow::SetMpduAggregator (Ptr<MpduAggregator> aggr, AcIndex ac){
	NS_LOG_FUNCTION(this);
	for (int i = 0 ; i < m_mld_num ; i++)
		m_low[i]->SetMpduAggregator (aggr, ac);
}

void
MultiLinkMacLow::DoDispose (void){
	MLD_LOG(this);
	for (int i = 0 ; i < m_mld_num ; i++)
		m_low[i]->MacLow::Dispose();
}

} // namespace ns3
