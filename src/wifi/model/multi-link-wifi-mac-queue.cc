#include "multi-link-wifi-mac-queue.h"
#include "ns3/simulator.h"
#include "ns3/packet.h"
#include "ns3/uinteger.h"
#include "qos-blocked-destinations.h"
#include "ns3/log.h"

NS_LOG_COMPONENT_DEFINE ("MultiLinkWifiMacQueue");
namespace ns3 {


TypeId
MultiLinkWifiMacQueue::GetTypeId (void){
	static TypeId tid = TypeId ("ns3::MultiLinkWifiMacQueue")
		.SetParent<WifiMacQueue> ()
		.AddConstructor<MultiLinkWifiMacQueue> ()
		;
	return tid;
}

MultiLinkWifiMacQueue::MultiLinkWifiMacQueue () {
}
MultiLinkWifiMacQueue::MultiLinkWifiMacQueue (void * queue, uint32_t * s) : WifiMacQueue(queue,s){
}

MultiLinkWifiMacQueue::~MultiLinkWifiMacQueue (){
}
/*
void
MultiLinkWifiMacQueue::Enqueue (Ptr<const Packet> packet, const WifiMacHeader &hdr){
}

void
MultiLinkWifiMacQueue::PushFront (Ptr<const Packet> packet, const WifiMacHeader &hdr){
}
*/
bool
MultiLinkWifiMacQueue::IsEmpty(void){
	Cleanup ();
	PacketQueueI it;
	for (it = p_queue->begin (); it !=p_queue->end (); ++it){
		if (m_table->CheckLink(it->hdr, m_mld_indx)){
			if (BlockedEmlsr(it->hdr)==0)
				return false;
		}
	}
	return true;
}
Ptr<const Packet>
MultiLinkWifiMacQueue::Dequeue (WifiMacHeader *hdr)
{
	NS_LOG_FUNCTION(this);
	Cleanup ();
	Ptr<const Packet> packet = 0; 
	if (!p_queue->empty()) {
		PacketQueueI it;
		for (it = p_queue->begin (); it != p_queue->end (); ++it) {
			if (m_table->CheckLink(it->hdr, m_mld_indx)) {
				packet = it->packet;
				*hdr = it->hdr;
				p_queue->erase(it);
				r_size --;
				return packet;
			}
		}
	}
	return 0;
}

Ptr<const Packet>
MultiLinkWifiMacQueue::Peek (WifiMacHeader *hdr){
	NS_LOG_FUNCTION(this);
	Cleanup();
	if (!p_queue->empty()) {
		PacketQueueI it;
		for (it = p_queue->begin (); it != p_queue->end (); ++it) {
			if (m_table->CheckLink(it->hdr, m_mld_indx)) {
				*hdr = it->hdr;
				return it->packet;
			}
		}
	}
	return 0;
}

Ptr<const Packet>
MultiLinkWifiMacQueue::DequeueByTidAndAddress (WifiMacHeader *hdr,
																							 uint8_t tid,
																							 WifiMacHeader::AddressType type,
																							 Mac48Address addr)
{
	NS_LOG_FUNCTION(this);
	Cleanup();
	Ptr<const Packet> packet = 0;
	if (!p_queue->empty ()) {
		PacketQueueI it;
		for (it = p_queue->begin (); it != p_queue->end (); ++it) {
			if (it->hdr.IsQosData () && m_table->CheckLink(it->hdr, m_mld_indx)) {
				if (GetAddressForPacket (type, it) == addr
						&& it->hdr.GetQosTid () == tid){
					packet = it->packet;
					*hdr = it->hdr;
					p_queue->erase (it);
					r_size--;
					break;
					
				}
			}
		}
	}
	return packet;
}

Ptr<const Packet>
MultiLinkWifiMacQueue::PeekByTidAndAddress (WifiMacHeader *hdr,
																						uint8_t tid,
																						WifiMacHeader::AddressType type,
																						Mac48Address dst)
{
	NS_LOG_FUNCTION(this);
	Cleanup();
	if (!p_queue->empty()){
		PacketQueueI it;
			for ( it = p_queue->begin (); it != p_queue->end (); ++it){
				if (it->hdr.IsQosData() && m_table->CheckLink(it->hdr, m_mld_indx)) {
					if (GetAddressForPacket (type, it) == dst
							&& it->hdr.GetQosTid () == tid){
						*hdr = it->hdr;
						return it->packet;
					}
				}
			}	

	}
	return 0;
}

uint32_t
MultiLinkWifiMacQueue::GetNPacketsByTidAndAddress (uint8_t tid,
																									 WifiMacHeader::AddressType type,
																									 Mac48Address addr)
{
	NS_LOG_FUNCTION(this);
	Cleanup ();
	uint32_t nPackets = 0;
	if (!p_queue->empty ()){
		PacketQueueI it;
		for (it = p_queue->begin (); it !=p_queue->end (); ++it){
			if (m_table->CheckLink(it->hdr, m_mld_indx)){
				if (GetAddressForPacket (type, it) == addr){
					if (it->hdr.IsQosData () && it->hdr.GetQosTid() == tid){
						nPackets++;
					}
				}
			}
		}
	}
	NS_LOG_DEBUG(this<<static_cast<int>(nPackets));
	return nPackets;
}
Ptr<const Packet>
MultiLinkWifiMacQueue::DequeueFirstAvailable (WifiMacHeader *hdr,
																						 Time &timestamp,
																						 const QosBlockedDestinations *blockedPackets)
{
	NS_LOG_FUNCTION(this);
	Cleanup ();
	Ptr<const Packet> packet = 0;
	PacketQueueI it;
	for (it = p_queue->begin (); it != p_queue->end (); ++it){
		if (m_table->CheckLink(it->hdr, m_mld_indx)){
			if(!it->hdr.IsQosData()
					|| !blockedPackets->IsBlocked (it->hdr.GetAddr1 (), it->hdr.GetQosTid())){
				if (BlockedEmlsr(it->hdr)==0){
					*hdr = it->hdr;
					timestamp = it->tstamp;
					packet = it->packet;
					p_queue->erase (it);
					r_size--;
					if (it->hdr.IsQosData()){
					NS_LOG_DEBUG(Simulator::Now () << " Dequeue " << hdr->GetAddr1()<< " " << BlockedEmlsr(it->hdr) << " " << static_cast<int>(it->hdr.GetQosTid()));
					}
					else{
					NS_LOG_DEBUG(Simulator::Now () << " Dequeue " << hdr->GetAddr1()<< " " << BlockedEmlsr(it->hdr));
					}

					return packet;
				}
			}
		}
	}
	return packet;
}

Ptr<const Packet>
MultiLinkWifiMacQueue::PeekFirstAvailable (WifiMacHeader *hdr,
																					Time &timestamp,
																					const QosBlockedDestinations *blockedPackets)
{
	NS_LOG_FUNCTION(this);
	Cleanup ();
	PacketQueueI it;
	for (it = p_queue->begin (); it != p_queue->end (); ++it){
				NS_LOG_DEBUG(it->hdr.GetAddr1() << it->hdr.GetAddr2());
		if (m_table->CheckLink(it->hdr, m_mld_indx)){
			if (!it->hdr.IsQosData ()
					|| !blockedPackets->IsBlocked (it->hdr.GetAddr1 (), it->hdr.GetQosTid ())) {
				if (BlockedEmlsr(it->hdr)==0){
					*hdr = it->hdr;
					timestamp = it->tstamp;
					NS_LOG_DEBUG(hdr->GetAddr1() << hdr->GetAddr2());
					return it->packet;
				}
			}
		}
	}
	return 0;
}

// IoTJ
/*
void
MultiLinkWifiMacQueue::GetBlocked (){
	NS_LOG_FUNCTION(this);
	Cleanup ();
	PacketQueueI it;
	for (it = p_queue->begin (); it != p_queue->end (); ++it){
		if (m_table->CheckLink(it->hdr, m_mld_indx)){
			if (!it ->hdr.IsQoSData(){
				if (blockedPackets-> IsBlocked( it ->hdr.GetAddr1 (), it->hdr.GetQosTid ()){
					ret = ret | 0;
				}
			}
				*hdr = it->hdr;
				timestamp = it->tstamp;
				NS_LOG_DEBUG(hdr->GetAddr1() << hdr->GetAddr2());
				return it->packet;
		}
	}
	return 0;
}*/

/*
uint32_t
MultiLinkWifiMacQueue::GetSize (void)
{
	return 0;
}*/

void
MultiLinkWifiMacQueue::SetMLDIndex(uint8_t indx)
{
	m_mld_indx = indx;
}

void
MultiLinkWifiMacQueue::SetMLDTable(Ptr<MultiLinkTable> table){
	m_table = table;
}

bool
MultiLinkWifiMacQueue::PeekFirstTypeData(void){
	Cleanup ();
	PacketQueueI it;
	for (it = p_queue->begin (); it != p_queue->end (); ++it){
				NS_LOG_DEBUG(it->hdr.GetAddr1() << it->hdr.GetAddr2());
		if (m_table->CheckLink(it->hdr, m_mld_indx)){
				return it->hdr.IsData();
		}
	}
	return false;
}
/*
Mac48Address
MultiLinkWifiMacQueue::GetAddressForPacket (enum WifiMacHeader::AddressType type, PacketQueueI it)
{
	Mac48Address testAddress  = WifiMacQueue::GetAddressForPacket (type, it);
	return m_table->HighToLow(testAddress);
}
*/

bool
MultiLinkWifiMacQueue::BlockedEmlsr (WifiMacHeader &hdr)
{
	return m_low->GetWifiRemoteStationManager()->IsBlocked(&hdr);
}

} // namespace ns3
