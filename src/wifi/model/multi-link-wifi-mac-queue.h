#ifndef MULTI_LINK_WIFI_MAC_QUEUE_H
#define MULTI_LINK_WIFI_MAC_QUEUE_H

#include <list>
#include <utility>
#include "ns3/object.h"
#include "ns3/packet.h"
#include "wifi-mac-header.h"
#include "wifi-mac-queue.h"
#include "multi-link-table.h"

namespace ns3 {

class QosBlockedDestinations;

class MultiLinkWifiMacQueue : public WifiMacQueue{
public:
	static TypeId GetTypeId (void);
	MultiLinkWifiMacQueue ();
	MultiLinkWifiMacQueue (void * queue, uint32_t * s);
	virtual ~MultiLinkWifiMacQueue ();
	//void Enqueue (Ptr<const Packet> packet, const WifiMacHeader &hdr);
	//void PushFront (Ptr<const Packet> packet, const WifiMacHeader &hdr);
	Ptr<const Packet> Dequeue (WifiMacHeader *hdr);
	Ptr<const Packet> Peek (WifiMacHeader *hdr);
	Ptr<const Packet> DequeueByTidAndAddress (WifiMacHeader *hdr,
																						uint8_t tid,
																						WifiMacHeader::AddressType type,
																						Mac48Address addr);
	Ptr<const Packet> PeekByTidAndAddress (WifiMacHeader *hdr,
																				 uint8_t tid,
																				 WifiMacHeader::AddressType type,
																				 Mac48Address addr);
	// bool Remove (Ptr<const Packet> packet);
	uint32_t GetNPacketsByTidAndAddress (uint8_t tid,
																			 WifiMacHeader::AddressType type,
																			 Mac48Address addr);
	Ptr<const Packet> DequeueFirstAvailable (WifiMacHeader *hdr,
																					 Time &tStamp,
																					 const QosBlockedDestinations *blockedPackets);
  Ptr<const Packet> PeekFirstAvailable (WifiMacHeader *hdr,
																				Time &tStamp,
																				const QosBlockedDestinations *blockedPackets);	

	//Mac48Address GetAddressForPacket (enum WifiMacHeader::AddressType type, PacketQueueI it);
	//bool IsEmpty (void);

	//uint32_t GetSize(void);

	void SetMLDIndex(uint8_t indx);
	void SetMLDTable(Ptr<MultiLinkTable> table);
	bool IsEmpty(void);

	bool PeekFirstTypeData(void);

	bool BlockedEmlsr (WifiMacHeader &hdr);

private: 
	uint8_t m_mld_indx;
	Ptr<MultiLinkTable> m_table;
public:
	Ptr<MacLow> m_low;

				
};


} // namespace ns3

#endif
