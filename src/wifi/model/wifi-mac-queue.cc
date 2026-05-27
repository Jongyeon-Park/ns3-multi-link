/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2005, 2009 INRIA
 * Copyright (c) 2009 MIRKO BANCHI
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation;
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 *
 * Author: Mathieu Lacage <mathieu.lacage@sophia.inria.fr>
 * Author: Mirko Banchi <mk.banchi@gmail.com>
 */

#include "ns3/simulator.h"
#include "ns3/packet.h"
#include "ns3/uinteger.h"

#include "wifi-mac-queue.h"
#include "qos-blocked-destinations.h"

#include "ns3/log.h"

NS_LOG_COMPONENT_DEFINE ("WifiMacQueue");

namespace ns3 {

NS_OBJECT_ENSURE_REGISTERED (WifiMacQueue);

WifiMacQueue::Item::Item (Ptr<const Packet> packet,
                          const WifiMacHeader &hdr,
                          Time tstamp)
  : packet (packet),
    hdr (hdr),
    tstamp (tstamp)
{
}

// IoTJ 
/*
WifiMacQueue::Item::Item (Ptr<const Packet> packet,
                          const WifiMacHeader &hdr,
                          Time tstamp, 
													Mac48Address * addr)
  : packet (packet),
    hdr (hdr),
    tstamp (tstamp)
{
	for (int i=0 ; i < MAX_LINK ; i++){
		m_addr[i] = addr[i];
		if (addr[i] == 0)
			m_link[i] = 0;
		else m_link[i] = 1;	
	}
}
*/


TypeId
WifiMacQueue::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3::WifiMacQueue")
    .SetParent<Object> ()
    .AddConstructor<WifiMacQueue> ()
    .AddAttribute ("MaxPacketNumber", "If a packet arrives when there are already this number of packets, it is dropped.",
                   UintegerValue (400),
                   MakeUintegerAccessor (&WifiMacQueue::m_maxSize),
                   MakeUintegerChecker<uint32_t> ())
    .AddAttribute ("MaxDelay", "If a packet stays longer than this delay in the queue, it is dropped.",
                   TimeValue (Seconds (10.0)),
                   MakeTimeAccessor (&WifiMacQueue::m_maxDelay),
                   MakeTimeChecker ())
  ;
  return tid;
}

WifiMacQueue::WifiMacQueue ()
  : m_size (0), r_size(m_size)
{
	p_queue = &m_queue;
}

// IoTJ
WifiMacQueue::WifiMacQueue (void * queue, uint32_t * size)
  : m_size (0), r_size(*size)
{
	p_queue = static_cast<PacketQueue *>(queue);
	//p_queue = &m_queue;
}


WifiMacQueue::~WifiMacQueue ()
{
  Flush ();
}

void
WifiMacQueue::SetMaxSize (uint32_t maxSize)
{
  m_maxSize = maxSize;
}

void
WifiMacQueue::SetMaxDelay (Time delay)
{
  m_maxDelay = delay;
}

uint32_t
WifiMacQueue::GetMaxSize (void) const
{
  return m_maxSize;
}

Time
WifiMacQueue::GetMaxDelay (void) const
{
  return m_maxDelay;
}

void
WifiMacQueue::Enqueue (Ptr<const Packet> packet, const WifiMacHeader &hdr)
{
	NS_LOG_FUNCTION(this << hdr.GetAddr1() << hdr.GetAddr2());
  Cleanup ();
  if (r_size == m_maxSize)
    {
      return;
    }
  Time now = Simulator::Now ();
	NS_LOG_DEBUG(hdr.GetAddr1() << hdr.GetAddr2());

	p_queue->push_back (Item (packet, hdr, now));
	r_size++;
}

void
WifiMacQueue::PrintQueue(uint8_t num)
{
	uint8_t j = 0;
	for (PacketQueueI i = p_queue->begin (); i != p_queue->end ();i++)
	{
		NS_LOG_UNCOND(static_cast<int>(j)<<"-th packet " << i->hdr.GetAddr1());
		j++;
		if (j > num) break;
	}
}

// IoTJ
/*
void
WifiMacQueue::Enqueue (Ptr<const Packet> packet, const WifiMacHeader &hdr, Mac48Address * addr)
{
  Cleanup ();
  if (r_size == m_maxSize)
    {
      return;
    }
  Time now = Simulator::Now ();
  p_queue->push_back (Item (packet, hdr, now, addr));
  r_size++;
}*/

void
WifiMacQueue::Cleanup (void)
{
  if (p_queue->empty ())
    {
      return;
    }

  Time now = Simulator::Now ();
  uint32_t n = 0;
  for (PacketQueueI i = p_queue->begin (); i != p_queue->end ();)
    {
      if (i->tstamp + m_maxDelay > now)
        {
          i++;
        }
      else
        {
					NS_LOG_DEBUG("Delete " <<i->hdr.GetAddr1());
          i = p_queue->erase (i);
          n++;
        }
    }
  r_size -= n;
}

Ptr<const Packet>
WifiMacQueue::Dequeue (WifiMacHeader *hdr)
{
	NS_LOG_FUNCTION(this);
  Cleanup ();
  if (!p_queue->empty ())
    {
      Item i = p_queue->front ();
      p_queue->pop_front ();
      r_size--;
      *hdr = i.hdr;
      return i.packet;
    }
  return 0;
}

/* TNET */
Ptr<const Packet>
WifiMacQueue::Dequeue (WifiMacHeader *hdr, Time& timestamp)
{
	NS_LOG_FUNCTION(this);
  Cleanup ();
  if (!p_queue->empty ())
    {
      Item i = p_queue->front ();
      timestamp = i.tstamp;
      p_queue->pop_front ();
      r_size--;
      *hdr = i.hdr;
      return i.packet;
    }
  return 0;
}

Ptr<const Packet>
WifiMacQueue::Peek (WifiMacHeader *hdr)
{
	NS_LOG_FUNCTION(this);
  Cleanup ();
  if (!p_queue->empty ())
    {
      Item i = p_queue->front ();
      *hdr = i.hdr;
      return i.packet;
    }
  return 0;
}

Ptr<const Packet>
WifiMacQueue::DequeueByTidAndAddress (WifiMacHeader *hdr, uint8_t tid,
                                      WifiMacHeader::AddressType type, Mac48Address dest)
{
	NS_LOG_FUNCTION(this);
  Cleanup ();
  Ptr<const Packet> packet = 0;
  if (!p_queue->empty ())
    {
      PacketQueueI it;
      for (it = p_queue->begin (); it != p_queue->end (); ++it)
        {
          if (it->hdr.IsQosData ())
            {
              if (GetAddressForPacket (type, it) == dest
                  && it->hdr.GetQosTid () == tid)
                {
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
WifiMacQueue::PeekByTidAndAddress (WifiMacHeader *hdr, uint8_t tid,
                                   WifiMacHeader::AddressType type, Mac48Address dest)
{
	NS_LOG_FUNCTION(this);
  Cleanup ();
  if (!p_queue->empty ())
    {
      PacketQueueI it;
      for (it = p_queue->begin (); it != p_queue->end (); ++it)
        {
          if (it->hdr.IsQosData ())
            {
              if (GetAddressForPacket (type, it) == dest
                  && it->hdr.GetQosTid () == tid)
                {
                  *hdr = it->hdr;
                  return it->packet;
                }
            }
        }
    }
  return 0;
}

bool
WifiMacQueue::IsEmpty (void)
{
  Cleanup ();
  return p_queue->empty ();
}

uint32_t
WifiMacQueue::GetSize (void)
{
  return r_size;
}
uint32_t *
WifiMacQueue::GetSizePointer(void){
	return &m_size;
}

void
WifiMacQueue::Flush (void)
{
  p_queue->erase (p_queue->begin (), p_queue->end ());
  r_size = 0;
}

Mac48Address
WifiMacQueue::GetAddressForPacket (enum WifiMacHeader::AddressType type, PacketQueueI it)
{
  if (type == WifiMacHeader::ADDR1)
    {
      return it->hdr.GetAddr1 ();
    }
  if (type == WifiMacHeader::ADDR2)
    {
      return it->hdr.GetAddr2 ();
    }
  if (type == WifiMacHeader::ADDR3)
    {
      return it->hdr.GetAddr3 ();
    }
  return 0;
}

bool
WifiMacQueue::Remove (Ptr<const Packet> packet)
{
  PacketQueueI it = p_queue->begin ();
  for (; it != p_queue->end (); it++)
    {
      if (it->packet == packet)
        {
          p_queue->erase (it);
          r_size--;
          return true;
        }
    }
  return false;
}

void
WifiMacQueue::PushFront (Ptr<const Packet> packet, const WifiMacHeader &hdr)
{
	NS_LOG_FUNCTION(this << hdr.GetAddr1() << hdr.GetAddr2());
  Cleanup ();
  if (r_size == m_maxSize)
    {
      return;
    }
  Time now = Simulator::Now ();
  p_queue->push_front (Item (packet, hdr, now));
  r_size++;
}

uint32_t
WifiMacQueue::GetNPacketsByTidAndAddress (uint8_t tid, WifiMacHeader::AddressType type,
                                          Mac48Address addr)
{
	NS_LOG_FUNCTION(this);
  Cleanup ();
  uint32_t nPackets = 0;
  if (!p_queue->empty ())
    {
      PacketQueueI it;
      for (it = p_queue->begin (); it != p_queue->end (); it++)
        {
          if (GetAddressForPacket (type, it) == addr)
            {
              if (it->hdr.IsQosData () && it->hdr.GetQosTid () == tid)
                {
                  nPackets++;
                }
            }
        }
    }
  return nPackets;
}

Ptr<const Packet>
WifiMacQueue::DequeueFirstAvailable (WifiMacHeader *hdr, Time &timestamp,
                                     const QosBlockedDestinations *blockedPackets)
{
	NS_LOG_FUNCTION(this);
  Cleanup ();
  Ptr<const Packet> packet = 0;
  for (PacketQueueI it = p_queue->begin (); it != p_queue->end (); it++)
    {
      if (!it->hdr.IsQosData ()
          || !blockedPackets->IsBlocked (it->hdr.GetAddr1 (), it->hdr.GetQosTid ()))
        {
          *hdr = it->hdr;
          timestamp = it->tstamp;
          packet = it->packet;
          p_queue->erase (it);
          r_size--;
          return packet;
        }
    }
  return packet;
}

Ptr<const Packet>
WifiMacQueue::PeekFirstAvailable (WifiMacHeader *hdr, Time &timestamp,
                                  const QosBlockedDestinations *blockedPackets)
{
	NS_LOG_FUNCTION(this);
  Cleanup ();
  for (PacketQueueI it = p_queue->begin (); it != p_queue->end (); it++)
    {
      if (!it->hdr.IsQosData ()
          || !blockedPackets->IsBlocked (it->hdr.GetAddr1 (), it->hdr.GetQosTid ()))
        {
          *hdr = it->hdr;
          timestamp = it->tstamp;
          return it->packet;
        }
    }
  return 0;
}

// IoTJ
void *
WifiMacQueue::GetQueue(){
	return static_cast<void*>( &m_queue);
}

bool
WifiMacQueue::PeekFirstTypeData(){
	return false;
}

} // namespace ns3
