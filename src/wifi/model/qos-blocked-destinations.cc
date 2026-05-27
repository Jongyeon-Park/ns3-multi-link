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
 * Author: Mirko Banchi <mk.banchi@gmail.com>
 */
#include "qos-blocked-destinations.h"

namespace ns3 {

QosBlockedDestinations::QosBlockedDestinations ()
	//:m_numOfBlocked(0)
{
}

QosBlockedDestinations::~QosBlockedDestinations ()
{
}

bool
QosBlockedDestinations::IsBlocked (Mac48Address dest, uint8_t tid) const
{
  for (BlockedPacketsCI i = m_blockedQosPackets.begin (); i != m_blockedQosPackets.end (); i++)
    {
      if ( (i->first == dest && i->second == tid) || (i->first == dest && i->second == 255)) // 255 indicates all TID
        {
          return true;
        }
    }
  return false;
}

void
QosBlockedDestinations::Block (Mac48Address dest, uint8_t tid)
{
  if (!IsBlocked (dest, tid))
    {
      m_blockedQosPackets.push_back (std::make_pair (dest, tid));
		//	m_numOfBlocked++;
    }
}

void
QosBlockedDestinations::Unblock (Mac48Address dest, uint8_t tid)
{
  for (BlockedPacketsI i = m_blockedQosPackets.begin (); i != m_blockedQosPackets.end (); i++)
    {
      if (i->first == dest && i->second == tid)
        {
          m_blockedQosPackets.erase (i);
					//m_numOfBlocked --;
          break;
        }
    }
}


// IoTJ
/*
bool
QosBlockedDestinations::AnyBlocked (void){
	if (m_numOfBlocked ==0 ) return false;
	else return true;
}
bool
QoSBlockedDestinations::GetBlocked (Mac48Address & dest, uint8_t & tid){
	for (BlockedPacketsI i = m_blockQosPackets.begin (); i != m_blockedQosPackets.end(); i++)
	{
		if (i->second < Simulator::Now())
		{
			dest = i->first;
			tid = i->second;		
			return true;
		}
	}	
	else return false;
}*/

} // namespace ns3
