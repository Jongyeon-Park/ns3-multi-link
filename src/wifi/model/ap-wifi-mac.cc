/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2006, 2009 INRIA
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
#include "ap-wifi-mac.h"

#include "ns3/assert.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/string.h"
#include "ns3/pointer.h"
#include "ns3/boolean.h"
#include "ns3/double.h"

#include "qos-tag.h"
#include "wifi-phy.h"
#include "dcf-manager.h"
#include "mac-rx-middle.h"
#include "mac-tx-middle.h"
#include "mgt-headers.h"
#include "mac-low.h"
#include "amsdu-subframe-header.h"
#include "msdu-aggregator.h"

#include "multi-link-controller.h"
#include "edca-tag.h"
#include <cmath>

NS_LOG_COMPONENT_DEFINE ("ApWifiMac");

namespace ns3 {

NS_OBJECT_ENSURE_REGISTERED (ApWifiMac);

TypeId
ApWifiMac::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3::ApWifiMac")
    .SetParent<RegularWifiMac> ()
    .AddConstructor<ApWifiMac> ()
    .AddAttribute ("BeaconInterval", "Delay between two beacons",
                   TimeValue (MicroSeconds (102400)),
                   MakeTimeAccessor (&ApWifiMac::GetBeaconInterval,
                                     &ApWifiMac::SetBeaconInterval),
                   MakeTimeChecker ())
    .AddAttribute ("BeaconJitter", "A uniform random variable to cause the initial beacon starting time (after simulation time 0) to be distributed between 0 and the BeaconInterval.",
                   StringValue ("ns3::UniformRandomVariable"),
                   MakePointerAccessor (&ApWifiMac::m_beaconJitter),
                   MakePointerChecker<UniformRandomVariable> ())
    .AddAttribute ("EnableBeaconJitter", "If beacons are enabled, whether to jitter the initial send event.",
                   BooleanValue (false),
                   MakeBooleanAccessor (&ApWifiMac::m_enableBeaconJitter),
                   MakeBooleanChecker ())
    .AddAttribute ("BeaconGeneration", "Whether or not beacons are generated.",
                   BooleanValue (true),
                   MakeBooleanAccessor (&ApWifiMac::SetBeaconGeneration,
                                        &ApWifiMac::GetBeaconGeneration),
                   MakeBooleanChecker ())
    .AddAttribute ("BssColor", "Integer that indicates BSS Color of this packet", UintegerValue (0), MakeUintegerAccessor (&ApWifiMac::SetBssColor, &ApWifiMac::GetBssColor), MakeUintegerChecker<uint8_t>(0, 64))
    .AddAttribute ("ApCtsPower", "TxPower for CTS in dBm", DoubleValue(20), MakeDoubleAccessor(&ApWifiMac::m_apCtsTxPower), MakeDoubleChecker<double>())
    .AddAttribute ("ApTxPower", "TxPower in dBm", DoubleValue(20), MakeDoubleAccessor(&ApWifiMac::m_apTxPower), MakeDoubleChecker<double>())
		// IoTJ
		//.AddAttribute ("MLD", "Multi-link on/off", BooleanValue (false), MakeBooleanAccessor (&ApWifiMac::m_enableMLD), MakeBooleanChecker())
		.AddAttribute ("Approxi", "Apprixiation method", 
										UintegerValue(2), 
										MakeUintegerAccessor(&ApWifiMac::m_approximation), 
										MakeUintegerChecker<uint8_t> (0,64))
		.AddAttribute ("AdditionalCwReward", "Additional CW reward", 
										UintegerValue(0), 
										MakeUintegerAccessor(&ApWifiMac::m_addReward), 
										MakeUintegerChecker<uint8_t> (0,64))

  ;
  return tid;
}

ApWifiMac::ApWifiMac (bool enableMLD):
	RegularWifiMac(enableMLD)
{
  NS_LOG_FUNCTION (this<<m_enableMLD);
	// IoTJ
	if (enableMLD)
		m_beaconDca = CreateObject<MultiLinkDcaTxop>(true);
	else
 	  m_beaconDca = CreateObject<DcaTxop> ();
	
  m_beaconDca->SetAifsn (1);
  m_beaconDca->SetMinCw (0);
  m_beaconDca->SetMaxCw (0);
  m_beaconDca->SetLow (m_low);
  m_beaconDca->SetManager (m_dcfManager);
  m_beaconDca->SetTxMiddle (m_txMiddle);
  // Let the lower layers know that we are acting as an AP.
  SetTypeOfStation (AP);

  m_enableBeaconGeneration = false;
  m_bsscolor = 0;

	proposed_indx = 1; //IoTJ
	
}

ApWifiMac::~ApWifiMac ()
{
  NS_LOG_FUNCTION (this);
}

void
ApWifiMac::DoDispose ()
{
  NS_LOG_FUNCTION (this);
  m_beaconDca = 0;
  m_enableBeaconGeneration = false;
	for(int i = 0 ; i < m_mld_num ; i ++)
  	m_beaconEvent[i].Cancel ();
  RegularWifiMac::DoDispose ();
}

void
ApWifiMac::SetAddress (Mac48Address address)
{
  // As an AP, our MAC address is also the BSSID. Hence we are
  // overriding this function and setting both in our parent class.
  RegularWifiMac::SetAddress (address);
  RegularWifiMac::SetBssid (address);
}

void
ApWifiMac::SetBeaconGeneration (bool enable)
{
  NS_LOG_FUNCTION (this << enable);
  if (!enable)
	{
		for(int i = 0 ; i < m_mld_num ; i ++)
			m_beaconEvent[i].Cancel ();
	}
	else if (enable && !m_enableBeaconGeneration)
	{
		for(int i = 0 ; i < m_mld_num ; i ++)
			m_beaconEvent[i] = Simulator::ScheduleNow (&ApWifiMac::SendOneBeacon, this, i);
	}
  m_enableBeaconGeneration = enable;
}

// IoTJ
bool
ApWifiMac::GetEnableMld() const{
	return m_enableMLD;
}
bool
ApWifiMac::GetBeaconGeneration (void) const
{
  NS_LOG_FUNCTION (this);
  return m_enableBeaconGeneration;
}

Time
ApWifiMac::GetBeaconInterval (void) const
{
  NS_LOG_FUNCTION (this);
  return m_beaconInterval;
}
uint8_t
ApWifiMac::GetBssColor (void) const
{
  return m_bsscolor;
}
void
ApWifiMac::SetBssColor (uint8_t color)
{
  m_bsscolor = color;
}

void
ApWifiMac::SetWifiRemoteStationManager (Ptr<WifiRemoteStationManager> stationManager)
{
  NS_LOG_FUNCTION (this << stationManager);
  m_beaconDca->SetWifiRemoteStationManager (stationManager);
  RegularWifiMac::SetWifiRemoteStationManager (stationManager);
}

void
ApWifiMac::SetLinkUpCallback (Callback<void> linkUp)
{
  NS_LOG_FUNCTION (this << &linkUp);
  RegularWifiMac::SetLinkUpCallback (linkUp);

  // The approach taken here is that, from the point of view of an AP,
  // the link is always up, so we immediately invoke the callback if
  // one is set
  linkUp ();
}

void
ApWifiMac::SetBeaconInterval (Time interval)
{
  NS_LOG_FUNCTION (this << interval);
  if ((interval.GetMicroSeconds () % 1024) != 0)
    {
      NS_LOG_WARN ("beacon interval should be multiple of 1024us (802.11 time unit), see IEEE Std. 802.11-2012");
    }
  m_beaconInterval = interval;
}

void
ApWifiMac::StartBeaconing (void)
{
  NS_LOG_FUNCTION (this);
	for (int i = 0 ; i < m_mld_num; i++)
		SendOneBeacon (i);
}

int64_t
ApWifiMac::AssignStreams (int64_t stream)
{
  NS_LOG_FUNCTION (this << stream);
  m_beaconJitter->SetStream (stream);
  return 1;
}

void
ApWifiMac::ForwardDown (Ptr<const Packet> packet, Mac48Address from,
                        Mac48Address to)
{
  NS_LOG_FUNCTION (this << packet << from << to);
  // If we are not a QoS AP then we definitely want to use AC_BE to
  // transmit the packet. A TID of zero will map to AC_BE (through \c
  // QosUtilsMapTidToAc()), so we use that as our default here.
  uint8_t tid = 0;

  // If we are a QoS AP then we attempt to get a TID for this packet
  if (m_qosSupported)
    {
      tid = QosUtilsGetTidForPacket (packet);
      // Any value greater than 7 is invalid and likely indicates that
      // the packet had no QoS tag, so we revert to zero, which'll
      // mean that AC_BE is used.
      if (tid >= 7)
        {
          tid = 0;
        }
    }

  ForwardDown (packet, from, to, tid);
}

void
ApWifiMac::ForwardDown (Ptr<const Packet> packet, Mac48Address from,
                        Mac48Address to, uint8_t tid)
{
  NS_LOG_FUNCTION (this << packet << from << to << static_cast<uint32_t> (tid));
  WifiMacHeader hdr;

  // For now, an AP that supports QoS does not support non-QoS
  // associations, and vice versa. In future the AP model should
  // support simultaneously associated QoS and non-QoS STAs, at which
  // point there will need to be per-association QoS state maintained
  // by the association state machine, and consulted here.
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

  if (m_qosSupported)
    {
      // Sanity check that the TID is valid
      NS_ASSERT (tid < 8);
		NS_LOG_DEBUG ("CHECK POINT 2"<<m_edca[QosUtilsMapTidToAc(tid)]);
      m_edca[QosUtilsMapTidToAc (tid)]->Queue (packet, hdr);
			NS_LOG_FUNCTION("JYP: Finish");
    }
  else
    {
	NS_LOG_DEBUG ("CHECK POINT 3");
      m_dca->Queue (packet, hdr);
    }
}

void
ApWifiMac::Enqueue (Ptr<const Packet> packet, Mac48Address to, Mac48Address from)
{
  NS_LOG_FUNCTION (this << packet << to << from << m_stationManager->IsAssociated(to));
  if (to.IsBroadcast () || m_stationManager->IsAssociated (to))
    {
      ForwardDown (packet, from, to);
    }
}

void
ApWifiMac::Enqueue (Ptr<const Packet> packet, Mac48Address to)
{
  NS_LOG_FUNCTION (this << packet << to);
  // We're sending this packet with a from address that is our own. We
  // get that address from the lower MAC and make use of the
  // from-spoofing Enqueue() method to avoid duplicated code.
  Enqueue (packet, to, m_low->GetAddress ());
}

bool
ApWifiMac::SupportsSendFrom (void) const
{
  NS_LOG_FUNCTION (this);
  return true;
}

SupportedRates
ApWifiMac::GetSupportedRates (void) const
{
  NS_LOG_FUNCTION (this);
  SupportedRates rates;
  // If it is an HT-AP then add the BSSMembershipSelectorSet 
  // which only includes 127 for HT now. The standard says that the BSSMembershipSelectorSet
  // must have its MSB set to 1 (must be treated as a Basic Rate)
  // Also the standard mentioned that at leat 1 element should be included in the SupportedRates the rest can be in the ExtendedSupportedRates
  if (m_htSupported)
    {
      for (uint32_t i = 0; i < m_phy->GetNBssMembershipSelectors(); i++)
        {
          rates.SetBasicRate(m_phy->GetBssMembershipSelector(i));
        }
    }
  // send the set of supported rates and make sure that we indicate
  // the Basic Rate set in this set of supported rates.
  for (uint32_t i = 0; i < m_phy->GetNModes (); i++)
    {
      WifiMode mode = m_phy->GetMode (i);
      rates.AddSupportedRate (mode.GetDataRate ());
    }
  // set the basic rates
  for (uint32_t j = 0; j < m_stationManager->GetNBasicModes (); j++)
    {
      WifiMode mode = m_stationManager->GetBasicMode (j);
      rates.SetBasicRate (mode.GetDataRate ());
    }
  
  return rates;
}
HtCapabilities
ApWifiMac::GetHtCapabilities (void) const
{
 HtCapabilities capabilities;
 capabilities.SetHtSupported(1);
 capabilities.SetLdpc (m_phy->GetLdpc());
 capabilities.SetShortGuardInterval20 (m_phy->GetGuardInterval());
 capabilities.SetGreenfield (m_phy->GetGreenfield());
 for (uint8_t i =0 ; i < m_phy->GetNMcs();i++)
  {
     capabilities.SetRxMcsBitmask(m_phy->GetMcs(i)); 
  }
 capabilities.SetNRxAntenna(m_phy->GetNumberOfReceiveAntennas()); //11ac: multiple multiple_stream_tx_nss
 capabilities.SetOperationalBandwidth (m_phy->GetOperationalBandwidth()); //802.11ac channel bonding

 return capabilities;
}
void
ApWifiMac::SendProbeResp (Mac48Address to)
{
  NS_LOG_FUNCTION (this << to);
  WifiMacHeader hdr;
  hdr.SetProbeResp ();
  hdr.SetAddr1 (to);
  hdr.SetAddr2 (GetAddress ());
  hdr.SetAddr3 (GetAddress ());
  hdr.SetDsNotFrom ();
  hdr.SetDsNotTo ();
  Ptr<Packet> packet = Create<Packet> ();
  MgtProbeResponseHeader probe;
  probe.SetSsid (GetSsid ());
  probe.SetSupportedRates (GetSupportedRates ());
  probe.SetBeaconIntervalUs (m_beaconInterval.GetMicroSeconds ());
if (m_htSupported)
    {
      probe.SetHtCapabilities (GetHtCapabilities());
      hdr.SetNoOrder();
    }
  packet->AddHeader (probe);

  // The standard is not clear on the correct queue for management
  // frames if we are a QoS AP. The approach taken here is to always
  // use the DCF for these regardless of whether we have a QoS
  // association or not.
  m_dca->Queue (packet, hdr);
}

void
ApWifiMac::SendAssocResp (Mac48Address to, bool success)
{
  NS_LOG_FUNCTION (this << to << success);
  WifiMacHeader hdr;
  hdr.SetAssocResp ();
  hdr.SetAddr1 (to);
  hdr.SetAddr2 (GetAddress ());
  hdr.SetAddr3 (GetAddress ());
  hdr.SetDsNotFrom ();
  hdr.SetDsNotTo ();
  Ptr<Packet> packet = Create<Packet> ();
  MgtAssocResponseHeader assoc;
  StatusCode code;
  if (success)
    {
      code.SetSuccess ();
    }
  else
    {
      code.SetFailure ();
    }
  assoc.SetSupportedRates (GetSupportedRates ());
  assoc.SetStatusCode (code);
  assoc.SetBssColor (GetBssColor());
 if (m_htSupported)
    {
      assoc.SetHtCapabilities (GetHtCapabilities());
      hdr.SetNoOrder();
    }
  packet->AddHeader (assoc);

  // The standard is not clear on the correct queue for management
  // frames if we are a QoS AP. The approach taken here is to always
  // use the DCF for these regardless of whether we have a QoS
  // association or not.
  m_dca->Queue (packet, hdr);
}

void
ApWifiMac::SendOneBeacon (uint8_t indx)
{
  NS_LOG_FUNCTION (this<<GetAddress());
  WifiMacHeader hdr;
  hdr.SetBeacon ();
  hdr.SetAddr1 (Mac48Address::GetBroadcast ());
	//hdr.SetAddr2 (GetAddress ());
	hdr.SetAddr2 (GetAddress (indx));
	hdr.SetAddr3 (GetAddress (indx));
	//hdr.SetAddr3(GetBssid());
  //hdr.SetAddr3 (GetAddress ());
  hdr.SetDsNotFrom ();
  hdr.SetDsNotTo ();
  Ptr<Packet> packet = Create<Packet> ();
  MgtBeaconHeader beacon;
  beacon.SetSsid (GetSsid ());
	if (m_enableMLD) // IoTJ
		m_stationManager = m_low->GetMLow(indx)->GetWifiRemoteStationManager();
  beacon.SetSupportedRates (GetSupportedRates ());
  beacon.SetBeaconIntervalUs (m_beaconInterval.GetMicroSeconds ());
  if (m_htSupported)
    {
      beacon.SetHtCapabilities (GetHtCapabilities());
      hdr.SetNoOrder();
    }
  packet->AddHeader (beacon);

  // The beacon has it's own special queue, so we load it in there
  NS_LOG_DEBUG("send beacon and queue for next tx");
	NS_LOG_DEBUG("BeaconDCA: "<<m_beaconDca->GetDca(0));
	

	// IoTJ
	{
		EdcaTag etag;
		packet->RemovePacketTag(etag);
		//Time temp = m_phy->GetObject<YansWifiPhy>()->m_mldLinkBusy[1];
		int k = proposed_indx;
		proposed_indx ++;
		if (proposed_indx > 21) proposed_indx = 1; 
		{
			uint8_t arr[] ={0,1,4,6};
			for (int i = 0; i < 4; i++  ) { 
				Time temp = m_edca[QosUtilsMapTidToAc(arr[i])]->GetIdleTimeForMLD(k);
				Time temp2 = m_edca[QosUtilsMapTidToAc(arr[i])]->GetIdleTime();
				double w = ((double)temp.GetMicroSeconds())/temp2.GetMicroSeconds();
				if (i == 0 )
					NS_LOG_DEBUG("When send beacon " << m_low->GetMLow(indx)->GetAddress() << " " <<Simulator::Now () 
							//<< " Idle Time " << temp2 << " MLD Time " << temp  
							<< " to: " << static_cast<int>(k) << " ratio " << w 
							<< " New backoff counter: " << static_cast<double>(16*w-1));
				if (temp2!=MicroSeconds(0)){

					double t = (w*(m_edca[QosUtilsMapTidToAc(arr[i])]->GetMinCw()+1)) -
						floor(w*(m_edca[QosUtilsMapTidToAc(arr[i])]->GetMinCw()+1));

					//t = (t+m_w[k])/2;	
				/*	double dif;
					if ( t >  m_w[k]) dif = t-m_w[k];
					else dif = m_w[k]-t;
					
					if dif 
					*/
					switch (m_approximation){
						case 0:
							NS_LOG_DEBUG("Floor");
							if( floor(w*(m_edca[QosUtilsMapTidToAc(arr[i])]->GetMinCw()+1)) > 0 ) 
								etag.Set(k, floor(w*(m_edca[QosUtilsMapTidToAc(arr[i])]->GetMinCw()+1)) - 1);
							else etag.Set(k,0);
							break;
						case 1:
							NS_LOG_DEBUG("Round");
							if( round(w*(m_edca[QosUtilsMapTidToAc(arr[i])]->GetMinCw()+1)) > 0 ) 
								etag.Set(k, round(w*(m_edca[QosUtilsMapTidToAc(arr[i])]->GetMinCw()+1)) - 1);
							else etag.Set(k,0);
							break;
						case 2:
							NS_LOG_DEBUG("Ceil");
							if( ceil(w*(m_edca[QosUtilsMapTidToAc(arr[i])]->GetMinCw()+1)) - m_addReward > 0 ) 
								etag.Set(k, ceil(w*(m_edca[QosUtilsMapTidToAc(arr[i])]->GetMinCw()+1)) - 1 - m_addReward);
							else etag.Set(k,0);
							//etag.Set(k, ceil(w*(m_edca[QosUtilsMapTidToAc(arr[i])]->GetMinCw()+1)) - 1);
							break;
						case 3:
							NS_LOG_DEBUG("Other");
							if ( floor(w*(m_edca[QosUtilsMapTidToAc(arr[i])]->GetMinCw()+1)) > 0)
								etag.Set(k, floor(w*(m_edca[QosUtilsMapTidToAc(arr[i])]->GetMinCw()+1))+ CalCWforVar(t) - 1);
							else etag.Set(k,0);
							break;
					}
			//		etag.Set(k, ceil(w*(m_edca[QosUtilsMapTidToAc(arr[i])]->GetMinCw()+1)) - 1);
							
				}
				else 
					etag.Set(k, m_edca[QosUtilsMapTidToAc(arr[i])]->GetMinCw());
			}
		}
			packet->AddPacketTag(etag);
		}
		if (m_enableMLD)
			m_beaconDca->GetDca(indx)->Queue (packet, hdr);
		else
			m_beaconDca->Queue (packet,hdr);
		m_beaconEvent[indx] = Simulator::Schedule (m_beaconInterval, &ApWifiMac::SendOneBeacon, this, indx);
	}

	void
	ApWifiMac::TxOk (const WifiMacHeader &hdr)
	{
		NS_LOG_FUNCTION (this);
		RegularWifiMac::TxOk (hdr);

		if (hdr.IsAssocResp ()
				&& m_stationManager->IsWaitAssocTxOk (hdr.GetAddr1 ()))
			{
				NS_LOG_DEBUG ("associated with sta=" << hdr.GetAddr1 ());
				m_stationManager->RecordGotAssocTxOk (hdr.GetAddr1 ());
			}
	}

	void
	ApWifiMac::TxFailed (const WifiMacHeader &hdr)
	{
		NS_LOG_FUNCTION (this);
		RegularWifiMac::TxFailed (hdr);

		if (hdr.IsAssocResp ()
				&& m_stationManager->IsWaitAssocTxOk (hdr.GetAddr1 ()))
			{
				NS_LOG_DEBUG ("assoc failed with sta=" << hdr.GetAddr1 ());
				m_stationManager->RecordGotAssocTxFailed (hdr.GetAddr1 ());
			}
	}

	void
	ApWifiMac::Receive (Ptr<Packet> packet, const WifiMacHeader *hdr)
	{
		NS_LOG_FUNCTION (this << packet << hdr);

		Mac48Address from = hdr->GetAddr2 ();

		if (hdr->IsData ())
			{
				Mac48Address bssid = hdr->GetAddr1 ();
				if (!hdr->IsFromDs ()
						&& hdr->IsToDs ()
						&& bssid == GetAddress ()
						&& m_stationManager->IsAssociated (from))
					{
						Mac48Address to = hdr->GetAddr3 ();
						if (to == GetAddress ())
							{
								NS_LOG_DEBUG ("frame for me from=" << from);
								if (hdr->IsQosData ())
									{
										if (hdr->IsQosAmsdu ())
											{
												NS_LOG_DEBUG ("Received A-MSDU from=" << from << ", size=" << packet->GetSize ());
												DeaggregateAmsduAndForward (packet, hdr);
												packet = 0;
											}
										else
											{
												ForwardUp (packet, from, bssid);
											}
									}
								else
									{
										ForwardUp (packet, from, bssid);
									}
							}
						else if (to.IsGroup ()
										 || m_stationManager->IsAssociated (to))
							{
								NS_LOG_DEBUG ("forwarding frame from=" << from << ", to=" << to);
								Ptr<Packet> copy = packet->Copy ();

								// If the frame we are forwarding is of type QoS Data,
								// then we need to preserve the UP in the QoS control
								// header...
								if (hdr->IsQosData ())
									{
										ForwardDown (packet, from, to, hdr->GetQosTid ());
										NS_LOG_FUNCTION ("JYP Check -1");
									}
								else
									{
										ForwardDown (packet, from, to);
										NS_LOG_FUNCTION ("JYP Check -2");
									}
								ForwardUp (copy, from, to);
										NS_LOG_FUNCTION ("JYP Check -3");
							}
						else
							{
								ForwardUp (packet, from, to);
							}
					}
				else if (hdr->IsFromDs ()
								 && hdr->IsToDs ())
					{
						// this is an AP-to-AP frame
						// we ignore for now.
						NotifyRxDrop (packet);
					}
				else
					{
						// we can ignore these frames since
						// they are not targeted at the AP
						NotifyRxDrop (packet);
					}
				return;
			}
		else if (hdr->IsMgt ())
			{
				if (hdr->IsProbeReq ())
					{
						NS_ASSERT (hdr->GetAddr1 ().IsBroadcast ());
						SendProbeResp (from);
						return;
					}
				else if (hdr->GetAddr1 () == GetAddress ())
					{
						if (hdr->IsAssocReq ())
							{
								// first, verify that the the station's supported
								// rate set is compatible with our Basic Rate set
								MgtAssocRequestHeader assocReq;
								packet->RemoveHeader (assocReq);
								SupportedRates rates = assocReq.GetSupportedRates ();
								bool problem = false;
								for (uint32_t i = 0; i < m_stationManager->GetNBasicModes (); i++)
									{
										WifiMode mode = m_stationManager->GetBasicMode (i);
										if (!rates.IsSupportedRate (mode.GetDataRate ()))
											{
												problem = true;
												break;
											}
									}
								 if (m_htSupported)
											{//check that the STA supports all MCSs in Basic MCS Set
												HtCapabilities htcapabilities = assocReq.GetHtCapabilities ();
												for (uint32_t i = 0; i < m_stationManager->GetNBasicMcs (); i++)
													{
														uint8_t mcs = m_stationManager->GetBasicMcs (i);
														if (!htcapabilities.IsSupportedMcs (mcs))
															{
																problem = true;
																break;
															}
													 }
												
											 }
								if (problem)
									{
										NS_LOG_UNCOND("ERROR");
										// one of the Basic Rate set mode is not
										// supported by the station. So, we return an assoc
										// response with an error status.
										SendAssocResp (hdr->GetAddr2 (), false);
									}
								else
									{
										// station supports all rates in Basic Rate Set.
										// record all its supported modes in its associated WifiRemoteStation
										for (uint32_t j = 0; j < m_phy->GetNModes (); j++)
											{
												WifiMode mode = m_phy->GetMode (j);
												if (rates.IsSupportedRate (mode.GetDataRate ()))
													{
														m_stationManager->AddSupportedMode (from, mode);
													}
											}
										 if (m_htSupported)
											{
												HtCapabilities htcapabilities = assocReq.GetHtCapabilities ();
												m_stationManager->AddStationHtCapabilities (from,htcapabilities);
												for (uint32_t j = 0; j < m_phy->GetNMcs (); j++)
												 {
													 uint8_t mcs = m_phy->GetMcs (j);
													 if (htcapabilities.IsSupportedMcs (mcs))
														 {
															 m_stationManager->AddSupportedMcs (from, mcs);
														 }
													}
											 }
										m_stationManager->RecordWaitAssocTxOk (from);
										// send assoc response with success status.
										SendAssocResp (hdr->GetAddr2 (), true);
									}
								return;
							}
						else if (hdr->IsDisassociation ())
							{
								m_stationManager->RecordDisassociated (from);
								NS_ASSERT(false); // IoTJ: disassociation mechanism for MLD is needed
								return;
							}
					}
			}

		// Invoke the receive handler of our parent class to deal with any
		// other frames. Specifically, this will handle Block Ack-related
		// Management Action frames.
		RegularWifiMac::Receive (packet, hdr);
	}

	void
	ApWifiMac::DeaggregateAmsduAndForward (Ptr<Packet> aggregatedPacket,
																				 const WifiMacHeader *hdr)
	{
		NS_LOG_FUNCTION (this << aggregatedPacket << hdr);
		MsduAggregator::DeaggregatedMsdus packets =
			MsduAggregator::Deaggregate (aggregatedPacket);

		for (MsduAggregator::DeaggregatedMsdusCI i = packets.begin ();
				 i != packets.end (); ++i)
			{
				if ((*i).second.GetDestinationAddr () == GetAddress ())
					{
						ForwardUp ((*i).first, (*i).second.GetSourceAddr (),
											 (*i).second.GetDestinationAddr ());
					}
				else
					{
						Mac48Address from = (*i).second.GetSourceAddr ();
						Mac48Address to = (*i).second.GetDestinationAddr ();
						NS_LOG_DEBUG ("forwarding QoS frame from=" << from << ", to=" << to);
						ForwardDown ((*i).first, from, to, hdr->GetQosTid ());
					}
			}
	}

	void
	ApWifiMac::DoInitialize (void)
	{
		NS_LOG_FUNCTION (this);
		m_beaconDca->Initialize ();
		for(int i = 0 ; i < m_mld_num ; i ++)
			m_beaconEvent[i].Cancel ();
		if (m_enableBeaconGeneration)
			{
				if (m_enableBeaconJitter)
					{
						//int64_t jitter = m_beaconJitter->GetValue (0, m_beaconInterval.GetMicroSeconds ());
						// IoTJ

						for(int i = 0 ; i < m_mld_num ; i ++){
							int64_t jitter = m_beaconJitter->GetValue (0, m_beaconInterval.GetMicroSeconds ());
							NS_LOG_DEBUG ("Scheduling initial beacon for access point " << GetAddress() << " at time " << jitter << " microseconds");
							m_beaconEvent[i] = Simulator::Schedule (MicroSeconds (jitter), &ApWifiMac::SendOneBeacon, this, i );
						}
					}
				else
				{
					NS_LOG_DEBUG ("Scheduling initial beacon for access point " << GetAddress() << " at time 0");
					// IoTJ 
					for(int i = 0 ; i < m_mld_num ; i ++)
						m_beaconEvent[i] = Simulator::ScheduleNow (&ApWifiMac::SendOneBeacon, this, i );
				}
			}
		RegularWifiMac::DoInitialize ();
		m_phy->SetBssColor(GetBssColor());
		m_phy->SetTxPowerEnd(m_apTxPower);
		m_phy->SetTxPowerStart(m_apTxPower);
		m_phy->SetTxGain(0);
		m_phy->SetRxGain(0);
		NS_LOG_FUNCTION("END");
	}

	void
	ApWifiMac::SetNumMLD(uint8_t num){
		NS_LOG_FUNCTION(this<< static_cast<int>(num));
		for (int i = num; i < m_mld_num; i++)
				m_beaconEvent[i].Cancel ();
		m_beaconDca->SetNumMLD(num);
		RegularWifiMac::SetNumMLD(num);
	}

uint8_t
ApWifiMac::CalCWforVar ( double cw){
	double w = cw - ceil(cw);
	uint8_t up = 1;//(uint8_t)ceil(cw);
	uint8_t down = 0;//(uint8_t)floor(cw);
	double ref = (double)(Simulator::Now().GetSeconds())/5 - (uint8_t)(Simulator::Now().GetSeconds()/5);

	if ( w < 0.1)
		return down;
	else if ( w < 0.3){
		if ( ref < 2 ) return down;
		else return up;
	}	else if ( w < 0.5){
		if ( ref < 4 ) return down;
		else return up;
	}	else if ( w < 0.7){
		if ( ref < 6 ) return down;
		else return up;
	}	else if ( w < 0.9){
		if ( ref < 8 ) return down;
		else return up;
	}else
		return up;
}


	} // namespace ns3
