/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2005,2006 INRIA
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
 * Author: Ghada Badawy <gbadawy@gmail.com>
 */

#include "yans-wifi-phy.h"
#include "yans-wifi-channel.h"
#include "wifi-mode.h"
#include "wifi-preamble.h"
#include "wifi-phy-state-helper.h"
#include "error-rate-model.h"
#include "ns3/simulator.h"
#include "ns3/packet.h"
#include "ns3/assert.h"
#include "ns3/log.h"
#include "ns3/double.h"
#include "ns3/uinteger.h"
#include "ns3/enum.h"
#include "ns3/pointer.h"
#include "ns3/net-device.h"
#include "ns3/trace-source-accessor.h"
#include "ns3/boolean.h"
#include <cmath>
#include "ns3/bsscolor-tag.h"

#include "ns3/ampdu-tag.h"
#include "ampdu-mpdu-delimiter.h"
#include "ns3/error-free-tag.h"
#include "wifi-bonding.h"
#include "ns3/duplicate-tag.h"
#include "ns3/string.h" //11ac: vht_standard

#include "dcf-manager.h"
#include "addr-tag.h" 
#include "standard-tag.h"
#include "ns3/propagation-loss-model.h"

#define NS_LOG_0406(__ARGS__) NS_LOG_DEBUG(__ARGS__)

NS_LOG_COMPONENT_DEFINE ("YansWifiPhy");

namespace ns3 {

NS_OBJECT_ENSURE_REGISTERED (YansWifiPhy);

TypeId
YansWifiPhy::GetTypeId (void)
{
	static TypeId tid = TypeId ("ns3::YansWifiPhy")
		.SetParent<WifiPhy> ()
		.AddConstructor<YansWifiPhy> ()
		.AddAttribute ("EnergyDetectionThreshold",
				"The energy of a received signal should be higher than "
				"this threshold (dbm) to allow the PHY layer to detect the signal.",
				DoubleValue (-72.0),
				//DoubleValue (-96.0),
				MakeDoubleAccessor (&YansWifiPhy::SetEdThreshold,
					&YansWifiPhy::GetEdThreshold),
				MakeDoubleChecker<double> ())
		.AddAttribute ("CcaMode1Threshold",
				"The energy of a received signal should be higher than "
				"this threshold (dbm) to allow the PHY layer to declare CCA BUSY state",
				DoubleValue (-82.0),
				//DoubleValue (-99.0),
				MakeDoubleAccessor (&YansWifiPhy::SetCcaMode1Threshold,
					&YansWifiPhy::GetCcaMode1Threshold),
				MakeDoubleChecker<double> ())
		.AddAttribute ("TxGain",
				"Transmission gain (dB).",
				DoubleValue (1.0),
				MakeDoubleAccessor (&YansWifiPhy::SetTxGain,
					&YansWifiPhy::GetTxGain),
				MakeDoubleChecker<double> ())
		.AddAttribute ("RxGain",
				"Reception gain (dB).",
				DoubleValue (1.0),
				MakeDoubleAccessor (&YansWifiPhy::SetRxGain,
					&YansWifiPhy::GetRxGain),
				MakeDoubleChecker<double> ())
		.AddAttribute ("TxPowerLevels",
				"Number of transmission power levels available between "
				"TxPowerStart and TxPowerEnd included.",
				UintegerValue (1),
				MakeUintegerAccessor (&YansWifiPhy::m_nTxPower),
				MakeUintegerChecker<uint32_t> ())
		.AddAttribute ("TxPowerEnd",
				"Maximum available transmission level (dbm).",
				DoubleValue (15),
				MakeDoubleAccessor (&YansWifiPhy::SetTxPowerEnd,
					&YansWifiPhy::GetTxPowerEnd),
				MakeDoubleChecker<double> ())
		.AddAttribute ("TxPowerStart",
				"Minimum available transmission level (dbm).",
				DoubleValue (15),
				MakeDoubleAccessor (&YansWifiPhy::SetTxPowerStart,
					&YansWifiPhy::GetTxPowerStart),
				MakeDoubleChecker<double> ())
		.AddAttribute ("CtsTxPower",
				"Transmission level for CTS (dbm).",
				DoubleValue (15),
				MakeDoubleAccessor (&YansWifiPhy::SetCtsTxPower),
				MakeDoubleChecker<double> ())
		.AddAttribute ("RxNoiseFigure",
				"Loss (dB) in the Signal-to-Noise-Ratio due to non-idealities in the receiver."
				" According to Wikipedia (http://en.wikipedia.org/wiki/Noise_figure), this is "
				"\"the difference in decibels (dB) between"
				" the noise output of the actual receiver to the noise output of an "
				" ideal receiver with the same overall gain and bandwidth when the receivers "
				" are connected to sources at the standard noise temperature T0 (usually 290 K)\"."
				" For",
				DoubleValue (7),
				MakeDoubleAccessor (&YansWifiPhy::SetRxNoiseFigure,
					&YansWifiPhy::GetRxNoiseFigure),
				MakeDoubleChecker<double> ())
		.AddAttribute ("PPSINRmodel",
				"PPSINR model with pSINR and iSINR.",
				BooleanValue(true),
				MakeBooleanAccessor(&YansWifiPhy::SetPPSINRmodel),
				MakeBooleanChecker())
    .AddAttribute ("State", "The state of the PHY layer",
		                   PointerValue (),
		                   MakePointerAccessor (&YansWifiPhy::GetPrimaryState),
		                   MakePointerChecker<WifiPhyStateHelper> ())
		// For logging
		.AddAttribute ("DcfLog", "Trace for DcfManager",
											PointerValue(),
											MakePointerAccessor (&WifiPhy::GetDcfLog),
											MakePointerChecker<DcfLog> ())
		.AddAttribute ("ChannelSwitchDelay",
				"Delay between two short frames transmitted on different frequencies.",
				TimeValue (MicroSeconds (250)),
				MakeTimeAccessor (&YansWifiPhy::m_channelSwitchDelay),
				MakeTimeChecker ())
		//802.11ac channel bonding 
		.AddAttribute ("ChannelWidth",
				"Channel bonding width",
				UintegerValue (20),
				MakeUintegerAccessor (&YansWifiPhy::SetOperationalBandwidth,
					&YansWifiPhy::GetOperationalBandwidth),
				MakeUintegerChecker<uint16_t> ())
		.AddAttribute ("DynamicAccess",
				"dynamic access",
				UintegerValue (0),
				MakeUintegerAccessor (&YansWifiPhy::SetDynamicAccess,
					&YansWifiPhy::GetDynamicAccess),
				MakeUintegerChecker<uint16_t> ())
		////////////////////
		.AddAttribute ("ChannelNumber",
				"Channel center frequency = Channel starting frequency + 5 MHz * nch",
				UintegerValue (36),
				MakeUintegerAccessor (&YansWifiPhy::SetChannelNumber,
					&YansWifiPhy::GetChannelNumber),
				MakeUintegerChecker<uint16_t> ())
		.AddAttribute ("Frequency", "The operating frequency.",
				UintegerValue (2407),
				MakeUintegerAccessor (&YansWifiPhy::GetFrequency,
					&YansWifiPhy::SetFrequency),
				MakeUintegerChecker<uint32_t> ())
		.AddAttribute ("Transmitters", "The number of transmitters.",
				UintegerValue (1),
				MakeUintegerAccessor (&YansWifiPhy::GetNumberOfTransmitAntennas,
					&YansWifiPhy::SetNumberOfTransmitAntennas),
				MakeUintegerChecker<uint32_t> ())
		.AddAttribute ("Receivers", "The number of recievers.",
				UintegerValue (1),
				MakeUintegerAccessor (&YansWifiPhy::GetNumberOfReceiveAntennas,
					&YansWifiPhy::SetNumberOfReceiveAntennas),
				MakeUintegerChecker<uint32_t> ())
		.AddAttribute ("ShortGuardEnabled", "Whether or not short guard interval is enabled.",
				BooleanValue (false),
				MakeBooleanAccessor (&YansWifiPhy::GetGuardInterval,
					&YansWifiPhy::SetGuardInterval),
				MakeBooleanChecker ())
		.AddAttribute ("LdpcEnabled", "Whether or not LDPC is enabled.",
				BooleanValue (false),
				MakeBooleanAccessor (&YansWifiPhy::GetLdpc,
					&YansWifiPhy::SetLdpc),
				MakeBooleanChecker ())
		.AddAttribute ("STBCEnabled", "Whether or not STBC is enabled.",
				BooleanValue (false),
				MakeBooleanAccessor (&YansWifiPhy::GetStbc,
					&YansWifiPhy::SetStbc),
				MakeBooleanChecker ())
		.AddAttribute ("GreenfieldEnabled", "Whether or not STBC is enabled.",
				BooleanValue (false),
				MakeBooleanAccessor (&YansWifiPhy::GetGreenfield,
					&YansWifiPhy::SetGreenfield),
				MakeBooleanChecker ())
		.AddAttribute ("ChannelBonding", "Whether 20MHz or 40MHz.",
				BooleanValue (false),
				MakeBooleanAccessor (&YansWifiPhy::GetChannelBonding,
					&YansWifiPhy::SetChannelBonding),
				MakeBooleanChecker ())
		.AddAttribute ("SecondCaptureCapability", "Whether or not second-capture effect is capable.",  //11ac: second_capture 
				BooleanValue (true),
				MakeBooleanAccessor (&YansWifiPhy::m_secondCaptureCapability),
				MakeBooleanChecker ())               
		.AddAttribute ("IgnoreAck",
				"NOT prohibited for ACK",
				BooleanValue (false),
				MakeBooleanAccessor (&YansWifiPhy::m_ignoreAck),
				MakeBooleanChecker ())
		.AddAttribute ("RtsCtsThreshold",
				"RtsCtsThreshold",
				UintegerValue (10000000),
				MakeUintegerAccessor (&YansWifiPhy::m_rtsCtsThreshold),
				MakeUintegerChecker<uint32_t> ())
		// Multi-link operations
		.AddAttribute("LinkIndex",
				"Link index for multi link device",
				UintegerValue(0),
				MakeUintegerAccessor(&YansWifiPhy::m_link_indx),
				MakeUintegerChecker<uint8_t> ())
		.AddTraceSource ("TxTime",
				"transmit duration",
				MakeTraceSourceAccessor (&YansWifiPhy::m_txTime))
		.AddTraceSource ("RealTimeThpt",
				"Throughput during 1 sec",
				MakeTraceSourceAccessor (&YansWifiPhy::m_thptLog))
		.AddAttribute ("RxDropType",
				"Rx early terminate",
				UintegerValue (1), // 0 -> none 1->ideal 2->WCNC
				MakeUintegerAccessor (&YansWifiPhy::m_earlyT_type) ,
				MakeUintegerChecker<uint8_t> ())
		.AddAttribute ("MediumSyncLossTx",
				"Tx during medium sync. loss",
				BooleanValue (false), 	
				MakeBooleanAccessor (&YansWifiPhy::m_mslTxOn) ,
				MakeBooleanChecker ())
		.AddAttribute("OppTx",
				"Opportunisitc ML-TX", 
				BooleanValue(false),
				MakeBooleanAccessor (&YansWifiPhy::m_oppTx) ,
				MakeBooleanChecker ())
		.AddAttribute("AlwaysMLTx",
				"Always ML-TX", 
				BooleanValue(false),
				MakeBooleanAccessor (&YansWifiPhy::m_alwaysMLTx) ,
				MakeBooleanChecker ())
		;
	return tid;
}

YansWifiPhy::YansWifiPhy ()
	:  m_channelNumber (36),
	m_secondary20 (40),
	m_currentWidth(20),
	m_endRxEvent (),
	m_channelStartingFrequency (0),
	m_non_str(false), // MLO
	m_earlyTxOn(false), // MLO
	m_mldOn(false) // MLO
{
	NS_LOG_FUNCTION (this);
	m_random = CreateObject<UniformRandomVariable> ();
	for(int j = 0; j < 2; j++)
		m_state[j] = CreateObject<WifiPhyStateHelper> ();

	for(int j=0; j<64; j++) {
		m_subframeErr[j] = false;
	}
	memset(&m_logCollision, 0 , sizeof (uint32_t)*32);

	memset(&m_prevSet, false , sizeof (bool)*64); 
	memset(&m_firstDecodedMpdu, 0, sizeof(uint32_t)*128);
	/* 5 -> none (Reselct backoff) | 6 -> (3 + reselect backoff)  */
	m_print=false;

	m_fromMslTx=false;
	m_fromMslTxNum=0;
	m_fromMslSeq=0;

	m_totalTxInterval = Seconds(0);
	m_lastTxTime = Seconds(0);
	m_totalTxNum = 0;

	m_endPreamblePassing=Seconds(0);
	
	m_forceToTransmitTime=Seconds(0);

	m_blockOtherLinkTx = Seconds(0); //
}

YansWifiPhy::~YansWifiPhy ()
{
	NS_LOG_FUNCTION (this);
}

void
YansWifiPhy::DoDispose (void)
{
	NS_LOG_FUNCTION (this);
	m_channel = 0;
	m_deviceRateSet.clear ();
	m_deviceMcsSet.clear();
	m_device = 0;
	m_mobility = 0;
	for(int j = 0; j < 2; j++)
		m_state[j] = 0;
}

void
YansWifiPhy::ConfigureStandard (enum WifiPhyStandard standard)
{
	NS_LOG_FUNCTION (this << standard);
	switch (standard)
	{
		case WIFI_PHY_STANDARD_80211a:
			Configure80211a ();
			break;
		case WIFI_PHY_STANDARD_80211b:
			Configure80211b ();
			break;
		case WIFI_PHY_STANDARD_80211g:
			Configure80211g ();
			break;
		case WIFI_PHY_STANDARD_80211_10MHZ:
			Configure80211_10Mhz ();
			break;
		case WIFI_PHY_STANDARD_80211_5MHZ:
			Configure80211_5Mhz ();
			break;
		case WIFI_PHY_STANDARD_holland:
			ConfigureHolland ();
			break;
		case WIFI_PHY_STANDARD_80211n_2_4GHZ:
			m_channelStartingFrequency=2407;
			Configure80211n ();
			break;
		case WIFI_PHY_STANDARD_80211n_5GHZ:
			m_channelStartingFrequency=5e3;
			Configure80211n ();
			break;
			//11ac: vht_standard	
		case WIFI_PHY_STANDARD_80211ac:
			Configure80211ac ();
			break;

		default:
			NS_ASSERT (false);
			break;
	}
}


void
YansWifiPhy::SetRxNoiseFigure (double noiseFigureDb)
{
	NS_LOG_FUNCTION (this << noiseFigureDb);
	//802.11ac channel bonding
	m_interference[0].SetNoiseFigure (DbToRatio (noiseFigureDb));
	m_interference[1].SetNoiseFigure (DbToRatio (noiseFigureDb));
}
void
YansWifiPhy::SetPPSINRmodel (bool set)
{
	m_interference[0].SetPPSINRmodel (set);
	m_interference[1].SetPPSINRmodel (set);
}
void
YansWifiPhy::SetTxPowerStart (double start)
{
	NS_LOG_FUNCTION (this << start);
	m_txPowerBaseDbm = start;
}
void
YansWifiPhy::SetTxPowerEnd (double end)
{
	NS_LOG_FUNCTION (this << end);
	m_txPowerEndDbm = end;
}
void
YansWifiPhy::SetCtsTxPower (double power)
{
	m_ctsTxPower = power;
}
void
YansWifiPhy::SetNTxPower (uint32_t n)
{
	NS_LOG_FUNCTION (this << n);
	m_nTxPower = n;
}
void
YansWifiPhy::SetTxGain (double gain)
{
	NS_LOG_FUNCTION (this << gain);
	m_txGainDb = gain;
}
void
YansWifiPhy::SetRxGain (double gain)
{
	NS_LOG_FUNCTION (this << gain);
	m_rxGainDb = gain;
}
void
YansWifiPhy::SetEdThreshold (double threshold)
{
	NS_LOG_FUNCTION (this << threshold);
	m_edThresholdW = DbmToW (threshold);
}
void
YansWifiPhy::SetCcaMode1Threshold (double threshold)
{
	NS_LOG_FUNCTION (this << threshold);
	m_ccaMode1ThresholdW = DbmToW (threshold);
}
void
YansWifiPhy::SetErrorRateModel (Ptr<ErrorRateModel> rate)
{
	//802.11ac channel bonding
	m_interference[0].SetErrorRateModel (rate);
	m_interference[1].SetErrorRateModel (rate);
}
void
YansWifiPhy::SetDevice (Ptr<Object> device)
{
	m_device = device;
}
void
YansWifiPhy::SetMobility (Ptr<Object> mobility)
{
	m_mobility = mobility;
}

double
YansWifiPhy::GetRxNoiseFigure (void) const
{
	return RatioToDb (m_interference[0].GetNoiseFigure ());
}
double
YansWifiPhy::GetTxPowerStart (void) const
{
	return m_txPowerBaseDbm;
}
double
YansWifiPhy::GetTxPowerEnd (void) const
{
	return m_txPowerEndDbm;
}
double
YansWifiPhy::GetTxGain (void) const
{
	return m_txGainDb;
}
double
YansWifiPhy::GetRxGain (void) const
{
	return m_rxGainDb;
}

bool
YansWifiPhy::GetSubframeErr(uint32_t i) const
{
	return m_subframeErr[i];
}
uint32_t
YansWifiPhy::GetRtsCtsThreshold(void)
{
	return m_rtsCtsThreshold;
}
double
YansWifiPhy::GetEdThreshold (void) const
{
	return WToDbm (m_edThresholdW);
}

double
YansWifiPhy::GetCcaMode1Threshold (void) const
{
	return WToDbm (m_ccaMode1ThresholdW);
}

Ptr<ErrorRateModel>
YansWifiPhy::GetErrorRateModel (void) const
{
	return m_interference[0].GetErrorRateModel ();
}
Ptr<Object>
YansWifiPhy::GetDevice (void) const
{
	return m_device;
}
Ptr<Object>
YansWifiPhy::GetMobility (void)
{
	return m_mobility;
}

InterferenceHelper
YansWifiPhy::GetInterferenceHelper(void)
{
	return m_interference[0];
}
double
YansWifiPhy::CalculateSnr (WifiMode txMode, double ber) const
{
	return m_interference[0].GetErrorRateModel ()->CalculateSnr (txMode, ber);
}

Ptr<WifiChannel>
YansWifiPhy::GetChannel (void) const
{
	return m_channel;
}
void
YansWifiPhy::SetChannel (Ptr<YansWifiChannel> channel)
{
	m_channel = channel;
	m_channel->Add (this);
}
//802.11ac channel bonding
DynamicAccessFlag
YansWifiPhy::RestartBackoff (uint16_t bw) const
{
	bool s20 = false;

	if(m_state[1]->GetState() == YansWifiPhy::IDLE)
	{
		s20 = m_state[1]->IdleForPifs();
	}

	NS_LOG_DEBUG(Simulator::Now() << " bandwidth=" << bw <<
			" 1" << s20);

	if(bw==20)
		return PRIMARY_20;
	else if(bw==40 && s20)
		return SECONDARY_20_IDLE;
	else if(bw==40 && !s20)
		return PRIMARY_20;
	else
		return PRIMARY_20;
}

Ptr<WifiPhyStateHelper> 
YansWifiPhy::GetPrimaryState(void) const
{
	return m_state[0];
}
void
YansWifiPhy::SetCurrentWidth(uint16_t ncw)
{
	m_currentWidth = ncw;
	return;
}
uint16_t
YansWifiPhy::GetCurrentWidth(void) const
{
	return m_currentWidth;
}
void
YansWifiPhy::SetOperationalBandwidth(uint16_t ncw)
{
	m_operationalBandwidth = ncw;
	return;
}
void
YansWifiPhy::SetDynamicAccess(uint16_t da)
{
	m_da = da;
	return;
}
uint16_t
YansWifiPhy::GetOperationalBandwidth (void) const
{
	return m_operationalBandwidth;
}
uint16_t
YansWifiPhy::GetDynamicAccess (void) const
{
	return m_da;
}
enum ChannelBonding
YansWifiPhy::OverlapCheck(uint16_t rxCh, uint16_t rxBw, uint16_t rxS20)
{
	uint16_t curCh = GetChannelNumber();
	uint16_t curBw = GetCurrentWidth();

	////////operationg channel with of rx side

	if(curBw == 20)
	{
		if(rxCh == curCh)
			return RECV_OCC_20;
		else if(rxS20 == curCh)
			return NOCC_SECONDARY_20;
		else
			return DIFF_CHANNEL;
	}
	else if(curBw == 40 && rxBw == 20)
	{
		if(rxCh == curCh || rxS20 == curCh)
			return NO_RECV_OCC_20_40;
		else
			return DIFF_CHANNEL;
	}
	else if(curBw == 40 && rxBw > 20)
	{
		if(rxCh == curCh || rxS20 == curCh)
			return RECV_OCC_40;
		else
			return DIFF_CHANNEL;
	}
	else
	{
		NS_LOG_DEBUG("current channel width seems to be wrong!");
		NS_ASSERT(false);
		return DIFF_CHANNEL;
	}
}
	/////////////////////////////////////////////

void
YansWifiPhy::SetChannelNumber (uint16_t nch)
{
	// set channel --> considered at mld
	int j = 0;
	if (Simulator::Now () == Seconds (0))
	{
		// this is not channel switch, this is initialization
		NS_LOG_DEBUG ("start at channel " << nch);
		m_channelNumber = nch;
		switch (nch)
		{
			case 36:
			case 52:
			case 100:
			case 116:
			case 149:
				m_secondary20 = nch + 4;
				break;
			case 40:
			case 56:
			case 104:
			case 120:
			case 153:
				m_secondary20 = nch - 4;
				break;
			case 44:
			case 60:
			case 108:
			case 124:
			case 157:
				m_secondary20 = nch + 4;
				break;
			case 48:
			case 64:
			case 112:
			case 128:
			case 161:
				m_secondary20 = nch - 4;
				break;
			default:
				NS_ASSERT (false);
				break;
		}
		NS_LOG_DEBUG ("primary channel: " << nch << ", secondary: " <<
				m_secondary20);
		return;
	}

	NS_ASSERT (!IsStateSwitching ());
	switch (m_state[0]->GetState ())
	{
		case YansWifiPhy::RX:
			NS_LOG_DEBUG ("drop packet because of channel switching while reception");
			m_endRxEvent.Cancel ();
			goto switchChannel;
			break;
		case YansWifiPhy::TX:
			NS_LOG_DEBUG ("channel switching postponed until end of current transmission");
			Simulator::Schedule (GetDelayUntilIdle (), &YansWifiPhy::SetChannelNumber, this, nch);
			break;
		case YansWifiPhy::CCA_BUSY:
		case YansWifiPhy::IDLE:
			goto switchChannel;
			break;
		case YansWifiPhy::SLEEP:
			NS_LOG_DEBUG ("channel switching ignored in sleep mode");
			break;
		default:
			NS_ASSERT (false);
			break;
	}

	return;

switchChannel:

	NS_LOG_DEBUG ("switching channel " << m_channelNumber << " -> " << nch);
	m_state[0]->SwitchToChannelSwitching (m_channelSwitchDelay);
	m_state[1]->SwitchToChannelSwitching (m_channelSwitchDelay);

	for (j=0; j<2; j++)
		m_interference[j].EraseEvents ();
	/*
	 * Needed here to be able to correctly sensed the medium for the first
	 * time after the switching. The actual switching is not performed until
	 * after m_channelSwitchDelay. Packets received during the switching
	 * state are added to the event list and are employed later to figure
	 * out the state of the medium after the switching.
	 */
	m_channelNumber = nch;
	switch (nch)
	{
		case 36:
		case 52:
		case 100:
		case 116:
		case 149:
			m_secondary20 = nch + 4;
			break;
		case 40:
		case 56:
		case 104:
		case 120:
		case 153:
			m_secondary20 = nch - 4;
			break;
		case 44:
		case 60:
		case 108:
		case 124:
		case 157:
			m_secondary20 = nch + 4;
			break;
		case 48:
		case 64:
		case 112:
		case 128:
		case 161:
			m_secondary20 = nch - 4;
			break;
		default:
			NS_ASSERT (false);
			break;
	}
	NS_LOG_DEBUG ("switch channel ==> primary channel: " << nch << ", secondary: " <<
			m_secondary20);
}

uint16_t
YansWifiPhy::GetChannelNumberS20 () const
{
	return m_secondary20;
}


uint16_t
YansWifiPhy::GetChannelNumber () const
{
	return m_channelNumber;
}

double
YansWifiPhy::GetChannelFrequencyMhz () const
{
	return m_channelStartingFrequency + 5 * GetChannelNumber ();
}

void
YansWifiPhy::SetSleepMode (void)
{
	NS_LOG_FUNCTION (this);
	switch (m_state[0]->GetState ())
	{
		case YansWifiPhy::TX:
			NS_LOG_DEBUG ("setting sleep mode postponed until end of current transmission");
			Simulator::Schedule (GetDelayUntilIdle (), &YansWifiPhy::SetSleepMode, this);
			break;
		case YansWifiPhy::RX:
			NS_LOG_DEBUG ("setting sleep mode postponed until end of current reception");
			Simulator::Schedule (GetDelayUntilIdle (), &YansWifiPhy::SetSleepMode, this);
			break;
		case YansWifiPhy::SWITCHING:
			NS_LOG_DEBUG ("setting sleep mode postponed until end of channel switching");
			Simulator::Schedule (GetDelayUntilIdle (), &YansWifiPhy::SetSleepMode, this);
			break;
		case YansWifiPhy::CCA_BUSY:
		case YansWifiPhy::IDLE:
			NS_LOG_DEBUG ("setting sleep mode");
			m_state[0]->SwitchToSleep ();
			m_state[1]->SwitchToSleep ();
			break;
		case YansWifiPhy::SLEEP:
			NS_LOG_DEBUG ("already in sleep mode");
			break;
		default:
			NS_ASSERT (false);
			break;
	}
}

void
YansWifiPhy::ResumeFromSleep (void)
{
	NS_LOG_FUNCTION (this);
	switch (m_state[0]->GetState ())
	{
		case YansWifiPhy::TX:
		case YansWifiPhy::RX:
		case YansWifiPhy::IDLE:
		case YansWifiPhy::CCA_BUSY:
		case YansWifiPhy::SWITCHING:
			NS_LOG_DEBUG ("not in sleep mode, there is nothing to resume");
			break;
		case YansWifiPhy::OTHER_TX: // IoTJ
		case YansWifiPhy::SLEEP:
			{
			NS_LOG_DEBUG ("resuming from sleep mode");
			Time delayUntilCcaEnd = m_interference[0].GetEnergyDuration (m_ccaMode1ThresholdW);
			m_state[0]->SwitchFromSleep (delayUntilCcaEnd);
			m_state[1]->SwitchFromSleep (delayUntilCcaEnd);
			break;
			}
		default: // IoTJ
			NS_ASSERT(false);
			break;
	}
}

void
YansWifiPhy::SetReceiveOkCallback (RxOkCallback callback)
{
	m_state[0]->SetReceiveOkCallback (callback);
}
void
YansWifiPhy::SetReceiveErrorCallback (RxErrorCallback callback)
{
	m_state[0]->SetReceiveErrorCallback (callback);
}

void
YansWifiPhy::StartReceivePacket (Ptr<Packet> packet,
		double rxPowerDbm,
		WifiTxVector txVector,
		enum WifiPreamble preamble,
		enum ChannelBonding ch)
{
	NS_LOG_0406("Start Receive packet " << this << " " <<GetMacLow()->GetAddress() << "\t"<< Simulator::Now()<< " " << static_cast<int>(m_link_indx)
			<< "  "<< packet);
	NS_LOG_FUNCTION (this << packet << rxPowerDbm << txVector.GetMode() << preamble << ch << rxPowerDbm);
	
	rxPowerDbm += m_rxGainDb;
	double rxPowerW = DbmToW (rxPowerDbm);
	Time rxDuration = CalculateTxDuration (packet->GetSize (), txVector, preamble);
	WifiMode txMode = txVector.GetMode();

	NS_LOG_DEBUG("Rx dur=" << rxDuration);

	double firstduration = GetPlcpPreambleDurationMicroSeconds(txMode, preamble) + GetPlcpHeaderDurationMicroSeconds(txMode, preamble) + GetPlcpHtSigHeaderDurationMicroSeconds(txMode, preamble);
	Time headerDuration = MicroSeconds(firstduration);

	
	double realRxPowerDbm = rxPowerDbm;
	double realRxPowerW = rxPowerW;
	uint8_t nss = txVector.GetNss();
	if (nss == 1){
		std::complex<double> **ch = new std::complex<double> *[nss];
		for (int i=0;i<nss;i++)
			ch[i] = new std::complex<double>[nss];
		txVector.GetChannelMatrix (ch);
		double a = ch[0][0].real();
		double b = ch[0][0].imag();
		double squareValue = (a*a + b*b);
		NS_LOG_DEBUG ("realRxPower Real: "<< a <<", Imag: "<<b);
		realRxPowerW = rxPowerW*squareValue/2; 
		realRxPowerDbm = WToDbm(realRxPowerW);
		for(int j=0; j<nss; j++)
		{
			delete [] ch[j];
		}
		delete [] ch; 
	} else if (nss == 2){ 
		std::complex<double> **ch = new std::complex<double> *[nss];
		for (int i=0;i<nss;i++)
			ch[i] = new std::complex<double>[nss];
		txVector.GetChannelMatrix (ch);
		double squareValue = 0;
		for (int i=0;i<nss;i++) {
			for (int j=0;j<nss;j++) {
				double a = ch[i][j].real();
				double b = ch[i][j].imag();
				squareValue += (a*a + b*b)/2;
			}
		}
		realRxPowerW = rxPowerW*squareValue/2;
		realRxPowerDbm = WToDbm(realRxPowerW);
		for(int j=0; j<nss; j++)
		{
			delete [] ch[j];
		}
		delete [] ch; 
	}

	if ((nss == 1)&&(txVector.GetNtx() > 1)) {
		realRxPowerW *= static_cast<double>(txVector.GetNtx());
		realRxPowerDbm = WToDbm(realRxPowerW);
	}
	NS_LOG_DEBUG("RealRxPower :" <<WToDbm(realRxPowerW));
		

	//802.11ac channel bonding
	bool receivingTest = false;
	uint16_t bandWidth = 0;
	DuplicateTag dtag;
	bool ctrlFrame = (packet->PeekPacketTag(dtag));
	ErrorFreeTag eft;
	packet->PeekPacketTag(eft);
	bool errorFree = eft.Get();

	WifiMacHeader hdr;
	packet->PeekHeader(hdr);
	Mac48Address bssAddr = GetMacLow()->GetBssid();
	if ((hdr.GetAddr1() != bssAddr) && (hdr.GetAddr2() != bssAddr)) {
		errorFree = false;
	}
	{ 

		AddrTag atag;
		packet->PeekPacketTag(atag);	
		uint8_t buf[6] = {0,0,0,0,0,0};
		buf[5]=atag.Get();
		Mac48Address temp;
		temp.CopyFrom(buf);

		m_interferenceSrcList[temp]= realRxPowerDbm;
		Simulator::Schedule(rxDuration, &YansWifiPhy::RemoveInterferenceSrcList,this, temp);
	}

	if (hdr.IsAck()|| hdr.IsBlockAck()){
	}
	
	AmpduTag ampdutag;
	Mac48Address destAddr = txVector.GetTargetAddress();
	// Bugfix
	if (hdr.IsBlockAck() && destAddr == GetMacLow()->GetAddress()){
		GetMacLow() -> ReSetBlockAckTimeout(rxDuration);
	}
	// MLO
	if (destAddr != GetMacLow()->GetAddress() && m_earlyT_type ==3 && !destAddr.IsBroadcast() ) {
		NS_LOG_DEBUG("RxType 3 " << rxDuration);
		m_earlyTxOn = true;
		m_state[0]->NotifyEarlyTxSet(rxDuration);
		GetDcfManager()->ResetMsdTimer();
	}
		
	//BssColorTag bsscolor;
	//uint8_t color = bsscolor.Get();
	Time endRx = Simulator::Now () + rxDuration;
	double currentI = m_interference[0].GetCurrentI();	Ptr<InterferenceHelper::Event> event[2];
	bool currentWidth[2] = {false, false};
	//considering only primary channel ocuppancy cases
	switch(ch)
	{
		case RECV_OCC_20:
			receivingTest = true;
			bandWidth = 20;
			break;
		case NO_RECV_OCC_20_40:
			receivingTest = false;
			if(ctrlFrame)
				receivingTest = true;
			bandWidth = 20;
			break;
		case NO_RECV_OCC_40:
			receivingTest = false;
			bandWidth = 40;
			if(ctrlFrame)
				receivingTest = true;
			break;
		case RECV_OCC_40:
			receivingTest = true;
			bandWidth = 40;
			break;
		default:
			receivingTest = false;
			break;
	}

	Time delayUntilBackoffEnd = GetMacLow()->GetBackoffEndFor() - Simulator::Now();
	bool forceToTransmit = false; //TNET
	if (delayUntilBackoffEnd.GetNanoSeconds() > 0) {
		NS_LOG_DEBUG("delayUntilBackoffEnd: " << delayUntilBackoffEnd.GetNanoSeconds());
	}

	Time t_delayUntilCcaEnd;
	if (WToDbm(currentI) > WToDbm(m_edThresholdW/10)){ //TNET
		if (GetMacLow()->EmlsrDifsCCA()){
			goto maybeCcaBusy;
		}else{
		}
	}
	switch (m_state[0]->GetState ())
	{
		
		// To perform mid-packet CCA
		case YansWifiPhy::OTHER_TX:
		case YansWifiPhy::EMLSR:
			NS_LOG_0406("YansWifiPHy State is OTHER TX");
			switch(ch)
			{
				case RECV_OCC_20:
				case RECV_OCC_40:
				case NO_RECV_OCC_20_40:
				case NO_RECV_OCC_40:
					if (m_state[0]->GetState()){
					}
					event[0] = m_interference[0].Add (packet->GetSize(),
							txMode,
							preamble,
							rxDuration,
							rxPowerW,txVector);


					m_endPreamblePassing = std::max(m_endPreamblePassing,
							Simulator::Now () + m_interference[0].GetEnergyDuration(m_edThresholdW/10));  // TNET
					t_delayUntilCcaEnd = m_interference[0].GetEnergyDuration (m_edThresholdW*10);

					if (!t_delayUntilCcaEnd.IsZero()){
						m_state[0]->SwitchMaybeToCcaBusy (t_delayUntilCcaEnd);
					}if (!t_delayUntilCcaEnd.IsZero() ){
					}else{

						GetMacLow() -> EmlsrTransitionMissPreamble();
					}
					if (m_state[0]->GetState()){
					
					}


					break;
				default:
					break;
			}
			switch(ch)
			{
				case RECV_OCC_40:
				case NO_RECV_OCC_40:
				case NOCC_SECONDARY_20:
					event[1] = m_interference[1].Add (packet->GetSize (),
							txMode,
							preamble,
							rxDuration,
							rxPowerW,txVector);
					t_delayUntilCcaEnd = m_interference[1].GetEnergyDuration (m_edThresholdW);
					if (!t_delayUntilCcaEnd.IsZero()){
						m_state[1]->SwitchMaybeToCcaBusy (t_delayUntilCcaEnd);
					}
					break;

				default:
					break;
			}
			break;

		case YansWifiPhy::SWITCHING:
			switch(ch)
			{
				case RECV_OCC_20:
				case RECV_OCC_40:
				case NO_RECV_OCC_20_40:
				case NO_RECV_OCC_40:
					event[0] = m_interference[0].Add (packet->GetSize (),
							txMode,
							preamble,
							rxDuration,
							rxPowerW,txVector);
					NS_LOG_DEBUG("primary channel add" << ", ch is " << ch);
					currentWidth[0]=1;
					break;

				default:
					break;
			}

			// add secondary20 channel
			switch(ch)
			{
				case RECV_OCC_40:
				case NO_RECV_OCC_40:
				case NOCC_SECONDARY_20:
					event[1] = m_interference[1].Add (packet->GetSize (),
							txMode,
							preamble,
							rxDuration,
							rxPowerW,txVector);
					NS_LOG_DEBUG("secondary 20 channel add" << ", ch is " << ch);
					currentWidth[1]=1;
					break;

				default:
					break;
			}

			NS_LOG_DEBUG ("drop packet because of channel switching");
			NotifyRxDrop (packet);
			/*
			 * Packets received on the upcoming channel are added to the event list
			 * during the switching state. This way the medium can be correctly sensed
			 * when the device listens to the channel for the first time after the
			 * switching e.g. after channel switching, the channel may be sensed as
			 * busy due to other devices' tramissions started before the end of
			 * the switching.
			 */
			if (endRx > Simulator::Now () + m_state[0]->GetDelayUntilIdle ())
			{
				// that packet will be noise _after_ the completion of the
				// channel switching.
				goto maybeCcaBusy;
			}
			break;
		case YansWifiPhy::RX:
			//11ac: second_capture 
			if (m_secondCaptureCapability && 
					(((Simulator::Now().GetNanoSeconds() > m_prevStartRx.GetNanoSeconds()+3200)&&(realRxPowerW >= 10.0*m_prevRxPowerW)) ||
					 ((Simulator::Now().GetNanoSeconds() <= m_prevStartRx.GetNanoSeconds()+3200)&&(realRxPowerW > m_prevRxPowerW))))

			{
				if(GetMacLow()->RunningAckEvent(rxDuration, packet))
				{
					switch(ch)
					{
						case RECV_OCC_20:
						case RECV_OCC_40:
						case NO_RECV_OCC_20_40:
						case NO_RECV_OCC_40:
							event[0] = m_interference[0].Add (packet->GetSize (),
									txMode,
									preamble,
									rxDuration,
									rxPowerW,txVector);
							NS_LOG_DEBUG("primary channel add" << ", ch is " << ch);
							currentWidth[0]=1;
							break;

						default:
							break;
					}

					// add secondary20 channel
					switch(ch)
					{
						case RECV_OCC_40:
						case NO_RECV_OCC_40:
						case NOCC_SECONDARY_20:
							event[1] = m_interference[1].Add (packet->GetSize (),
									txMode,
									preamble,
									rxDuration,
									rxPowerW,txVector);
							NS_LOG_DEBUG("secondary 20 channel add" << ", ch is " << ch);
							currentWidth[1]=1;
							break;

						default:
							break;
					}

					NS_LOG_DEBUG("drop packet because ack event is still running");
					NotifyRxDrop(packet);
					goto maybeCcaBusy;
				}

				NS_LOG_DEBUG(this<<"rxPower=" << WToDbm(rxPowerW) << " cca=" << GetCcaMode1Threshold());
				if ((realRxPowerW > m_ccaMode1ThresholdW)||(GetMacLow()->WaitingAckEvent())) //*bandWidth/20) // RxPowerW is already normalized to 20 MHz
				{
					if (IsModeSupported (txMode) || IsMcsSupported(txMode) || IsAcMcsSupported(txMode)) //11ac: vht_standard
					{
						NS_LOG_DEBUG ("sync to captured signal (power=" <<WToDbm(realRxPowerW)<< 
								">" << WToDbm(m_prevRxPowerW) <<
								"+10). EndReceive="<<Simulator::Now().GetMicroSeconds() + rxDuration.GetMicroSeconds() <<
								"us, PrevStartReceive="<<m_prevStartRx.GetMicroSeconds() << "us, PrevEndReceive="<<m_prevEndRx.GetMicroSeconds() << "us");

						// sync to signal
						if(receivingTest)
						{
							m_endRxEvent.Cancel ();
							if (m_endMpduRxEvent.IsRunning()){ //2410 TNET
								m_firstDecodedMpdu[63]++;
								m_endMpduRxEvent.Cancel();
							}
							if(m_prevWidth[0])
								m_interference[0].NotifyRxEnd ();
							if(m_prevWidth[1])
								m_interference[1].NotifyRxEnd ();

							switch(ch)
							{
								case RECV_OCC_20:
								case RECV_OCC_40:
								case NO_RECV_OCC_20_40:
								case NO_RECV_OCC_40:
									event[0] = m_interference[0].Add (packet->GetSize (),
											txMode,
											preamble,
											rxDuration,
											rxPowerW,txVector);
									NS_LOG_DEBUG("primary channel add" << ", ch is " << ch);
									currentWidth[0]=1;
									break;

								default:
									break;
							}

							// add secondary20 channel
							switch(ch)
							{
								case RECV_OCC_40:
								case NO_RECV_OCC_40:
								case NOCC_SECONDARY_20:
									event[1] = m_interference[1].Add (packet->GetSize (),
											txMode,
											preamble,
											rxDuration,
											rxPowerW,txVector);
									NS_LOG_DEBUG("secondary 20 channel add" << ", ch is " << ch);
									currentWidth[1]=1;
									break;

								default:
									break;
							}

							NotifyRxDrop(m_prevPacket);
							if(m_prevBandwidth== 20)
							{
								NS_LOG_DEBUG(m_prevBandwidth << " MHz rx");
								NS_LOG_DEBUG("delete primary 20");

								// AMPDU capture
								AmpduTag prevTag;
								bool isPrevAmpdu = m_prevPacket->PeekPacketTag(prevTag);
								if (isPrevAmpdu){
									uint32_t k = 0;
									MpduAggregator::DeaggregatedMpdus packets; 
									packets = MpduAggregator::Deaggregate (m_prevPacket);
									for (MpduAggregator::DeaggregatedMpdusCI i = packets.begin ();
											i != packets.end (); ++i,++k)
									{ 
										AmpduTag tag;
										if(k==(packets.size() - 1)){
											NS_LOG_DEBUG("last aggregated packet -> tag set true");
											(*i).first->RemovePacketTag(tag);
											(*i).first->AddPacketTag(AmpduTag (true));
										}
										NotifyRxDrop ((*i).first);
										m_state[0]->SwitchFromRxEndSc ((*i).first, m_prevSnr, m_prevMode, 0); 		
									}
								}
								else
									m_state[0]->SwitchFromRxEndSc(m_prevPacket, m_prevSnr, m_prevMode, false);
								NS_LOG_DEBUG("done");
							}
							if(m_prevBandwidth == 40)
							{
								NS_LOG_DEBUG(m_prevBandwidth << " MHz rx");
								NS_LOG_DEBUG("delete primary 20");

								// AMPDU capture
								AmpduTag prevTag;
								bool isPrevAmpdu = m_prevPacket->PeekPacketTag(prevTag);
								if (isPrevAmpdu){
									uint32_t k = 0;
									MpduAggregator::DeaggregatedMpdus packets; 
									packets = MpduAggregator::Deaggregate (m_prevPacket);
									for (MpduAggregator::DeaggregatedMpdusCI i = packets.begin ();
											i != packets.end (); ++i,++k)
									{ 
										AmpduTag tag;
										if(k==(packets.size() - 1)){
											NS_LOG_DEBUG("last aggregated packet -> tag set true");
											(*i).first->RemovePacketTag(tag);
											(*i).first->AddPacketTag(AmpduTag (true));
										}
										NotifyRxDrop ((*i).first);
										m_state[0]->SwitchFromRxEndSc ((*i).first, m_prevSnr, m_prevMode, 0);
										m_state[1]->SwitchFromRxEndSc ((*i).first, m_prevSnr1, m_prevMode, 0); 		
									}
								}
								else {
									m_state[0]->SwitchFromRxEndSc(m_prevPacket, m_prevSnr, m_prevMode, false);
									m_state[1]->SwitchFromRxEndSc(m_prevPacket, m_prevSnr1, m_prevMode, false);
								}
								NS_LOG_DEBUG("delete secondary 20");
								NS_LOG_DEBUG("done");
							}

							//  Notify receiving to ohter link
							if (m_non_str){
								NS_LOG_0406("Capture effect with non-STR");
								m_notifyToOtherLink (this,rxDuration, 2);
							}
							else {NS_LOG_0406("Capture effect with STR");}
							if (m_mldOn) {m_notifyToOtherLink (this,headerDuration, 4);} // IoTJ

							NotifyRxBegin (packet);

							if(bandWidth == 20)
							{
								NS_LOG_DEBUG(bandWidth << " MHz rx");
								NS_LOG_DEBUG("add primary 20");
								m_state[0]->SwitchToRx (rxDuration);
								NS_LOG_DEBUG("done");
							}
							if(bandWidth == 40)
							{
								NS_LOG_DEBUG(bandWidth << " MHz rx");
								NS_LOG_DEBUG("add primary 20");
								m_state[0]->SwitchToRx (rxDuration);
								NS_LOG_DEBUG("add secondary 20");
								m_state[1]->SwitchToRx (rxDuration);
								NS_LOG_DEBUG("done");
							}



							NS_ASSERT (m_endRxEvent.IsExpired ());
							if(currentWidth[0])
								m_interference[0].NotifyRxStart ();
							if(currentWidth[1])
								m_interference[1].NotifyRxStart ();

							NS_LOG_DEBUG("used channel " << currentWidth[0] << " " << currentWidth[1]);

							m_endRxEvent = Simulator::Schedule (headerDuration, &YansWifiPhy::EndHeaderReceive, this, packet, event[0], event[1], bandWidth);
							if (m_non_str && (m_earlyT_type ==5 || m_earlyT_type==6)){
								m_blockOtherLinkTx = Simulator::Now () + headerDuration; //TNET

								if(m_state[0]->IsStateIdle()){
									m_notifyToOtherLink(this, Seconds(0), 203);
								}
							}

							//11ac: second_capture
							m_prevPacket = packet;
							m_prevSnr = m_interference[0].CalculateSnrPer(event[0]).snr;
							if(bandWidth > 20) {
								m_prevSnr1 = m_interference[1].CalculateSnrPer(event[1]).snr;
							}
							m_prevRxPowerW = realRxPowerW; // channel bug fix
							m_prevRxpowerDbm = realRxPowerDbm;							m_prevStartRx = Simulator::Now();
							if(m_prevEndRx > endRx) {								goto maybeCcaBusy;
							}
							m_prevEndRx = endRx;
							m_prevMode = txMode;
							m_prevBandwidth = bandWidth;
							for (int i=0;i<2;i++)
							m_prevWidth[i] = currentWidth[i];
						}
						else
						{
							switch(ch)
							{
								case RECV_OCC_20:
								case RECV_OCC_40:
								case NO_RECV_OCC_20_40:
								case NO_RECV_OCC_40:
									event[0] = m_interference[0].Add (packet->GetSize (),
											txMode,
											preamble,
											rxDuration,
											rxPowerW,txVector);
									NS_LOG_DEBUG("primary channel add" << ", ch is " << ch);
									currentWidth[0]=1;
									break;

								default:
									break;
							}

							// add secondary20 channel
							switch(ch)
							{
								case RECV_OCC_40:
								case NO_RECV_OCC_40:
								case NOCC_SECONDARY_20:
									event[1] = m_interference[1].Add (packet->GetSize (),
											txMode,
											preamble,
											rxDuration,
											rxPowerW,txVector);
									NS_LOG_DEBUG("secondary 20 channel add" << ", ch is " << ch);
									currentWidth[1]=1;
									break;

								default:
									break;
							}

							NS_LOG_DEBUG ("drop packet because it was sent using an channel not for primary channel, rxType=" << ch);
							NotifyRxDrop (packet);
							goto maybeCcaBusy;
						}
					}
					else
					{
						switch(ch)
						{
							case RECV_OCC_20:
							case RECV_OCC_40:
							case NO_RECV_OCC_20_40:
							case NO_RECV_OCC_40:
								event[0] = m_interference[0].Add (packet->GetSize (),
										txMode,
										preamble,
										rxDuration,
										rxPowerW,txVector);
								NS_LOG_DEBUG("primary channel add" << ", ch is " << ch);
								currentWidth[0]=1;
								break;

							default:
								break;
						}

						// add secondary20 channel
						switch(ch)
						{
							case RECV_OCC_40:
							case NO_RECV_OCC_40:
							case NOCC_SECONDARY_20:
								event[1] = m_interference[1].Add (packet->GetSize (),
										txMode,
										preamble,
										rxDuration,
										rxPowerW,txVector);
								NS_LOG_DEBUG("secondary 20 channel add" << ", ch is " << ch);
								currentWidth[1]=1;
								break;

							default:
								break;
						}

						NS_LOG_DEBUG ("drop packet because it was sent using an unsupported mode (" << txMode << ")");
						NotifyRxDrop (packet);
						goto maybeCcaBusy;
					}
				}
				else
				{
					switch(ch)
					{
						case RECV_OCC_20:
						case RECV_OCC_40:
						case NO_RECV_OCC_20_40:
						case NO_RECV_OCC_40:
							event[0] = m_interference[0].Add (packet->GetSize (),
									txMode,
									preamble,
									rxDuration,
									rxPowerW,txVector);
							NS_LOG_DEBUG("primary channel add" << ", ch is " << ch);
							currentWidth[0]=1;
							break;

						default:
							break;
					}

					// add secondary20 channel
					switch(ch)
					{
						case RECV_OCC_40:
						case NO_RECV_OCC_40:
						case NOCC_SECONDARY_20:
							event[1] = m_interference[1].Add (packet->GetSize (),
									txMode,
									preamble,
									rxDuration,
									rxPowerW,txVector);
							NS_LOG_DEBUG("secondary 20 channel add" << ", ch is " << ch);
							currentWidth[1]=1;
							break;

						default:
							break;
					}

					NS_LOG_DEBUG ("Already RX: drop packet because signal power too Small (" <<
							realRxPowerDbm << "<" << WToDbm(m_ccaMode1ThresholdW) << ")");
					NotifyRxDrop (packet);
					goto maybeCcaBusy;
				}
			}
			else
			{
				switch(ch)
				{
					case RECV_OCC_20:
					case RECV_OCC_40:
					case NO_RECV_OCC_20_40:
					case NO_RECV_OCC_40:
						event[0] = m_interference[0].Add (packet->GetSize (),
								txMode,
								preamble,
								rxDuration,
								rxPowerW,txVector);
						NS_LOG_DEBUG("primary channel add" << ", ch is " << ch);
						currentWidth[0]=1;
						break;

					default:
						break;
				}

				// add secondary20 channel
				switch(ch)
				{
					case RECV_OCC_40:
					case NO_RECV_OCC_40:
					case NOCC_SECONDARY_20:
						event[1] = m_interference[1].Add (packet->GetSize (),
								txMode,
								preamble,
								rxDuration,
								rxPowerW,txVector);
						NS_LOG_DEBUG("secondary 20 channel add" << ", ch is " << ch);
						currentWidth[1]=1;
						break;

					default:
						break;
				}

				NS_LOG_DEBUG ("drop packet because already in Rx (power=" <<	WToDbm(realRxPowerW) << 
						"<"  << WToDbm(m_prevRxPowerW) <<
						"+10). PrevEndReceive=" << m_prevEndRx.GetMicroSeconds() << "us");
				NotifyRxDrop (packet);
				if (endRx > Simulator::Now () + m_state[0]->GetDelayUntilIdle ())
				{
					// that packet will be noise _after_ the reception of the
					// currently-received packet.
					goto maybeCcaBusy;
				}
			}
			break;
		case YansWifiPhy::TX:
			{
				AddrTag atag;
				packet->PeekPacketTag(atag);	
				uint8_t ad [6];
				GetMacLow() ->GetAddress().CopyTo(ad);
				NS_LOG_DEBUG("Collision: my " << static_cast<int>((uint8_t)ad[5]) <<   ", oth. " <<   static_cast<int>(atag.Get()));
				switch (GetDcfManager()->m_txState){
					case DcfManager::Default:
						NS_LOG_DEBUG("Collision with no other reason");
						m_logCollision[1][atag.Get()] ++;
						break;
					case DcfManager::EarlyTerminate:
						NS_LOG_DEBUG("Collision due to earlyTerminate");
						m_logCollision[2][atag.Get()] ++;
						break;
					case DcfManager::MultiTx:
						NS_LOG_DEBUG("Collision in multi tx");
						m_logCollision[3][atag.Get()] ++;
						break;

				}
				m_logCollision[0][atag.Get()] ++;
			}
			switch(ch)
			{
				case RECV_OCC_20:
				case RECV_OCC_40:
				case NO_RECV_OCC_20_40:
				case NO_RECV_OCC_40:
					event[0] = m_interference[0].Add (packet->GetSize (),
							txMode,
							preamble,
							rxDuration,
							rxPowerW,txVector);
					NS_LOG_DEBUG("primary channel add" << ", ch is " << ch);
					currentWidth[0]=1;
					break;

				default:
					break;
			}

			// add secondary20 channel
			switch(ch)
			{
				case RECV_OCC_40:
				case NO_RECV_OCC_40:
				case NOCC_SECONDARY_20:
					event[1] = m_interference[1].Add (packet->GetSize (),
							txMode,
							preamble,
							rxDuration,
							rxPowerW,txVector);
					NS_LOG_DEBUG("secondary 20 channel add" << ", ch is " << ch);
					currentWidth[1]=1;
					break;

				default:
					break;
			}

			NS_LOG_DEBUG ("drop packet because already in Tx (power=" <<WToDbm(realRxPowerW) << ")" );
			NotifyRxDrop (packet);
			if (endRx > Simulator::Now () + m_state[0]->GetDelayUntilIdle ())
			{
				// that packet will be noise _after_ the transmission of the
				// currently-transmitted packet.
				goto maybeCcaBusy;
			}
			break;
		case YansWifiPhy::CCA_BUSY:
		case YansWifiPhy::IDLE:
			switch(ch)
			{
				case RECV_OCC_20:
				case RECV_OCC_40:
				case NO_RECV_OCC_20_40:
				case NO_RECV_OCC_40:
					event[0] = m_interference[0].Add (packet->GetSize (),
							txMode,
							preamble,
							rxDuration,
							rxPowerW,txVector);
					NS_LOG_DEBUG("primary channel add" << ", ch is " << ch);
					currentWidth[0]=1;
					break;

				default:
					break;
			}

			// add secondary20 channel
			switch(ch)
			{
				case RECV_OCC_40:
				case NO_RECV_OCC_40:
				case NOCC_SECONDARY_20:
					event[1] = m_interference[1].Add (packet->GetSize (),
							txMode,
							preamble,
							rxDuration,
							rxPowerW,txVector);
					NS_LOG_DEBUG("secondary 20 channel add" << ", ch is " << ch);
					currentWidth[1]=1;
					break;

				default:
					break;
			}

			if ((delayUntilBackoffEnd.GetNanoSeconds() > 0) && (delayUntilBackoffEnd.GetNanoSeconds() < 3000)) {
				NS_LOG_DEBUG ("drop packet because soon after Tx (power=" <<WToDbm(realRxPowerW) << ")" );
				NotifyRxDrop (packet);
				if (endRx > Simulator::Now () + m_state[0]->GetDelayUntilIdle ())
				{
					// that packet will be noise _after_ the transmission of the
					// currently-transmitted packet.
					forceToTransmit =true;
					m_forceToTransmitTime = Simulator::Now () + delayUntilBackoffEnd;
					goto maybeCcaBusy;
				}
				break;
			}

			//802.11ac channel bonding: receiving data during ack event
			if(GetMacLow()->RunningAckEvent(rxDuration, packet))
			{
				NS_LOG_DEBUG("drop packet because ack event is still running");
				NotifyRxDrop(packet);
				goto maybeCcaBusy;
			}

			NS_LOG_DEBUG("rxPower=" << WToDbm(realRxPowerW) << " cca=" << GetCcaMode1Threshold() << " currentI=" << WToDbm(currentI));
			if (((realRxPowerW > currentI)&&(realRxPowerW > m_ccaMode1ThresholdW))||(errorFree)) // RxPower is already normalized to 20 MHz
			{
				if (IsModeSupported (txMode) || IsMcsSupported(txMode) || IsAcMcsSupported(txMode)) //11ac: vht_standard
				{
					NS_LOG_DEBUG ("sync to signal (power=" << WToDbm(realRxPowerW) << "), EndReceive at "<<Simulator::Now().GetMicroSeconds()+ rxDuration.GetMicroSeconds()<< "us");
					// sync to signal
					if(receivingTest)
					{
						//Notify receiving to ohter link
						if (m_non_str){
							NS_LOG_0406("Recieve the packet with non-STR " << this<< " " << Simulator::Now());
							m_notifyToOtherLink(this, rxDuration , 2);
						}else {NS_LOG_0406("Receive the packet with STR");}
						if (m_mldOn) {m_notifyToOtherLink(this, headerDuration , 4);}

						NotifyRxBegin (packet);

						if(bandWidth == 20)
						{
							NS_LOG_DEBUG(bandWidth << " MHz rx");
							NS_LOG_DEBUG("add primary 20");
							m_state[0]->SwitchToRx (rxDuration);
							NS_LOG_DEBUG("done");
						}
						if(bandWidth == 40)
						{
							NS_LOG_DEBUG(bandWidth << " MHz rx");
							NS_LOG_DEBUG("add primary 20");
							m_state[0]->SwitchToRx (rxDuration);
							NS_LOG_DEBUG("add secondary 20");
							m_state[1]->SwitchToRx (rxDuration);
							NS_LOG_DEBUG("done");
						}

						
						NS_ASSERT (m_endRxEvent.IsExpired ());
						if(currentWidth[0])
							m_interference[0].NotifyRxStart ();
						if(currentWidth[1])
							m_interference[1].NotifyRxStart ();

						NS_LOG_DEBUG("used channel " << currentWidth[0] << " " << currentWidth[1]);

						m_endRxEvent = Simulator::Schedule (headerDuration, &YansWifiPhy::EndHeaderReceive, this, packet, event[0], event[1], bandWidth);
						if (m_non_str && (m_earlyT_type ==5 || m_earlyT_type==6)){
							m_blockOtherLinkTx = Simulator::Now () + headerDuration; //TNET

							if(m_state[0]->IsStateIdle()){
								m_notifyToOtherLink(this, Seconds(0), 203);
							}
						}

						//11ac: second_capture (bug fix) 
						m_prevPacket = packet->Copy();
						m_prevSnr = m_interference[0].CalculateSnrPer(event[0]).snr;
						if(bandWidth > 20) {
							m_prevSnr1 = m_interference[1].CalculateSnrPer(event[1]).snr;
						}
						m_prevRxPowerW = realRxPowerW; // channel bug fix
						m_prevRxpowerDbm = realRxPowerDbm;						m_prevStartRx = Simulator::Now();
						m_prevEndRx = endRx;
						m_prevMode = txMode;
						m_prevBandwidth = bandWidth;
						for (int i=0;i<2;i++)
							m_prevWidth[i] = currentWidth[i];
					}
					else
					{
						NS_LOG_DEBUG ("drop packet because it was sent using a channel not for primary channel, rxType=" << ch);
						NotifyRxDrop (packet);
						goto maybeCcaBusy;
					}
				}
				else
				{
					NS_LOG_DEBUG ("drop packet because it was sent using an unsupported mode (" << txMode << ")");
					NotifyRxDrop (packet);
					goto maybeCcaBusy;
				}
			}
			else
			{
				NS_LOG_DEBUG ("IDLE: drop packet because signal power too Small (" <<
						WToDbm(realRxPowerW) << "<" << WToDbm(m_ccaMode1ThresholdW) << ")");
				NotifyRxDrop (packet);
				goto maybeCcaBusy;
			}

			break;
		case YansWifiPhy::SLEEP:
			switch(ch)
			{
				case RECV_OCC_20:
				case RECV_OCC_40:
				case NO_RECV_OCC_20_40:
				case NO_RECV_OCC_40:
					event[0] = m_interference[0].Add (packet->GetSize (),
							txMode,
							preamble,
							rxDuration,
							rxPowerW,txVector);
					NS_LOG_DEBUG("primary channel add" << ", ch is " << ch);
					currentWidth[0]=1;
					break;

				default:
					break;
			}

			// add secondary20 channel
			switch(ch)
			{
				case RECV_OCC_40:
				case NO_RECV_OCC_40:
				case NOCC_SECONDARY_20:
					event[1] = m_interference[1].Add (packet->GetSize (),
							txMode,
							preamble,
							rxDuration,
							rxPowerW,txVector);
					NS_LOG_DEBUG("secondary 20 channel add" << ", ch is " << ch);
					currentWidth[1]=1;
					break;

				default:
					break;
			}

			NS_LOG_DEBUG ("drop packet because in sleep mode");
			NotifyRxDrop (packet);
			break;
	}

	return;

maybeCcaBusy:
	// We are here because we have received the first bit of a packet and we are
	// not going to be able to synchronize on it
	// In this model, CCA becomes busy when the aggregation of all signals as
	// tracked by the InterferenceHelper class is higher than the CcaBusyThreshold

	//double detectionThresholdW = FindBusyThreshold (ch, bandWidth); //  debug
	//802.11ac channel bonding
	
	Time delayUntilCcaEnd;

	Time edDur = m_interference[0].GetEnergyDuration (m_edThresholdW/10); // TNET
	m_endPreamblePassing = std::max(m_endPreamblePassing, Simulator::Now () + edDur);  // TNET

	switch (ch)
	{
		case RECV_OCC_20:
		case RECV_OCC_40:
		case NO_RECV_OCC_20_40:
		case NO_RECV_OCC_40:
			delayUntilCcaEnd = m_interference[0].GetEnergyDuration (m_edThresholdW*10); // debug

			if (!delayUntilCcaEnd.IsZero ())
			{

				if (m_non_str){ 
					if(m_state[0]->IsStateIdle()){
						m_notifyToOtherLink(this, Seconds(0), 203);
					}
				}GetMacLow ()->EmlsrTransitionFailed(); 
				m_state[0]->SwitchMaybeToCcaBusy (delayUntilCcaEnd);
				NS_LOG_DEBUG("primary maybecca busy, "<< delayUntilCcaEnd);

				m_lastState=WifiPhy::P_CCA_BUSY;
				m_fromMslTx = false;
				m_mslSeqTx = false;
				if (forceToTransmit){
					NS_LOG_DEBUG("Force to transmit" );
					if (m_forceToTransmitTimer.IsRunning())
						m_forceToTransmitTimer.Cancel();

					GetMacLow()->GetBackoffEndSave();
					m_forceToTransmitTimer = Simulator::Schedule(delayUntilBackoffEnd, &MacLow::ForcefullyTransmit, GetMacLow());
				}
				if (m_non_str){

					m_notifyToOtherLink (this, delayUntilCcaEnd, 3);
				}
			}
			break;
		default:
			break;
	}

	switch(ch)
	{
		case RECV_OCC_40:
		case NO_RECV_OCC_40:
		case NOCC_SECONDARY_20:
			delayUntilCcaEnd = m_interference[1].GetEnergyDuration (m_edThresholdW); // debug
			if (!delayUntilCcaEnd.IsZero ())
			{
				m_state[1]->SwitchMaybeToCcaBusy (delayUntilCcaEnd);
				NS_LOG_DEBUG("secondary20 maybecca busy, "<< delayUntilCcaEnd);
			}
			break;
		default:
			break;
	}

}

	//802.11ac channel bonding
double 
YansWifiPhy::FindBusyThreshold (enum ChannelBonding ch, uint16_t bw) const
{
	double ccaTh;
	switch (ch)
	{
		case RECV_OCC_20:
		case RECV_OCC_40:
			ccaTh=m_edThresholdW*10; //-62 dBm
			break;
		default:
			ccaTh=m_edThresholdW; //-72 dBm
			break;
	}

	return ccaTh;
}

void
YansWifiPhy::SendPacket (Ptr<const Packet> packet, WifiTxVector txVector, WifiPreamble preamble, uint16_t currentWidth)
{
	{
		WifiMacHeader hdr;
		packet->PeekHeader (hdr);

		NS_LOG_0406("Send Packet: "<< this << " " << hdr.GetType());
	}

	if (m_print){

		NS_LOG_DEBUG("Transmit packet during MediumSyncLoss");
		NS_LOG_DEBUG (this << "\t" << packet << "\t"
				<< txVector.GetMode() <<"\t"<< preamble << "\t" << GetTxPowerStart() << "dBm\t" << m_state[0]->GetState());
		m_mslTx = true;
		m_mslSeqTx = true;
	}else{
		m_mslTx = false;
	}

	StateLog(); //

	NS_LOG_FUNCTION (this << packet << txVector.GetMode() << preamble << (uint32_t)txVector.GetTxPowerLevel() << m_state[0]->GetState());
	NS_LOG_DEBUG ("tx power: " << GetTxPowerStart() << " dBm");
	SetCurrentWidth(currentWidth);
	/* Transmission can happen if:
	 *  - we are syncing on a packet. It is the responsability of the
	 *    MAC layer to avoid doing this but the PHY does nothing to
	 *    prevent it.
	 *  - we are idle
	 */

	NS_ASSERT (!m_state[0]->IsStateTx ());
	NS_ASSERT (!m_state[0]->IsStateSwitching ());
	NS_ASSERT (!m_state[0]->IsStateTx () && !m_state[0]->IsStateSwitching ());

	if (m_state[0]->IsStateSleep ())
	{
		NS_LOG_DEBUG ("Dropping packet because in sleep mode");
		NotifyTxDrop (packet);
		return;
	}

	Time txDuration = CalculateTxDuration (packet->GetSize (), txVector, preamble);
	if (m_state[0]->IsStateRx () || m_state[1]->IsStateRx ()) {
		m_endRxEvent.Cancel ();
		m_interference[0].NotifyRxEnd ();
		m_interference[1].NotifyRxEnd ();
	}
	NotifyTxBegin (packet);
	uint32_t dataRate500KbpsUnits = txVector.GetMode().GetDataRate () * txVector.GetNss() / 500000;
	bool isShortPreamble = (WIFI_PREAMBLE_SHORT == preamble);
	NotifyMonitorSniffTx (packet, (uint16_t)GetChannelFrequencyMhz (), GetChannelNumber (), dataRate500KbpsUnits, isShortPreamble, txVector.GetTxPowerLevel());

	//802.11ac channel bonding: bonding txpower loss per 20 MHz bw
	int bondingLoss = 0;
	switch(currentWidth)
	{
		case 20:
			bondingLoss = 0;
			break;
		case 40:
			bondingLoss = 3;
			break;
		default:
			NS_LOG_DEBUG("wrong bandwidth!");
			NS_ASSERT(false);
			break;
	}

	m_state[0]->SwitchToTx (txDuration, packet, GetPowerDbm (txVector.GetTxPowerLevel()), txVector, preamble);
	if(currentWidth==40)
		m_state[1]->SwitchToTx (txDuration, packet, GetPowerDbm (txVector.GetTxPowerLevel()), txVector, preamble);


	if (m_non_str){
		m_notifyToOtherLink(this, txDuration ,1);
	}

	WifiMacHeader hdr;
	packet->PeekHeader (hdr);


	BssColorTag bsscolor;
	bsscolor.Set(GetBssColor());
	if (hdr.GetType() == WIFI_MAC_CTL_BACKREQ) {		bsscolor.Set(0);
	}

	packet->AddPacketTag(bsscolor);
	BssColorTag testcolor;
	packet->PeekPacketTag(testcolor);

	double txPowerUsedDbm = GetTxPowerStart();
	if(hdr.GetType() == WIFI_MAC_CTL_CTS) {
		txPowerUsedDbm = m_ctsTxPower;
	}
	NS_LOG_DEBUG(txPowerUsedDbm <<" "<< m_txGainDb  << " " << bondingLoss);
	txVector.SetNtx(static_cast<uint8_t>(GetNumberOfTransmitAntennas()));	m_channel->Send (this, packet, txPowerUsedDbm + m_txGainDb - bondingLoss, txVector, preamble);

	m_lastTxFormat = hdr.GetType();
}

uint32_t
YansWifiPhy::GetNModes (void) const
{
	return m_deviceRateSet.size ();
}
WifiMode
YansWifiPhy::GetMode (uint32_t mode) const
{
	return m_deviceRateSet[mode];
}
bool
YansWifiPhy::IsModeSupported (WifiMode mode) const
{
	for (uint32_t i = 0; i < GetNModes (); i++)
	{
		if (mode == GetMode (i))
		{
			return true;
		}
	}
	return false;
}
	bool
YansWifiPhy::IsMcsSupported (WifiMode mode)
{
	for (uint32_t i = 0; i < GetNMcs (); i++)
	{
		if (mode == McsToWifiMode(GetMcs (i)))
		{
			return true;
		}
	}
	return false;
}
//11ac: vht_standard
	bool
YansWifiPhy::IsAcMcsSupported (WifiMode mode)
{
	for (uint32_t i = 0; i < GetNMcs (); i++)
	{
		if (mode == AcMcsToWifiMode(GetMcs (i), 20) || mode == AcMcsToWifiMode(GetMcs (i), 40))
		{
			return true;
		}
	}
	return false;
}

uint32_t
YansWifiPhy::GetNTxPower (void) const
{
	return m_nTxPower;
}

	void
YansWifiPhy::Configure80211a (void)
{
	NS_LOG_FUNCTION (this);
	m_channelStartingFrequency = 5e3; // 5.000 GHz

	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate6Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate9Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate12Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate18Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate24Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate36Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate48Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate54Mbps ());
}


	void
YansWifiPhy::Configure80211b (void)
{
	NS_LOG_FUNCTION (this);
	m_channelStartingFrequency = 2407; // 2.407 GHz

	m_deviceRateSet.push_back (WifiPhy::GetDsssRate1Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetDsssRate2Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetDsssRate5_5Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetDsssRate11Mbps ());
}

	void
YansWifiPhy::Configure80211g (void)
{
	NS_LOG_FUNCTION (this);
	m_channelStartingFrequency = 2407; // 2.407 GHz

	m_deviceRateSet.push_back (WifiPhy::GetDsssRate1Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetDsssRate2Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetDsssRate5_5Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetErpOfdmRate6Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetErpOfdmRate9Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetDsssRate11Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetErpOfdmRate12Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetErpOfdmRate18Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetErpOfdmRate24Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetErpOfdmRate36Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetErpOfdmRate48Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetErpOfdmRate54Mbps ());
}

	void
YansWifiPhy::Configure80211_10Mhz (void)
{
	NS_LOG_FUNCTION (this);
	m_channelStartingFrequency = 5e3; // 5.000 GHz, suppose 802.11a

	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate3MbpsBW10MHz ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate4_5MbpsBW10MHz ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate6MbpsBW10MHz ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate9MbpsBW10MHz ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate12MbpsBW10MHz ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate18MbpsBW10MHz ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate24MbpsBW10MHz ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate27MbpsBW10MHz ());
}

	void
YansWifiPhy::Configure80211_5Mhz (void)
{
	NS_LOG_FUNCTION (this);
	m_channelStartingFrequency = 5e3; // 5.000 GHz, suppose 802.11a

	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate1_5MbpsBW5MHz ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate2_25MbpsBW5MHz ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate3MbpsBW5MHz ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate4_5MbpsBW5MHz ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate6MbpsBW5MHz ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate9MbpsBW5MHz ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate12MbpsBW5MHz ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate13_5MbpsBW5MHz ());
}

	void
YansWifiPhy::ConfigureHolland (void)
{
	NS_LOG_FUNCTION (this);
	m_channelStartingFrequency = 5e3; // 5.000 GHz
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate6Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate12Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate18Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate36Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate54Mbps ());
}

	void
YansWifiPhy::RegisterListener (WifiPhyListener *listener)
{
	m_state[0]->RegisterListener (listener);
}

	bool
YansWifiPhy::IsStateCcaBusy (void)
{
	return m_state[0]->IsStateCcaBusy ();
}

	bool
YansWifiPhy::IsStateIdle (void)
{
	return m_state[0]->IsStateIdle ();
}
	bool
YansWifiPhy::IsStateBusy (void)
{
	return m_state[0]->IsStateBusy ();
}
	bool
YansWifiPhy::IsStateRx (void)
{
	return m_state[0]->IsStateRx ();
}

bool
YansWifiPhy::IsStateEmlsr(){
	return m_state[0]->IsStateEmlsr();
}
 // IoTJ
 bool
YansWifiPhy::IsStateOtherLinkTx()
{
	return m_state[0]->IsStateOtherLinkTx ();
}
 bool
YansWifiPhy::IsStateOtherLinkTxOnHeader()
{
	return m_state[0]->IsStateOtherLinkTxOnHeader ();
}
	bool
YansWifiPhy::IsStateTx (void)
{
	return m_state[0]->IsStateTx ();
}
	bool
YansWifiPhy::IsStateSwitching (void)
{
	return m_state[0]->IsStateSwitching ();
}
	bool
YansWifiPhy::IsStateSleep (void)
{
	return m_state[0]->IsStateSleep ();
}

	Time
YansWifiPhy::GetStateDuration (void)
{
	return m_state[0]->GetStateDuration ();
}
	Time
YansWifiPhy::GetDelayUntilIdle (void)
{
	return m_state[0]->GetDelayUntilIdle ();
}

Time
YansWifiPhy::GetLastRxStartTime (void) const
{
	return m_state[0]->GetLastRxStartTime ();
}

Time
YansWifiPhy::GetDelayRecentIdle(void) const
{
	return m_state[0]->GetDelayRecentIdle();
}

double
YansWifiPhy::GetLastRxpowerDbm (void) const
{
	return m_prevRxpowerDbm;
}
double
YansWifiPhy::DbToRatio (double dB) const
{
	double ratio = std::pow (10.0, dB / 10.0);
	return ratio;
}

double
YansWifiPhy::DbmToW (double dBm) const
{
	double mW = std::pow (10.0, dBm / 10.0);
	return mW / 1000.0;
}

double
YansWifiPhy::WToDbm (double w) const
{
	return 10.0 * std::log10 (w * 1000.0);
}

double
YansWifiPhy::RatioToDb (double ratio) const
{
	return 10.0 * std::log10 (ratio);
}

double
YansWifiPhy::GetEdThresholdW (void) const
{
	return m_edThresholdW;
}

double
YansWifiPhy::GetPowerDbm (uint8_t power) const
{
	NS_ASSERT (m_txPowerBaseDbm <= m_txPowerEndDbm);
	NS_ASSERT (m_nTxPower > 0);
	double dbm;
	if (m_nTxPower > 1)
	{
		dbm = m_txPowerBaseDbm + power * (m_txPowerEndDbm - m_txPowerBaseDbm) / (m_nTxPower - 1);
	}
	else
	{
		NS_ASSERT_MSG (m_txPowerBaseDbm == m_txPowerEndDbm, "cannot have TxPowerEnd != TxPowerStart with TxPowerLevels == 1");
		dbm = m_txPowerBaseDbm;
	}
	return dbm;
}

//802.11ac channel bonding
	void
YansWifiPhy::EndReceive (Ptr<Packet> packet, Ptr<InterferenceHelper::Event> event0,
		Ptr<InterferenceHelper::Event> event1)
{
	NS_LOG_DEBUG("endreceive called");
	NS_LOG_FUNCTION (this << packet << event0 << event1);

	NS_ASSERT (event0->GetEndTime () == Simulator::Now ());


	if(/*m_earlyTxOn &&*/ IsStateOtherLinkTx() || m_state[0]->IsStateEmlsr()  ){

		m_interference[0].NotifyRxEnd ();
		if(event1)
			m_interference[1].NotifyRxEnd ();

		NotifyRxDrop (packet);
		m_state[0]->SwitchFromRxEndErrorET(packet);
		if (event1)
			m_state[1]->SwitchFromRxEndErrorET(packet);

		/*m_state[0]->SwitchFromRxEndError (packet, snrPer.snr, event0->GetPayloadMode (), false);
		if(division>1)
			m_state[1]->SwitchFromRxEndError (packet, snrPer.snr, event1->GetPayloadMode (), false);
*/
		m_earlyTxOn = false;
		return;
	}

	NS_ASSERT (IsStateRx ());


	struct InterferenceHelper::SnrPer snrPer = m_interference[0].CalculateSnrPer (event0);
	struct InterferenceHelper::SnrPer snrPer0 = m_interference[0].CalculateSnrPer (event0);
	struct InterferenceHelper::SnrPer snrPer1 = m_interference[0].CalculateSnrPer (event0);
	if(event0)
		snrPer0 = m_interference[0].CalculateSnrPer (event0);
	else
		NS_ASSERT_MSG (false, "primary channel rx event should be called!");

	if(event1)
		snrPer1 = m_interference[1].CalculateSnrPer (event1);

	// duplicate tx/rx protocol
	DuplicateTag dtag;
	bool duplicate = packet->RemovePacketTag(dtag);
	if(!duplicate)
	{
		uint16_t division = !!(event0) + !!(event1); 

		switch(division)
		{
			case 1:
				snrPer.snr = snrPer0.snr;
				snrPer.per = snrPer0.per;
				NS_LOG_DEBUG("primary=" << snrPer0.per);
				NS_LOG_DEBUG("primary=" << 10*log10(snrPer0.snr));
				break;
			case 2:
				snrPer.snr = (snrPer0.snr+snrPer1.snr)/2;
				snrPer.per = 1-(1-snrPer0.per)*(1-snrPer1.per);
				NS_LOG_DEBUG("primary=" << snrPer0.per << ", s20=" << snrPer1.per);
				NS_LOG_DEBUG("primary=" << 10*log10(snrPer0.snr) << ", s20=" << 10*log10(snrPer1.snr));
				break;
			default:
				NS_ASSERT_MSG (false, "bandwidth is wrong");
				break;
		}
		NS_LOG_DEBUG("ESNR=" << 10*log10(snrPer.snr) << " EPER=" << snrPer.per << " bw=" << division);

		m_interference[0].NotifyRxEnd ();
		if(event1)
			m_interference[1].NotifyRxEnd ();


		NS_LOG_DEBUG ("mode=" << (event0->GetPayloadMode ().GetDataRate ()) <<
				", snr=" << 10*log10(snrPer.snr) << ", per=" << snrPer.per << ", size=" << packet->GetSize ());
		ErrorFreeTag tag;
		packet->RemovePacketTag (tag);
		bool errorFree = tag.Get ();
		WifiMacHeader hdr;
		packet->PeekHeader(hdr);
		Mac48Address bssAddr = GetMacLow()->GetBssid();
		if ((hdr.GetAddr1() != bssAddr) && (hdr.GetAddr2() != bssAddr)) {
			errorFree = false;
		}

	if (hdr.IsAck()|| hdr.IsBlockAck()){
		}
		if ((m_random->GetValue () > snrPer.per) || errorFree)
		{
			NotifyRxEnd (packet);
			uint32_t dataRate500KbpsUnits = event0->GetPayloadMode ().GetDataRate () / 500000;
			bool isShortPreamble = (WIFI_PREAMBLE_SHORT == event0->GetPreambleType ());
			double signalDbm = RatioToDb (event0->GetRxPowerW ()) + 30;
			double noiseDbm = RatioToDb (event0->GetRxPowerW () / snrPer.snr) - GetRxNoiseFigure () + 30;
			NotifyMonitorSniffRx (packet, (uint16_t)GetChannelFrequencyMhz (), GetChannelNumber (), dataRate500KbpsUnits, isShortPreamble, signalDbm, noiseDbm);
			m_state[0]->SwitchFromRxEndOk (packet, snrPer.snr, event0->GetPayloadMode (), event0->GetPreambleType ());
			if(division>1)
				m_state[1]->SwitchFromRxEndOk (packet, snrPer.snr, event1->GetPayloadMode (), event1->GetPreambleType ());

			//ResetMSDTimer
			GetDcfManager()->ResetMsdTimer();
		}
		else
		{
			/* failure. */
			NotifyRxDrop (packet);
			m_state[0]->SwitchFromRxEndError (packet, snrPer.snr, event0->GetPayloadMode (), false);
			if(division>1)
				m_state[1]->SwitchFromRxEndError (packet, snrPer.snr, event1->GetPayloadMode (), false);

		}
	}
	else
	{
		uint16_t division = !!(event0) + !!(event1); 
		uint16_t txBandwidth = dtag.GetDuplicateBandwidth();
		uint16_t rxBandwidth = 0;
		PacketType ptype = (PacketType) dtag.GetPacketType();
		bool txResult[2] = {0, };
		bool final_result;
		snrPer.snr = snrPer0.snr;
		snrPer.per = snrPer0.per;

		if(division == 1)
		{
			txResult[0]=!!(m_random->GetValue() > snrPer0.per);
			if(txResult[0])
				rxBandwidth = 20;
			else
				rxBandwidth = 0;
		}
		else if(division == 2)
		{
			txResult[0]=!!(m_random->GetValue() > snrPer0.per);
			txResult[1]=!!(m_random->GetValue() > snrPer1.per);
			if(!txResult[0])
				rxBandwidth = 0;
			else if(txResult[1])
				rxBandwidth = 40;
			else
				rxBandwidth = 20;
		}

		else
		{
			NS_ASSERT_MSG (false, "sending bandwidth is wrong!");
		}
		DuplicateTag newDtag(txBandwidth, rxBandwidth, ptype);
		packet->AddPacketTag(newDtag);
		if(dtag.GetPacketType() == ACK || dtag.GetPacketType() == BACK)
			final_result = txResult[0] || txResult[1];
		else
			final_result = txResult[0];
		NS_LOG_DEBUG("type=" << (PacketType) dtag.GetPacketType() << " txBW=" << txBandwidth << " rxBW=" << rxBandwidth <<
				" result=" <<  txResult[0] << txResult[1] << " final=" <<final_result);
		NS_LOG_DEBUG("ESNR=" << 10*log10(snrPer.snr) << " EPER=" << snrPer.per << " bw=" << division);

		m_interference[0].NotifyRxEnd ();
		if(event1)
			m_interference[1].NotifyRxEnd ();


		NS_LOG_DEBUG ("mode=" << (event0->GetPayloadMode ().GetDataRate ()) <<
				", snr=" << 10*log10(snrPer.snr) << ", per=" << snrPer.per << ", size=" << packet->GetSize ());
		ErrorFreeTag tag;
		packet->RemovePacketTag (tag);
		bool errorFree = tag.Get ();

		WifiMacHeader hdr;
		packet->PeekHeader(hdr);
		Mac48Address bssAddr = GetMacLow()->GetBssid();
		if ((hdr.GetAddr1() != bssAddr) && (hdr.GetAddr2() != bssAddr)) {
			errorFree = false;
		}

		if ((final_result) || errorFree)
		{
			NotifyRxEnd (packet);
			uint32_t dataRate500KbpsUnits = event0->GetPayloadMode ().GetDataRate () / 500000;
			bool isShortPreamble = (WIFI_PREAMBLE_SHORT == event0->GetPreambleType ());
			double signalDbm = RatioToDb (event0->GetRxPowerW ()) + 30;
			double noiseDbm = RatioToDb (event0->GetRxPowerW () / snrPer.snr) - GetRxNoiseFigure () + 30;
			NotifyMonitorSniffRx (packet, (uint16_t)GetChannelFrequencyMhz (), GetChannelNumber (), dataRate500KbpsUnits, isShortPreamble, signalDbm, noiseDbm);
			m_state[0]->SwitchFromRxEndOk (packet, snrPer.snr, event0->GetPayloadMode (), event0->GetPreambleType ());
			if(division>1)
				m_state[1]->SwitchFromRxEndOk (packet, snrPer.snr, event1->GetPayloadMode (), event1->GetPreambleType ());


			//ResetMSDTimer
			GetDcfManager()->ResetMsdTimer();
		}
		else
		{
			/* failure. */
			NotifyRxDrop (packet);
			m_state[0]->SwitchFromRxEndError (packet, snrPer.snr, event0->GetPayloadMode (), false);
			if(division>1)
				m_state[1]->SwitchFromRxEndError (packet, snrPer.snr, event1->GetPayloadMode (), false);

		}
	}
}
	void
YansWifiPhy::EndHeaderReceive (Ptr<Packet> packet, Ptr<InterferenceHelper::Event> event0,
		Ptr<InterferenceHelper::Event> event1, uint16_t bw)
{
	NS_LOG_FUNCTION(this << m_state[0]->GetState()<< IsStateOtherLinkTxOnHeader());
	if (!IsStateRx ()){
		NS_LOG_0406(m_state[0]->GetState());
	}


	/**
	 * Enter the code when other link transmission is perfomred without DCF like ACK/BlockACK/CTS
	 */

	bool jumpToCcaBusy=false;

	if(IsStateOtherLinkTxOnHeader() || m_state[0]->IsStateEmlsr() ){ 
		WifiTxVector txVector = event0->GetTxVector();
		WifiMode payloadMode = txVector.GetMode();
		WifiPreamble preamble = event0->GetPreambleType();
		Time rxDuration = CalculateTxDuration(packet->GetSize(), txVector, preamble);
		double duration = GetPlcpPreambleDurationMicroSeconds(payloadMode, preamble) + GetPlcpHeaderDurationMicroSeconds(payloadMode, preamble) + GetPlcpHtSigHeaderDurationMicroSeconds(payloadMode, preamble);
		Time headerDuration = MicroSeconds(duration);
			m_interference[0].NotifyRxEnd ();
		if(event1)
			m_interference[1].NotifyRxEnd ();

		NotifyRxDrop (packet);

		/* TO DO : MaybeToCcaBusy ?? --> modify*/
		
		m_state[0]->SwitchFromRxEndErrorET(packet);
		//m_state[0]->SwitchMaybeToCcaBusy (rxDuration-headerDuration);
		if (event1){
			m_state[1]->SwitchFromRxEndErrorET(packet);
			//m_state[1]->SwitchMaybeToCcaBusy (rxDuration-headerDuration);
		}


		m_earlyTxOn = false;
		jumpToCcaBusy = true; 
	}

	NS_ASSERT (IsStateRx () || jumpToCcaBusy);
	NS_LOG_DEBUG(GetMacLow()->GetAddress() <<" End PLCP header receive");

	WifiTxVector txVector = event0->GetTxVector();
	WifiMode payloadMode = txVector.GetMode();
	WifiPreamble preamble = event0->GetPreambleType();
	Time rxDuration = CalculateTxDuration(packet->GetSize(), txVector, preamble);
	double duration = GetPlcpPreambleDurationMicroSeconds(payloadMode, preamble) + GetPlcpHeaderDurationMicroSeconds(payloadMode, preamble) + GetPlcpHtSigHeaderDurationMicroSeconds(payloadMode, preamble);
	Time headerDuration = MicroSeconds(duration);
	struct InterferenceHelper::SnrPer _headerSnrPer;
	_headerSnrPer.snr=0;
	_headerSnrPer.per=0;
	if (!jumpToCcaBusy){
		if(event0)
			_headerSnrPer = m_interference[0].CalculateHeaderSnrPer(event0);
		else
			NS_ASSERT_MSG (false, "primary channel rx event should be called!");
	}
	BssColorTag bsscolor;
	packet->RemovePacketTag(bsscolor);
	ErrorFreeTag eft;
	packet->PeekPacketTag(eft);
	bool errorFree = eft.Get();
	WifiMacHeader hdr;
	packet->PeekHeader(hdr);
	uint8_t color = bsscolor.Get();
	AmpduTag ampdu;
	bool isAmpdu = packet->PeekPacketTag(ampdu);


	NS_LOG_DEBUG("plcp header snr: " << WToDbm(_headerSnrPer.snr/1000.0) << ", per: " << _headerSnrPer.per); 
	if (hdr.IsAck()|| hdr.IsBlockAck()){
	}

	if (m_earlyTxOn && m_earlyT_type == 3){ //TNET
		m_state[0]->NotifyEarlyTxSet(rxDuration-headerDuration);
		GetDcfManager()->ResetMsdTimer();
	}

	Mac48Address bssAddr = GetMacLow()->GetBssid();
	Mac48Address destAddr = txVector.GetTargetAddress();
	if (isAmpdu) {
		if (destAddr != bssAddr) {
			errorFree = false;
		}
	} else {
		if ((hdr.GetAddr1() != bssAddr) && (hdr.GetAddr2() != bssAddr)) {
			errorFree = false;
		}
	}
	bool errorJust = false;

	if (jumpToCcaBusy){		goto maybeCcaBusy;
	}

	NS_LOG_DEBUG("EndHeaderReceive - bsscolor: " << (int)color);

	if(errorJust || ((m_random->GetValue() < _headerSnrPer.per)&&(!errorFree))) {		NS_LOG_DEBUG("plcp header decoding failed");
		m_interference[0].NotifyRxEnd();
		if(event1)
			m_interference[1].NotifyRxEnd();

		NotifyRxDrop(packet);
		if (isAmpdu){
			uint32_t k = 0;
			MpduAggregator::DeaggregatedMpdus packets; 
			packets = MpduAggregator::Deaggregate (packet);
			for (MpduAggregator::DeaggregatedMpdusCI i = packets.begin (); i != packets.end (); ++i,++k) { 
				AmpduTag tag;
				if(k==(packets.size() - 1)){
					NS_LOG_DEBUG("last aggregated packet -> tag set true");
					(*i).first->RemovePacketTag(tag);
					(*i).first->AddPacketTag(AmpduTag (true));
				}
				NotifyRxDrop ((*i).first);
				m_state[0]->SwitchFromRxEndSc ((*i).first, _headerSnrPer.snr, payloadMode, 0);	
				if (bw > 20)
					m_state[1]->SwitchFromRxEndSc ((*i).first, _headerSnrPer.snr, payloadMode, 0); 		

			}
		} else {
			m_state[0]->SwitchFromRxEndSc(packet, _headerSnrPer.snr, payloadMode, false);
			if (bw > 20)
				m_state[1]->SwitchFromRxEndSc(packet, _headerSnrPer.snr, payloadMode, false);

		}
		NS_LOG_DEBUG("delete packet with header error");
		NS_LOG_DEBUG("done");
		if(rxDuration - headerDuration > m_state[0]->GetDelayUntilIdle()) {			goto maybeCcaBusy;
		}
	} else {
		if(txVector.GetNss() > 1) {
			m_interference[0].PrepareForMMSE(event0);		}
		NS_LOG_DEBUG("plcp header decoding success");
		{
			if ( ! (destAddr == GetMacLow()->GetAddress() && (hdr.IsAck() || hdr.IsBlockAck())) ){
				m_lastState = WifiPhy::P_RX;
				m_fromMslTx = false;
				m_mslSeqTx = false;
			}
			{
				
				StandardTag stand;
				packet->PeekPacketTag(stand);	
				uint8_t temp = stand.Get();
				bool axPacket;
				if (temp > 5 ){
					axPacket = true;
				}else{
					axPacket = false;
				}

				memset(&m_prevSet, false , sizeof (bool)*64); // TNET
				if (destAddr != GetMacLow()->GetAddress() && ( (m_earlyT_type == 1 ) || (m_earlyT_type==2 && axPacket) ) ){ // TNET --> Correct the error code.
					//Time delayUntilCcaEnd = m_interference[0].GetEnergyDuration (m_edThresholdW*10);
					NS_LOG_DEBUG("Set drop the RX packet by transmitting on other link, when receiving Preamble");
					m_earlyTxOn = true;
					m_state[0]->NotifyEarlyTxSet(rxDuration - headerDuration);
					//resetMSDtimer
					GetDcfManager()->ResetMsdTimer();
					//m_state[1]->NotifyEarlyTx(rxDuration - headerDuration);
				}
				if (m_non_str && m_earlyT_type == 5){
					m_blockOtherLinkTx = Simulator::Now () + (rxDuration - headerDuration); //TNET
					//GetDcfManager()->ResetMsdTimer();
				}else if (m_non_str && m_earlyT_type == 6){
					if (destAddr == GetMacLow()->GetAddress()){
						m_blockOtherLinkTx = Simulator::Now () + (rxDuration - headerDuration); //TNET
					}else{
						m_earlyTxOn = true;
						GetDcfManager()->ResetMsdTimer();
					}
				}
				if (GetMacLow ()->m_emlsrLike){/* TNET */
					if (destAddr != GetMacLow()->GetAddress()/* && !destAddr.IsBroadcast()*/
							&& Simulator::Now () > Seconds(4)){
						if ( (GetMacLow ()->m_emlsrSwitchingDelay)*2 < rxDuration - headerDuration){
							GetMacLow ()->EmlsrTransitionFailed();
							if (m_state[0]->GetState() == YansWifiPhy::EMLSR){
								goto maybeCcaBusy;
							}
						}
					}
				}

				if(isAmpdu){
					m_endRxEvent = Simulator::Schedule (rxDuration - headerDuration, &YansWifiPhy::EndAmpduReceive, this, packet, event0, event1);
					
					if(destAddr != GetMacLow()->GetAddress () && m_earlyT_type == 2 && !axPacket){
						m_firstDecodedMpdu[0]++;
						
						Ptr<Packet> pkt = packet->Copy();
						MpduAggregator::DeaggregatedMpdus packets; 
						packets = MpduAggregator::Deaggregate (pkt);
						uint8_t subframeIndex=0;
						WifiMode payloadMode = event0->GetPayloadMode ();
						WifiTxVector txVector = event0->GetTxVector();

						WifiPreamble preamble = event0->GetPreambleType ();
						Time plcpHeaderStart = MicroSeconds (WifiPhy::GetPlcpPreambleDurationMicroSeconds (payloadMode, preamble));

						Time PayloadStart = plcpHeaderStart + MicroSeconds (WifiPhy::GetPlcpHeaderDurationMicroSeconds (payloadMode, preamble)) + MicroSeconds (WifiPhy::GetPlcpHtSigHeaderDurationMicroSeconds (payloadMode, preamble)) + MicroSeconds (WifiPhy::GetPlcpHtTrainingSymbolDurationMicroSeconds (payloadMode, preamble, txVector));

						double ampduSize = packet->GetSize();
						uint16_t numOfSubframe = packets.size();
						Time ampduTime = rxDuration - PayloadStart;
						for (MpduAggregator::DeaggregatedMpdusCI i = packets.begin();
								i !=packets.end() ; ++i){
							if (subframeIndex == numOfSubframe){
								m_subframeDuration [subframeIndex] = ampduTime - m_subframeDuration [subframeIndex-1];
							}else{
								m_subframeDuration [subframeIndex] =
										MicroSeconds(ampduTime.GetMicroSeconds()* (*i).first->GetSize()/ampduSize);
							}
							subframeIndex++;
						}

						uint16_t nMpdu = txVector.GetNumberMpdus();
						m_mpduDur = (rxDuration - headerDuration) / nMpdu;
						m_mpduIdx = 0;
						m_mpduMaxIdx = nMpdu;
						if (m_endMpduRxEvent.IsRunning()){
							m_endMpduRxEvent.Cancel();
						}
						NS_LOG_DEBUG("Wait until amdpu fin");
						m_endMpduRxEvent = Simulator::Schedule(PayloadStart - headerDuration + m_subframeDuration[0],
								&YansWifiPhy::EndMpduReceive,
							 	this , packet, event0, event1);//, mpdu_duration, Simulator::Now() + (rxDuration-headerDuration) );
					}
				}
				else
					m_endRxEvent = Simulator::Schedule (rxDuration - headerDuration, &YansWifiPhy::EndReceive, this, packet, event0, event1);

				
			}
				// MLO
				{

					{
						AddrTag atag;
						packet->PeekPacketTag(atag);	
						uint8_t buf[6] = {0,0,0,0,0,0};
						buf[5]=atag.Get();
						Mac48Address temp;
						temp.CopyFrom(buf);
						if (m_infoTable !=NULL){
							uint8_t HAddr = m_infoTable->IsMLD(temp);
							NS_LOG_DEBUG("Is MLD? " << +m_infoTable->IsMLD(temp));
							if (HAddr > 0){
								m_notifyToOtherLink (this , rxDuration-headerDuration, 6 + HAddr/3);
							}else{
								m_notifyToOtherLink (this , rxDuration-headerDuration, 5);
							}
						}
					}


					{
						Ptr<MacLow> temp  = GetMacLow();
						// note ** revise the 2 -> number of links
						if ( temp->next != NULL){
							temp = temp->next;
							for (int i = 0 ; i <2-1 ; i ++){
								temp->m_otherLinkRxEnd = std::max (temp->m_otherLinkRxEnd, Simulator::Now() + rxDuration - headerDuration); 
								temp = temp->next;
							}
							NS_LOG_DEBUG("S" << Simulator::Now() + rxDuration-headerDuration);
						}
					}
				}

		}
	}
	return;

maybeCcaBusy:

	m_state[0]->NotifyEarlyTxSet(MicroSeconds(0));
			

	GetMacLow ()->EmlsrTransitionFailed(); 

	Time edDur = m_interference[0].GetEnergyDuration (m_edThresholdW/10); 
	m_endPreamblePassing = std::max(m_endPreamblePassing, Simulator::Now () + edDur);  

	Time delayUntilCcaEnd;
	delayUntilCcaEnd = m_interference[0].GetEnergyDuration (m_edThresholdW*10); 
	if (!delayUntilCcaEnd.IsZero ())
	{
		m_state[0]->SwitchMaybeToCcaBusy (delayUntilCcaEnd);
		NS_LOG_DEBUG("primary maybecca busy, "<< delayUntilCcaEnd);

		m_lastState = WifiPhy::P_CCA_BUSY;
		m_fromMslTx = false;
		m_mslSeqTx = false;
	}
	if (bw > 20) 
	{
		delayUntilCcaEnd = m_interference[1].GetEnergyDuration (m_edThresholdW); 
		if (!delayUntilCcaEnd.IsZero ())
		{
			m_state[1]->SwitchMaybeToCcaBusy (delayUntilCcaEnd);
			NS_LOG_DEBUG("secondary20 maybecca busy, "<< delayUntilCcaEnd);
		}
	}

}	


//802.11ac channel bonding + ampdu
	void
YansWifiPhy::EndAmpduReceive (Ptr<Packet> packet, Ptr<InterferenceHelper::Event> event0,
		Ptr<InterferenceHelper::Event> event1)
{
	NS_LOG_FUNCTION (this << " receiving start");
	if (!IsStateRx()){
		NS_LOG_0406(this);
		NS_LOG_0406(Simulator::Now());
		NS_LOG_0406(m_state[0]->GetState());
		NS_LOG_0406(m_state[0]->GetStateDuration());
		NS_LOG_0406(packet);
	}

	NS_ASSERT (event0->GetEndTime () == Simulator::Now ());

	if( /*m_earlyTxOn &&*/ IsStateOtherLinkTx() || m_state[0]->IsStateEmlsr()  ){ // delete m_earyTxOn

		m_interference[0].NotifyRxEnd ();
		if(event1)
			m_interference[1].NotifyRxEnd ();

		NotifyRxDrop (packet);
		m_state[0]->SwitchFromRxEndErrorET(packet);
		if (event1)
			m_state[1]->SwitchFromRxEndErrorET(packet);

		/*m_state[0]->SwitchFromRxEndError (packet, snrPer.snr, event0->GetPayloadMode (), false);
		if(division>1)
			m_state[1]->SwitchFromRxEndError (packet, snrPer.snr, event1->GetPayloadMode (), false);
*/
		m_earlyTxOn = false;
		return;
	}

	m_earlyTxOn = false;

	Ptr<Packet> ampdu0 = packet->Copy();
	Ptr<Packet> ampdu1 = packet->Copy();
	bool rxOneMPDU = false;

	MpduAggregator::DeaggregatedMpdus packets; 
	packets = MpduAggregator::Deaggregate (packet);

	NS_LOG_DEBUG("YansWifiPhy,  AmpduSize: " << packets.size() );
	NS_LOG_DEBUG ("# aggregated packets: " << packets.size ());	
	SnrPers snrPers;
	SnrPers snrPers0;
	SnrPers snrPers1;
	uint16_t division = !!(event0) + !!(event1); 
	struct InterferenceHelper::SnrPer snrPer;
	if(event0)
		snrPers0 = m_interference[0].CalculateAmpduSnrPer (event0, packet->GetSize(), packets.size(), ampdu0);
	if(event1)
		snrPers1 = m_interference[1].CalculateAmpduSnrPer (event1, packet->GetSize(), packets.size(), ampdu1);

	if(division > 0)
		m_interference[0].NotifyRxEnd ();
	if(division > 1)
		m_interference[1].NotifyRxEnd ();


	YansWifiPhy::SnrPersCI bbb = snrPers1.begin(); //bbb++;
	uint8_t temp=0;

	for(YansWifiPhy::SnrPersCI aaa = snrPers0.begin(); aaa !=snrPers0.end(); ++aaa, temp++)
	{
		if (aaa == snrPers0.begin()) {
			snrPer.snr = (*aaa).snr;
			snrPer.per = (*aaa).per;
			snrPers.push_back(snrPer);
		} else {
			switch(division)
			{
				case 1:
					snrPer.snr = (*aaa).snr;
					snrPer.per = (*aaa).per;
					snrPers.push_back(snrPer);
					break;
				case 2:
					snrPer.per = 1-(1-(*aaa).per)*(1-(*bbb).per);
					snrPer.snr = (*aaa).snr;
					NS_LOG_LOGIC("primary=" << (*aaa).per << ", s20=" << (*bbb).per);
					NS_LOG_LOGIC("primary=" << 10*log10((*aaa).snr) << ", s20=" << 10*log10((*bbb).snr));
					snrPers.push_back(snrPer);
					++bbb;
					break;
				default:
					NS_LOG_DEBUG("bandwidth is wrong");
					NS_ASSERT(false);
					break;
			}
		}
		//find effective snr and packet error rate
		NS_LOG_DEBUG(+temp << "-th ESNR=" << 10*log10(snrPer.snr) << " EPER=" << snrPer.per << " bw=" << division);
	}
	NS_ASSERT(packets.size()+1 == snrPers.size());
	YansWifiPhy::SnrPersCI j = snrPers.begin ();
	j++;
	uint32_t k = 0;
	for (uint16_t kk = 0; kk < 64; kk++) {		m_subframeErr[kk] = false;
	}
	for (MpduAggregator::DeaggregatedMpdusCI i = packets.begin ();
			i != packets.end (); ++i,++j,++k)
	{ 				
		AmpduTag tag;
		if(k==(packets.size() - 1)){
			NS_LOG_DEBUG("last aggregated packet -> tag set true");
			(*i).first->RemovePacketTag(tag);
			(*i).first->AddPacketTag(AmpduTag (true));
		}
		(*i).first->PeekPacketTag(tag);
		NS_LOG_DEBUG(k << " th packet mode=" << event0->GetPayloadMode ().GetDataRate () <<
				" ,StartTime=" << event0->GetStartTime () <<
				" ,EndTime=" << event0->GetEndTime () <<
				", snr=" << 10*log10((*j).snr) << ", per=" << (*j).per << 
				", size=" <<(*i).first->GetSize () << 
				", ampduTag=" <<tag.Get ());

		if (k == 0) {
			WifiMacHeader hdr;
			(*i).first->PeekHeader(hdr);
			uint16_t seq = hdr.GetSequenceNumber();
			GetMacLow()->SetFirstMpduSeq(seq);
		}
		
		double ref;
		if (!m_prevSet[k] ){
			ref = m_random->GetValue();
		}else{
			ref = m_randomLog[k];
			if (k!=packets.size()-1){
				NS_ASSERT( (m_per[k]-(*j).per) < 0.001 && ((*j).per-m_per[k] < 0.001));
			}
		}

		if (ref > (*j).per)
		{
			NotifyRxEnd ((*i).first);
			uint32_t dataRate500KbpsUnits = event0->GetPayloadMode ().GetDataRate () / 500000;
			bool isShortPreamble = (WIFI_PREAMBLE_SHORT == event0->GetPreambleType ());
			double signalDbm = RatioToDb (event0->GetRxPowerW ()) + 30;
			double noiseDbm = RatioToDb (event0->GetRxPowerW () / (*j).snr) - GetRxNoiseFigure () + 30;
			NotifyMonitorSniffRx ((*i).first, (uint16_t)GetChannelFrequencyMhz (), GetChannelNumber (), dataRate500KbpsUnits, isShortPreamble, signalDbm, noiseDbm);
			m_state[0]->SwitchFromRxEndOk ((*i).first, (*j).snr, event0->GetPayloadMode (), event0->GetPreambleType ());
			if(division>1)
				m_state[1]->SwitchFromRxEndOk ((*i).first, (*j).snr, event1->GetPayloadMode (), event1->GetPreambleType ());

			rxOneMPDU = true; 
		}
		else
		{
			/* failure. */
			m_subframeErr[k] = true;
			NotifyRxDrop ((*i).first);
			m_state[0]->SwitchFromRxEndError ((*i).first, (*j).snr, event0->GetPayloadMode (), rxOneMPDU); 
			if(division>1)
				m_state[1]->SwitchFromRxEndError ((*i).first, (*j).snr, event1->GetPayloadMode (), rxOneMPDU);


		}
	}
}

	int64_t
YansWifiPhy::AssignStreams (int64_t stream)
{
	NS_LOG_FUNCTION (this << stream);
	m_random->SetStream (stream);
	return 1;
}

	void
YansWifiPhy::SetFrequency (uint32_t freq)
{
	m_channelStartingFrequency = freq;
}

	void
YansWifiPhy::SetNumberOfTransmitAntennas (uint32_t tx)
{
	m_numberOfTransmitters = tx;
}
	void
YansWifiPhy::SetNumberOfReceiveAntennas (uint32_t rx)
{
	m_numberOfReceivers = rx;
}

	void
YansWifiPhy::SetLdpc (bool Ldpc)
{
	m_ldpc = Ldpc;
}

	void
YansWifiPhy::SetStbc (bool stbc)
{
	m_stbc = stbc;
}

	void
YansWifiPhy::SetGreenfield (bool greenfield)
{
	m_greenfield = greenfield;
}
bool
YansWifiPhy::GetGuardInterval (void) const
{
	return m_guardInterval;
}
	void
YansWifiPhy::SetGuardInterval (bool guardInterval)
{
	m_guardInterval = guardInterval;
}

uint32_t
YansWifiPhy::GetFrequency (void) const
{
	return m_channelStartingFrequency;
}

uint32_t
YansWifiPhy::GetNumberOfTransmitAntennas (void) const
{
	return m_numberOfTransmitters;
}
uint32_t
YansWifiPhy::GetNumberOfReceiveAntennas (void) const
{
	return m_numberOfReceivers;
}

bool
YansWifiPhy::GetLdpc (void) const
{
	return m_ldpc;
}
bool
YansWifiPhy::GetStbc (void) const
{
	return m_stbc;
}

bool
YansWifiPhy::GetGreenfield (void) const
{
	return m_greenfield;
}

bool
YansWifiPhy::GetChannelBonding(void) const
{
	return m_channelBonding;
}

	void
YansWifiPhy::SetChannelBonding(bool channelbonding) 
{
	m_channelBonding= channelbonding;
}

//11ac: vht_standard
	void
YansWifiPhy::Configure80211ac (void)
{
	NS_LOG_FUNCTION (this);
	m_channelStartingFrequency = 5e3; // 5.000 GHz
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate6Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate9Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate12Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate18Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate24Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate36Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate48Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate54Mbps ());
	for (uint8_t i=0; i <10; i++)
	{
		m_deviceMcsSet.push_back(i);
	}
}
	void
YansWifiPhy::Configure80211n (void)
{
	NS_LOG_FUNCTION (this);
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate6Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate9Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate12Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate18Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate24Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate36Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate48Mbps ());
	m_deviceRateSet.push_back (WifiPhy::GetOfdmRate54Mbps ());
	m_bssMembershipSelectorSet.push_back(HT_PHY);
	for (uint8_t i=0; i <8; i++)
	{
		m_deviceMcsSet.push_back(i);
	}

}
uint32_t
YansWifiPhy::GetNBssMembershipSelectors (void) const
{
	return  m_bssMembershipSelectorSet.size ();
}
uint32_t
YansWifiPhy::GetBssMembershipSelector (uint32_t selector) const
{
	return  m_bssMembershipSelectorSet[selector];
}
	WifiModeList
YansWifiPhy::GetMembershipSelectorModes(uint32_t selector)
{
	uint32_t id=GetBssMembershipSelector(selector);
	WifiModeList supportedmodes;
	if (id == HT_PHY)
	{
		//mandatory MCS 0 to 7
		supportedmodes.push_back (WifiPhy::GetOfdmRate6_5MbpsBW20MHz ());
		supportedmodes.push_back (WifiPhy::GetOfdmRate13MbpsBW20MHz ());
		supportedmodes.push_back (WifiPhy::GetOfdmRate19_5MbpsBW20MHz ());
		supportedmodes.push_back (WifiPhy::GetOfdmRate26MbpsBW20MHz ());
		supportedmodes.push_back (WifiPhy::GetOfdmRate39MbpsBW20MHz ());
		supportedmodes.push_back (WifiPhy::GetOfdmRate52MbpsBW20MHz ());
		supportedmodes.push_back (WifiPhy::GetOfdmRate58_5MbpsBW20MHz ());
		supportedmodes.push_back (WifiPhy::GetOfdmRate65MbpsBW20MHz ());
	}
	return supportedmodes;
}
uint8_t
YansWifiPhy::GetNMcs (void) const
{
	return  m_deviceMcsSet.size ();
}
uint8_t
YansWifiPhy::GetMcs (uint8_t mcs) const
{
	return  m_deviceMcsSet[mcs];
}
	uint32_t 
YansWifiPhy::WifiModeToMcs (WifiMode mode)
{
	uint32_t mcs = 0;
	if (mode.GetUniqueName() == "OfdmRate135MbpsBW40MHzShGi" || mode.GetUniqueName() == "OfdmRate65MbpsBW20MHzShGi" )
	{
		mcs=6;
	}
	else
	{
		switch (mode.GetDataRate())
		{
			case 6500000:
			case 7200000:
			case 13500000:
			case 15000000:
				mcs=0;
				break;
			case 13000000:
			case 14400000:
			case 27000000:
			case 30000000:
				mcs=1;
				break;
			case 19500000:
			case 21700000:
			case 40500000:
			case 45000000:
				mcs=2;
				break;
			case 26000000:
			case 28900000:
			case 54000000:
			case 60000000:
				mcs=3;
				break;
			case 39000000:
			case 43300000:
			case 81000000:
			case 90000000:        
				mcs=4;
				break;
			case 52000000:
			case 57800000:
			case 108000000:
			case 120000000:
				mcs=5;
				break; 
			case 58500000:
			case 121500000:
				mcs=6;
				break;
			case 65000000:
			case 72200000:
			case 135000000:
			case 150000000:
				mcs=7;
				break;     
		}
	}
	return mcs;
}
	WifiMode
YansWifiPhy::McsToWifiMode (uint8_t mcs)
{
	WifiMode mode;
	switch (mcs)
	{ 
		case 7:
			if (!GetGuardInterval() && !GetChannelBonding())
			{
				mode =  WifiPhy::GetOfdmRate65MbpsBW20MHz ();
			}
			else if(GetGuardInterval() && !GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate72_2MbpsBW20MHz ();
			}
			else if (!GetGuardInterval() && GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate135MbpsBW40MHz ();
			}
			else
			{
				mode = WifiPhy::GetOfdmRate150MbpsBW40MHz ();
			}
			break;
		case 6:
			if (!GetGuardInterval() && !GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate58_5MbpsBW20MHz ();

			}
			else if(GetGuardInterval() && !GetChannelBonding())
			{
				mode =  WifiPhy::GetOfdmRate65MbpsBW20MHzShGi ();

			}
			else if (!GetGuardInterval() && GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate121_5MbpsBW40MHz ();

			}
			else
			{
				mode= WifiPhy::GetOfdmRate135MbpsBW40MHzShGi ();

			}
			break;
		case 5:
			if (!GetGuardInterval() && !GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate52MbpsBW20MHz ();

			}
			else if(GetGuardInterval() && !GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate57_8MbpsBW20MHz ();
			}
			else if (!GetGuardInterval() && GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate108MbpsBW40MHz ();

			}
			else
			{
				mode = WifiPhy::GetOfdmRate120MbpsBW40MHz ();

			}
			break;
		case 4:
			if (!GetGuardInterval() && !GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate39MbpsBW20MHz ();
			}
			else if(GetGuardInterval() && !GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate43_3MbpsBW20MHz ();
			}
			else if (!GetGuardInterval() && GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate81MbpsBW40MHz ();

			}
			else
			{
				mode = WifiPhy::GetOfdmRate90MbpsBW40MHz ();

			}
			break;
		case 3:
			if (!GetGuardInterval() && !GetChannelBonding())
			{
				mode =  WifiPhy::GetOfdmRate26MbpsBW20MHz ();

			}
			else if(GetGuardInterval() && !GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate28_9MbpsBW20MHz ();

			}
			else if (!GetGuardInterval() && GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate54MbpsBW40MHz ();

			}
			else
			{
				mode = WifiPhy::GetOfdmRate60MbpsBW40MHz ();
			}
			break;
		case 2:
			if (!GetGuardInterval() && !GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate19_5MbpsBW20MHz ();

			}
			else if(GetGuardInterval() && !GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate21_7MbpsBW20MHz ();

			}
			else if (!GetGuardInterval() && GetChannelBonding())
			{
				mode =  WifiPhy::GetOfdmRate40_5MbpsBW40MHz ();

			}
			else
			{
				mode = WifiPhy::GetOfdmRate45MbpsBW40MHz ();

			}
			break;
		case 1:
			if (!GetGuardInterval() && !GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate13MbpsBW20MHz ();

			}
			else if(GetGuardInterval() && !GetChannelBonding())
			{
				mode =  WifiPhy::GetOfdmRate14_4MbpsBW20MHz ();
			}
			else if (!GetGuardInterval() && GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate27MbpsBW40MHz ();

			}
			else
			{
				mode = WifiPhy::GetOfdmRate30MbpsBW40MHz ();
			}
			break;
		case 0:
		default:
			if (!GetGuardInterval() && !GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate6_5MbpsBW20MHz ();

			}
			else if(GetGuardInterval() && !GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate7_2MbpsBW20MHz ();
			}
			else if (!GetGuardInterval() && GetChannelBonding())
			{
				mode = WifiPhy::GetOfdmRate13_5MbpsBW40MHz ();

			}
			else
			{
				mode = WifiPhy::GetOfdmRate15MbpsBW40MHz ();
			}
			break;
	}
	return mode;
}

//11ac: vht_standard
	uint32_t 
YansWifiPhy::WifiModeToAcMcs (WifiMode mode)
{
	uint32_t mcs = 0;
	switch (mode.GetDataRate())
	{
		case 7200000:
		case 15000000:
		case 32500000:
			mcs=0;
			break;
		case 14400000:
		case 30000000:
			//case 65000000:
			mcs=1;
			break;
		case 21700000:
		case 45000000:
		case 97500000:
			mcs=2;
			break;
		case 28900000:
		case 60000000:
		case 130000000:
			mcs=3;
			break;
		case 43300000:
		case 90000000:
		case 195000000:        
			mcs=4;
			break;
		case 57800000:
		case 120000000:
		case 260000000:
			mcs=5;
			break; 
		case 65000000:
		case 135000000:
		case 292500000:	 	
			mcs=6;
			break;
		case 72200000:
		case 150000000:
		case 325000000:
			mcs=7;
			break;
		case 86700000:
		case 180000000:
		case 390000000:	
			mcs=8;	
			break;  
		case 96300000:	   
		case 200000000:	   
		case 433300000:
			mcs=9;	
			break;

	}
	return mcs;
}
//11ac: vht_standard
	WifiMode
YansWifiPhy::AcMcsToWifiMode (uint8_t mcs, uint16_t bw)
{
	WifiMode mode;
	switch (mcs)
	{
		case 0:
			if (bw == 40) {mode = WifiPhy::Get11acMcs0BW40MHz ();}
			else {mode = WifiPhy::Get11acMcs0BW20MHz ();}
			break;
		case 1:
			if (bw == 40) {mode = WifiPhy::Get11acMcs1BW40MHz ();}
			else {mode = WifiPhy::Get11acMcs1BW20MHz ();}
			break;
		case 2:
			if (bw == 40) {mode = WifiPhy::Get11acMcs2BW40MHz ();}
			else {mode = WifiPhy::Get11acMcs2BW20MHz ();}
			break;
		case 3:
			if (bw == 40) {mode = WifiPhy::Get11acMcs3BW40MHz ();}
			else {mode = WifiPhy::Get11acMcs3BW20MHz ();}
			break;
		case 4:
			if (bw == 40) {mode = WifiPhy::Get11acMcs4BW40MHz ();}
			else {mode = WifiPhy::Get11acMcs4BW20MHz ();}
			break;
		case 5:
			if (bw == 40) {mode = WifiPhy::Get11acMcs5BW40MHz ();}
			else {mode = WifiPhy::Get11acMcs5BW20MHz ();}
			break;
		case 6:
			if (bw == 40) {mode = WifiPhy::Get11acMcs6BW40MHz ();}
			else {mode = WifiPhy::Get11acMcs6BW20MHz ();}
			break;
		case 7:
			if (bw == 40) {mode = WifiPhy::Get11acMcs7BW40MHz ();}
			else {mode = WifiPhy::Get11acMcs7BW20MHz ();}
			break;
		case 8:
			if (bw == 40) {mode = WifiPhy::Get11acMcs8BW40MHz ();}
			else {mode = WifiPhy::Get11acMcs8BW20MHz ();}
			break;
		case 9:
			if (bw == 40) {mode = WifiPhy::Get11acMcs9BW40MHz ();}
			else {mode = WifiPhy::Get11acMcs8BW20MHz ();}
			break;
	}           
	return mode;
}

//Callback
void 
YansWifiPhy::SetMLDCallback(Callback<void, Ptr<YansWifiPhy>, Time> rxCallback,
													Callback<void, Ptr<YansWifiPhy>, Time> txCallback,
													Callback<void, Ptr<YansWifiPhy>, Time, uint8_t>  callback){
	m_notifyRxToOtherLink = rxCallback;
	m_notifyTxToOtherLink = txCallback;
	m_notifyToOtherLink = callback; // 1 tx, 2 rx, 3 busy, 4 calcualte the busy time
	return;

}

void 
YansWifiPhy::SwitchToOtherLinkRx(Time duration){
	NS_LOG_0406("Switch to other link rx " << this);
	m_state[0]->NotifyMLDOperation (duration, 2);
	m_state[1]->NotifyMLDOperation (duration, 2);
	return;
}

void 
YansWifiPhy::SwitchToOtherLinkTx(Time duration){
	NS_LOG_0406("Switch to other link tx " << this<< " " << Simulator::Now());
	m_state[0]->NotifyMLDOperation (duration, 1);
	m_state[1]->NotifyMLDOperation (duration, 1);
	return;
}

void
YansWifiPhy::SwitchToOtherLink(Time duration, uint8_t indx){
	NS_LOG_FUNCTION(this);
	if (indx ==1){
	}
	if (indx ==1 || indx==200/*&& m_endMpduRxEvent.IsRunning()*/  ){ //Multi-link TX
		m_interference[0].Add (duration,1);
		/* TO DO 40MHz */
	}
	m_state[0]->NotifyMLDOperation (duration, indx);
	m_state[1]->NotifyMLDOperation (duration, indx);
	
	return;
}
void
YansWifiPhy::SetNonStr(){
	m_non_str = true;
}


	void
YansWifiPhy::EndMpduReceive (Ptr<Packet> packet, Ptr<InterferenceHelper::Event> event0,
		Ptr<InterferenceHelper::Event> event1)//, Time mpdu_duration ,Time endTime)
{

	NS_LOG_FUNCTION(this << event0);
	Time now = Simulator::Now() - m_subframeDuration[m_mpduIdx];
	if (m_mpduIdx ==0){
			memset(&m_prevSet, false , sizeof (bool)*64); // TNET
	}
	m_mpduIdx ++;

	if (m_mpduIdx > m_mpduMaxIdx){
		NS_ASSERT(false);
	}else if (m_mpduIdx < m_mpduMaxIdx){
	}
	double per0;
	double per1;
	uint16_t division = !!(event0) + !!(event1); 

	if(event0)
		per0 = m_interference[0].CalculateMpduPerInAmpdu (event0, packet, now, m_subframeDuration[m_mpduIdx-1], m_mpduIdx);
	if(event1)
		per1 = m_interference[1].CalculateMpduPerInAmpdu (event1, packet, now, m_subframeDuration[m_mpduIdx-1], m_mpduIdx);

	switch(division)
	{ 
		case 1:
			m_per[m_mpduIdx-1] = per0;
			break;
		case 2:
			m_per[m_mpduIdx-1] = 1-(1-per0)*(1-per1);
			break;
		default:
			NS_LOG_DEBUG("bandwidth is wrong");
			NS_ASSERT(false);
			break;
	}
	//find effective snr and packet error rate
	NS_LOG_DEBUG(this << " EndMpduReceive " << +m_mpduIdx <<", end = " << Simulator::Now()  <<"dur= " 
			<< m_subframeDuration[m_mpduIdx-1] << ", per = "<< per0 << ", event=" << event0);
	m_randomLog [m_mpduIdx-1] = m_random->GetValue ();
	m_prevSet[m_mpduIdx-1] = true;
	if (m_per[m_mpduIdx-1] < m_randomLog[m_mpduIdx-1] ){

			NS_LOG_DEBUG("Set drop the RX packet by transmitting on other link, when decoding the MPDU");
			m_earlyTxOn = true;
			m_state[0]->NotifyEarlyTxSet(m_subframeDuration [m_mpduMaxIdx-1] - m_subframeDuration[m_mpduIdx-1]);
			//resetMSDtimer
			GetDcfManager()->ResetMsdTimer();
			m_firstDecodedMpdu[m_mpduIdx]++;
	}else if (m_mpduIdx < m_mpduMaxIdx){
		m_endMpduRxEvent = Simulator::Schedule(m_subframeDuration [m_mpduIdx], &YansWifiPhy::EndMpduReceive,
				this , packet, event0, event1);
	}else{
			m_firstDecodedMpdu[127]++;

	}
	
}

//SetMLD

// For MLD dummy function IoTJ
void YansWifiPhy::SetNumMLD(uint8_t num){};
Ptr<WifiPhy> YansWifiPhy::GetPhy(uint8_t indx) const {return NULL;}
uint8_t YansWifiPhy::GetLinkIndx() const{return m_link_indx;}	void
YansWifiPhy::LogAtDcf(Time A, Time B, enum WifiPhy::State C)
{
	m_state[0]->StateLogAtDcf(A, B, C);
}
void
YansWifiPhy::LogBC (Time a,uint8_t b ){
	m_state[0]->DcfLogBC (a, b);
}
double
YansWifiPhy::GetNoiseDbm(){
	return m_interference->GetFirstPower();
}

bool
YansWifiPhy::CurrentBssStatus(){
	Ptr<YansWifiPhy> phy;
	Ptr<MacLow> low;
	for (uint32_t i = 0 ; i < m_channel->GetNDevices() ; i++){
		phy = m_channel->GetPhy(i)->GetObject<YansWifiPhy>();
		low = m_channel->GetMac(i)->GetObject<MacLow>();
		switch (phy->GetPrimaryState()->GetState()){
			case YansWifiPhy::TX:
				if (GetMacLow()->GetBssid() == low->GetBssid()){
					return true;
				}
				break;
			default:
				break;
		}	
	}
	return false;
}

double
YansWifiPhy::ApRecentI(){
	Ptr<YansWifiPhy> phy;
	Ptr<MacLow> low;
	for (uint32_t i = 0 ; i < m_channel->GetNDevices() ; i++){
		phy = m_channel->GetPhy(i)->GetObject<YansWifiPhy>();
		low = m_channel->GetMac(i)->GetObject<MacLow>();
		if (GetMacLow()->GetBssid() == low->GetAddress()){
			return low->GetCurrentI();
		}
	}
	return 0;
}

double
YansWifiPhy::CalMediumSyncLossSnr(){
	Ptr<YansWifiPhy> txPhy = this; //STA Phy
	Ptr<YansWifiPhy> rxPhy; // AP Phy
	Ptr<MacLow> low;
	for (uint32_t i = 0 ; i < m_channel->GetNDevices() ; i++){
		low = m_channel->GetMac(i)->GetObject<MacLow>();
		if (GetMacLow()->GetBssid() == low->GetAddress()){
			rxPhy = m_channel->GetPhy(i)->GetObject<YansWifiPhy>();
			break;
		}
	}

	NS_ASSERT(rxPhy != NULL);

	WifiMode wifiMode;
	Ptr<MobilityModel> receiverMobility = rxPhy->GetMobility()->GetObject<MobilityModel>();
	Ptr<MobilityModel> senderMobility = txPhy->GetMobility()->GetObject<MobilityModel>();

	WifiTxVector txVector (wifiMode, 5, 1, 1, 1, 1, 0);
	txVector.SetBandwidth (20);

	//uint16_t bwLoss = 20/20; //TO DO : wide andwidth
	uint8_t nss=1;
	double txPowerDbm =5 /* txPhy->GetPowerDbm(15)*/ + txPhy->GetTxGain();
	std::complex<double> * hvector = new std::complex<double> [nss*nss+1];
	hvector[0].real() = txPowerDbm;
	hvector = m_channel->GetPropagationLossModel()->CalcRxPower (hvector, senderMobility, receiverMobility, nss);
	double rxPower = hvector[0].real() + 1; //m_rxGain
	//rxPower = pow(10.0, rxPower/10.0)/bwLoss/1000;

	txVector.SetChannelMatrix(hvector, nss, 1);
	return rxPower-ApRecentI();

}

void
YansWifiPhy::StateLog(){
	Time now = Simulator::Now();
	if ( now < Seconds(4)){
		return;
	}
	if (GetMacLow()->GetTypeOfStation()!=STA)return;

	Time dur = Seconds(0);
	if (m_lastTxTime != Seconds(0)){
		m_totalTxInterval += now-m_lastTxTime;
		m_totalTxNum ++;
		dur = now - m_lastTxTime;
	}
	NS_ASSERT(now != m_lastTxTime);
	m_lastTxTime = now;

	//enum WifiPhy::PrevState temp = m_lastState;	
	switch (m_lastState){
		case P_RX:
		case P_CCA_BUSY:
			m_fromMslTx = false;
		case P_TX:
		case P_ML_TX:
			break;
		case P_MSL_TX:
		case P_MSL_ML_TX:
			break;
	}
	if (m_print){ // Medium sync. loss transmission

		m_fromMslTx = true;
		m_fromMslTxNum ++;
		if (GetMacLow()->m_syncMultiTx){
			m_lastState = WifiPhy::P_MSL_ML_TX;
		}else{
			m_lastState = WifiPhy::P_MSL_TX;
		}
	}else{
		if ( m_fromMslTx ) 
		{
			m_fromMslSeq++;
		}
		if (GetMacLow()->m_syncMultiTx)
		{
			m_lastState = WifiPhy::P_ML_TX;
		}else
		{
			m_lastState = WifiPhy::P_TX;
		}
	}

}

void
YansWifiPhy::RemoveInterferenceSrcList( Mac48Address addr){
	m_interferenceSrcList.erase(addr);

}

WifiPhy::State
YansWifiPhy::GetPhyState(){
	return m_state[0]->GetState();
}

void
YansWifiPhy::LinkSwitchingOnOtherLink (Time dur, uint8_t indx)
{
	NS_LOG_FUNCTION(this << dur << +indx); //200 start emlsr | 201 end emlsr | 202 
	m_notifyToOtherLink(this, dur, indx); // 1 tx, 2 rx, 3 busy, 4 calcualte the busy time
	if (indx == 200 || indx ==201){
		m_state[0]->NotifyMLDOperation(dur, indx);
	}
}
} // namespace ns3
