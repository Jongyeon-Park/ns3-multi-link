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
 */
#include "wifi-phy-state-helper.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/trace-source-accessor.h"
#include "ns3/ampdu-tag.h"
NS_LOG_COMPONENT_DEFINE ("WifiPhyStateHelper");

namespace ns3 {

NS_OBJECT_ENSURE_REGISTERED (WifiPhyStateHelper);

TypeId
WifiPhyStateHelper::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3::WifiPhyStateHelper")
    .SetParent<Object> ()
    .AddConstructor<WifiPhyStateHelper> ()
    .AddTraceSource ("State",
                     "The state of the PHY layer",
                     MakeTraceSourceAccessor (&WifiPhyStateHelper::m_stateLogger))
    .AddTraceSource ("RxOk",
                     "A packet has been received successfully.",
                     MakeTraceSourceAccessor (&WifiPhyStateHelper::m_rxOkTrace))
    .AddTraceSource ("RxError",
                     "A packet has been received unsuccessfully.",
                     MakeTraceSourceAccessor (&WifiPhyStateHelper::m_rxErrorTrace))
    .AddTraceSource ("Tx", "Packet transmission is starting.",
                     MakeTraceSourceAccessor (&WifiPhyStateHelper::m_txTrace))
		.AddTraceSource ("BC",
                     "Backoff Counter Value",
                     MakeTraceSourceAccessor (&WifiPhyStateHelper::m_bcLogger))
    
  ;
  return tid;
}

WifiPhyStateHelper::WifiPhyStateHelper ()
  : m_rxing (false),
    m_sleeping (false),
    m_endTx (Seconds (0)),
    m_endRx (Seconds (0)),
    m_endCcaBusy (Seconds (0)),
    m_endSwitching (Seconds (0)),
    m_startTx (Seconds (0)),
    m_startRx (Seconds (0)),
    m_startCcaBusy (Seconds (0)),
    m_startSwitching (Seconds (0)),
    m_startSleep (Seconds (0)),
    m_previousStateChangeTime (Seconds (0)),
		m_other_link_tx_start(Seconds(0)),
		m_other_link_tx_end(Seconds (0)),
		m_emlsr_start(Seconds(0)), m_emlsr_end(Seconds(0))
{
  NS_LOG_FUNCTION (this);
}

void
WifiPhyStateHelper::SetReceiveOkCallback (WifiPhy::RxOkCallback callback)
{
  m_rxOkCallback = callback;
}
void
WifiPhyStateHelper::SetReceiveErrorCallback (WifiPhy::RxErrorCallback callback)
{
  m_rxErrorCallback = callback;
}
void
WifiPhyStateHelper::RegisterListener (WifiPhyListener *listener)
{
  m_listeners.push_back (listener);
}

bool
WifiPhyStateHelper::IsStateIdle (void)
{
  return (GetState () == WifiPhy::IDLE);
}
bool
WifiPhyStateHelper::IsStateBusy (void)
{
  return (GetState () != WifiPhy::IDLE);
}
bool
WifiPhyStateHelper::IsStateCcaBusy (void)
{
  return (GetState () == WifiPhy::CCA_BUSY);
}
bool
WifiPhyStateHelper::IsStateRx (void)
{
  return (GetState () == WifiPhy::RX);
}
//IoTJ
bool
WifiPhyStateHelper::IsStateOtherLinkTx (void)
{
	return (GetState () == WifiPhy::OTHER_TX);
}

bool
WifiPhyStateHelper::IsStateEmlsr (void){
	return (GetState () == WifiPhy::EMLSR);
}
bool
WifiPhyStateHelper::IsStateOtherLinkTxOnHeader (void)
{
	if (m_other_link_tx_end > Simulator::Now() && m_other_link_tx_start <= Simulator::Now()){
			//&& m_other_link_tx_start != Simulator::Now()){
		return true;
	}else return false;
}

bool
WifiPhyStateHelper::IsStateTx (void)
{
  return (GetState () == WifiPhy::TX);
}
bool
WifiPhyStateHelper::IsStateSwitching (void)
{
  return (GetState () == WifiPhy::SWITCHING);
}
bool
WifiPhyStateHelper::IsStateSleep (void)
{
  return (GetState () == WifiPhy::SLEEP);
}



Time
WifiPhyStateHelper::GetStateDuration (void)
{
  return Simulator::Now () - m_previousStateChangeTime;
}

Time
WifiPhyStateHelper::GetDelayUntilIdle (void)
{
  Time retval;

  switch (GetState ())
    {
    case WifiPhy::RX:
      retval = m_endRx - Simulator::Now ();
      break;
    case WifiPhy::TX:
      retval = m_endTx - Simulator::Now ();
      break;
    case WifiPhy::CCA_BUSY:
      retval = m_endCcaBusy - Simulator::Now ();
      break;
    case WifiPhy::SWITCHING:
      retval = m_endSwitching - Simulator::Now ();
      break;
    case WifiPhy::IDLE:
      retval = Seconds (0);
      break;
    case WifiPhy::SLEEP:
      NS_FATAL_ERROR ("Cannot determine when the device will wake up.");
      retval = Seconds (0);
      break;
    default:
      NS_FATAL_ERROR ("Invalid WifiPhy state.");
      retval = Seconds (0);
      break;
    }
  retval = Max (retval, Seconds (0));
  return retval;
}

Time
WifiPhyStateHelper::GetDelayRecentIdle (void)
{
	Time latest = std::max(m_endRx, m_endTx);
	latest = std::max(latest, m_endCcaBusy);
	latest = std::max(MicroSeconds(0), Simulator::Now() - latest - MicroSeconds(2.0));
	latest = std::min(latest, MicroSeconds(25.0));
	return latest;
}

Time
WifiPhyStateHelper::GetLastRxStartTime (void) const
{
  return m_startRx;
}

enum WifiPhy::State
WifiPhyStateHelper::GetState (void)
{
  if (m_sleeping)
    {
      return WifiPhy::SLEEP;
    }
  else if (m_endTx > Simulator::Now ())
    {
      return WifiPhy::TX;
    }
	else if (m_emlsr_start < Simulator::Now () && m_emlsr_end > Simulator::Now () ){ //TNET emlsr
		return WifiPhy::EMLSR;
	}
	// IoTJ
	else if (m_other_link_tx_end > Simulator::Now() && m_other_link_tx_start != Simulator::Now() 

		 )
		{
			return WifiPhy::OTHER_TX;
	}
  else if (m_rxing)
    {
			// IoTJ
			/*
			 * There can be a beginning and an end of multi-link transmission in the middle of receiving
			 */

      return WifiPhy::RX;
    }
	else if (m_other_link_tx_end > Simulator::Now() && m_other_link_tx_start != Simulator::Now() )
			{
			return WifiPhy::OTHER_TX;
			}
  else if (m_endSwitching > Simulator::Now ())
    {
      return WifiPhy::SWITCHING;
    }
  else if (m_endCcaBusy > Simulator::Now ())
    {
      return WifiPhy::CCA_BUSY;
    }
  else
    {
      return WifiPhy::IDLE;
    }
}


void
WifiPhyStateHelper::NotifyTxStart (Time duration, double txPowerDbm)
{
  for (Listeners::const_iterator i = m_listeners.begin (); i != m_listeners.end (); i++)
    {
      (*i)->NotifyTxStart (duration, txPowerDbm);
    }
}
void
WifiPhyStateHelper::NotifyRxStart (Time duration)
{
  for (Listeners::const_iterator i = m_listeners.begin (); i != m_listeners.end (); i++)
    {
      (*i)->NotifyRxStart (duration);
    }
}
void
WifiPhyStateHelper::NotifyRxEndOk (void)
{
  for (Listeners::const_iterator i = m_listeners.begin (); i != m_listeners.end (); i++)
    {
      (*i)->NotifyRxEndOk ();
    }
}
void
WifiPhyStateHelper::NotifyRxEndError (void)
{
  for (Listeners::const_iterator i = m_listeners.begin (); i != m_listeners.end (); i++)
    {
      (*i)->NotifyRxEndError ();
    }
}
void
WifiPhyStateHelper::NotifyMaybeCcaBusyStart (Time duration)
{
  for (Listeners::const_iterator i = m_listeners.begin (); i != m_listeners.end (); i++)
    {
      (*i)->NotifyMaybeCcaBusyStart (duration);
    }
}
void
WifiPhyStateHelper::NotifySwitchingStart (Time duration)
{
  for (Listeners::const_iterator i = m_listeners.begin (); i != m_listeners.end (); i++)
    {
      (*i)->NotifySwitchingStart (duration);
    }
}
void
WifiPhyStateHelper::NotifySleep (void)
{
  for (Listeners::const_iterator i = m_listeners.begin (); i != m_listeners.end (); i++)
    {
      (*i)->NotifySleep ();
    }
}
void
WifiPhyStateHelper::NotifyWakeup (void)
{
  for (Listeners::const_iterator i = m_listeners.begin (); i != m_listeners.end (); i++)
    {
      (*i)->NotifyWakeup ();
    }
}



void
WifiPhyStateHelper::LogPreviousIdleAndCcaBusyStates (void)
{
  Time now = Simulator::Now ();
  Time idleStart = Max (m_endCcaBusy, m_endRx);
  idleStart = Max (idleStart, m_endTx);
  idleStart = Max (idleStart, m_endSwitching);
  if (m_endCcaBusy > m_endRx
      && m_endCcaBusy > m_endSwitching
      && m_endCcaBusy > m_endTx)
    {
      Time ccaBusyStart = Max (m_endTx, m_endRx);
      ccaBusyStart = Max (ccaBusyStart, m_startCcaBusy);
      ccaBusyStart = Max (ccaBusyStart, m_endSwitching);
      m_stateLogger (ccaBusyStart, idleStart - ccaBusyStart, WifiPhy::CCA_BUSY);
    }
  m_stateLogger (idleStart, now - idleStart, WifiPhy::IDLE);
}

void
WifiPhyStateHelper::SwitchToTx (Time txDuration, Ptr<const Packet> packet, double txPowerDbm,
                                WifiTxVector txVector, WifiPreamble preamble)
{
  m_txTrace (packet, txVector.GetMode(), preamble, txVector.GetTxPowerLevel());
  Time now = Simulator::Now ();
  switch (GetState ())
    {
    case WifiPhy::RX:
      /* The packet which is being received as well
       * as its endRx event are cancelled by the caller.
       */
      m_rxing = false;
      m_stateLogger (m_startRx, now - m_startRx, WifiPhy::RX);
      m_endRx = now;
      break;
    case WifiPhy::CCA_BUSY:
      {
        Time ccaStart = Max (m_endRx, m_endTx);
        ccaStart = Max (ccaStart, m_startCcaBusy);
        ccaStart = Max (ccaStart, m_endSwitching);
        m_stateLogger (ccaStart, now - ccaStart, WifiPhy::CCA_BUSY);
      } break;
		case WifiPhy::OTHER_TX: // IoTJ - if simultaneously start transmission at same time
    case WifiPhy::IDLE:
      LogPreviousIdleAndCcaBusyStates ();
      break;
    case WifiPhy::SWITCHING:
    case WifiPhy::SLEEP:
    default:
			std::cout << GetState()<<std::endl;
      NS_FATAL_ERROR ("Invalid WifiPhy state.");
      break;
    }
  m_stateLogger (now, txDuration, WifiPhy::TX);
  m_previousStateChangeTime = now;
  m_endTx = now + txDuration;
  m_startTx = now;
  NotifyTxStart (txDuration, txPowerDbm);
}
void
WifiPhyStateHelper::SwitchToRx (Time rxDuration)
{
  NS_ASSERT (IsStateIdle () || IsStateCcaBusy ());
  NS_ASSERT (!m_rxing);
  Time now = Simulator::Now ();
  switch (GetState ())
    {
    case WifiPhy::IDLE:
      LogPreviousIdleAndCcaBusyStates ();
      break;
    case WifiPhy::CCA_BUSY:
      {
        Time ccaStart = Max (m_endRx, m_endTx);
        ccaStart = Max (ccaStart, m_startCcaBusy);
        ccaStart = Max (ccaStart, m_endSwitching);
        m_stateLogger (ccaStart, now - ccaStart, WifiPhy::CCA_BUSY);
      } break;
    case WifiPhy::SWITCHING:
    case WifiPhy::RX:
    case WifiPhy::TX:
    case WifiPhy::SLEEP:
		case WifiPhy::OTHER_TX: // IoTJ
		case WifiPhy::EMLSR:
      NS_FATAL_ERROR ("Invalid WifiPhy state.");
      break;
    }
  m_previousStateChangeTime = now;
  m_rxing = true;
  m_startRx = now;
  m_endRx = now + rxDuration;
  NotifyRxStart (rxDuration);
  NS_ASSERT (IsStateRx ());
}

void
WifiPhyStateHelper::SwitchToChannelSwitching (Time switchingDuration)
{
  Time now = Simulator::Now ();
  switch (GetState ())
    {
    case WifiPhy::RX:
      /* The packet which is being received as well
       * as its endRx event are cancelled by the caller.
       */
      m_rxing = false;
      m_stateLogger (m_startRx, now - m_startRx, WifiPhy::RX);
      m_endRx = now;
      break;
    case WifiPhy::CCA_BUSY:
      {
        Time ccaStart = Max (m_endRx, m_endTx);
        ccaStart = Max (ccaStart, m_startCcaBusy);
        ccaStart = Max (ccaStart, m_endSwitching);
        m_stateLogger (ccaStart, now - ccaStart, WifiPhy::CCA_BUSY);
      } break;
    case WifiPhy::IDLE:
      LogPreviousIdleAndCcaBusyStates ();
      break;
    case WifiPhy::TX:
    case WifiPhy::SWITCHING:
    case WifiPhy::SLEEP:
    default:
      NS_FATAL_ERROR ("Invalid WifiPhy state.");
      break;
    }

  if (now < m_endCcaBusy)
    {
      m_endCcaBusy = now;
    }

  m_stateLogger (now, switchingDuration, WifiPhy::SWITCHING);
  m_previousStateChangeTime = now;
  m_startSwitching = now;
  m_endSwitching = now + switchingDuration;
  NotifySwitchingStart (switchingDuration);
  NS_ASSERT (IsStateSwitching ());
}

void
WifiPhyStateHelper::SwitchFromRxEndOk (Ptr<Packet> packet, double snr, WifiMode mode, enum WifiPreamble preamble)
{
  m_rxOkTrace (packet, snr, mode, preamble);
	AmpduTag tag;
	bool isAmpdu = packet->PeekPacketTag(tag);
	if (isAmpdu) {
		if(tag.Get() == true) {
			NotifyRxEndOk ();
  		DoSwitchFromRx ();
		}
	} else {
		NotifyRxEndOk ();
  	DoSwitchFromRx ();
	}
  if (!m_rxOkCallback.IsNull ())
    {
      m_rxOkCallback (packet, snr, mode, preamble);
    }
  Time now = Simulator::Now ();
  m_endRx = now; // debug
}
void
WifiPhyStateHelper::SwitchFromRxEndError (Ptr<const Packet> packet, double snr, WifiMode mode, bool rxOneMPDU)
{
  m_rxErrorTrace (packet, snr, mode);
	AmpduTag tag;
	bool isAmpdu = packet->PeekPacketTag(tag);
	if (isAmpdu) {
		NS_LOG_DEBUG("tag: " << tag.Get());
		if(tag.Get() == true) {
			if (rxOneMPDU) { //  debug: NOT use EIFS if rxOneMPDU
				NotifyRxEndOk();
			} else {
				NotifyRxEndError ();
			}
  			DoSwitchFromRx ();
		}
	} else {
			NotifyRxEndError ();
	  	DoSwitchFromRx ();
	}
  if (!m_rxErrorCallback.IsNull ())
    {
      m_rxErrorCallback (packet, snr, mode, rxOneMPDU);
    }
  Time now = Simulator::Now ();
  m_endRx = now; // debug;
}
//11ac: second_capture
void 
WifiPhyStateHelper::SwitchFromRxEndSc (Ptr<const Packet> packet, double snr, WifiMode mode, bool rxOneMPDU)
{
  Time now = Simulator::Now ();
  m_rxErrorTrace (packet, snr, mode);
  
  // ampdu consideration referring to
  AmpduTag tag;
  bool isAmpdu = packet->PeekPacketTag(tag);
  if(isAmpdu) {
    NS_LOG_DEBUG("tag: " << tag.Get());
    if(tag.Get() == true) {
      if (rxOneMPDU) { //  debug: NOT use EIFS if rxOneMPDU
	  NotifyRxEndOk();
      } else {
          NotifyRxEndError ();
      }
      DoSwitchFromRx ();
    }
  }
  else {
    if (rxOneMPDU) { //  Just dropped packet, so NOT use EIFS.
	NotifyRxEndOk();
    } else {
        NotifyRxEndError ();
    }
    DoSwitchFromRx ();
  }

  if (!m_rxOkCallback.IsNull ())
    {
      m_rxErrorCallback (packet, snr, mode, rxOneMPDU);
    }
  m_endRx = now;
}

// IoTJ
void
WifiPhyStateHelper::SwitchFromRxEndErrorET(Ptr<const Packet> packet){
	NS_ASSERT (IsStateOtherLinkTx () || IsStateOtherLinkTxOnHeader() || IsStateEmlsr());
	Time now = Simulator::Now ();
	NotifyRxEndError();
	
	m_stateLogger (m_startRx, m_endRx - m_startRx, WifiPhy::CCA_BUSY);

	m_rxing = false;
	m_endRx = now;


	m_previousStateChangeTime = now;
	
}
void
WifiPhyStateHelper::DoSwitchFromRx (void)
{

  Time now = Simulator::Now ();
  m_stateLogger (m_startRx, now - m_startRx, WifiPhy::RX);
  m_previousStateChangeTime = now;
  m_rxing = false;

	if ( !(IsStateIdle() || IsStateCcaBusy())){
		if ( m_other_link_tx_end - m_other_link_tx_start > MicroSeconds(72) ){
		NS_ASSERT(false);
		}
	}
}

void
WifiPhyStateHelper::SwitchMaybeToCcaBusy (Time duration)
{
  NotifyMaybeCcaBusyStart (duration);
  Time now = Simulator::Now ();
  switch (GetState ())
    {
    case WifiPhy::SWITCHING:
      break;
    case WifiPhy::SLEEP:
      break;
    case WifiPhy::IDLE:
      LogPreviousIdleAndCcaBusyStates ();
      break;
    case WifiPhy::CCA_BUSY:
      break;
    case WifiPhy::RX:
      break;
    case WifiPhy::TX:
      break;
		case WifiPhy::OTHER_TX: // IoTJ
		case WifiPhy::EMLSR:
			break;
    }
  if (GetState () != WifiPhy::CCA_BUSY)
    {
      m_startCcaBusy = now;
    }
  m_endCcaBusy = std::max (m_endCcaBusy, now + duration);
}
void
WifiPhyStateHelper::SwitchToSleep (void)
{
  Time now = Simulator::Now ();
  switch (GetState ())
    {
    case WifiPhy::IDLE:
      LogPreviousIdleAndCcaBusyStates ();
      break;
    case WifiPhy::CCA_BUSY:
      {
        Time ccaStart = Max (m_endRx, m_endTx);
        ccaStart = Max (ccaStart, m_startCcaBusy);
        ccaStart = Max (ccaStart, m_endSwitching);
        m_stateLogger (ccaStart, now - ccaStart, WifiPhy::CCA_BUSY);
      } break;
		case WifiPhy::OTHER_TX:// IoTJ
		case WifiPhy::EMLSR:
			break;
    case WifiPhy::RX:
    case WifiPhy::SWITCHING:
    case WifiPhy::TX:
    case WifiPhy::SLEEP:
      NS_FATAL_ERROR ("Invalid WifiPhy state.");
      break;
    }
  m_previousStateChangeTime = now;
  m_sleeping = true;
  m_startSleep = now;
  NotifySleep ();
  NS_ASSERT (IsStateSleep ());
}
void
WifiPhyStateHelper::SwitchFromSleep (Time duration)
{
  NS_ASSERT (IsStateSleep ());
  Time now = Simulator::Now ();
  m_stateLogger (m_startSleep, now - m_startSleep, WifiPhy::SLEEP);
  m_previousStateChangeTime = now;
  m_sleeping = false;
  NotifyWakeup ();
  // update m_endCcaBusy after the sleep period
  m_endCcaBusy = std::max (m_endCcaBusy, now + duration);
  if (m_endCcaBusy > now)
    NotifyMaybeCcaBusyStart (m_endCcaBusy - now);
}

uint32_t
WifiPhyStateHelper::IdleForPifs(void)
{
  uint32_t idleTime = 0;
  Time now = Simulator::Now();
  Time idleStart = Max (m_endCcaBusy, m_endRx);
  idleStart = Max (idleStart, m_endTx);
  idleStart = Max (idleStart, m_endSwitching);
  NS_ASSERT (idleStart <= now);
  Time idleDuration = now - idleStart;
  idleTime = idleDuration.GetMicroSeconds();
  NS_LOG_DEBUG("idle duration=" << idleTime);
  if(idleDuration.GetMicroSeconds() > 25)
    return true;
  else
    return false;
}

// IoTJ
void
WifiPhyStateHelper::NotifyMLDOperation(Time duration, int indx){
	NS_LOG_FUNCTION(this);
	Time now = Simulator::Now();
	switch (GetState()){
		case WifiPhy::SWITCHING:
      break;
    case WifiPhy::SLEEP:
      break;
    case WifiPhy::IDLE:
      LogPreviousIdleAndCcaBusyStates ();
      break;
    case WifiPhy::CCA_BUSY:
			{
			Time ccaStart = Max (m_endRx, m_endTx);
				ccaStart = Max (ccaStart, m_startCcaBusy);
				ccaStart = Max (ccaStart, m_endSwitching);
				m_stateLogger (ccaStart, now - ccaStart, WifiPhy::CCA_BUSY);
				break;
			}
    case WifiPhy::RX:
      m_stateLogger (m_startRx, now - m_startRx, WifiPhy::RX);
      break;
    case WifiPhy::TX:
			m_stateLogger (m_startTx, now - m_startTx, WifiPhy::TX);
      break;
		case WifiPhy::OTHER_TX: // IoTJ
		case WifiPhy::EMLSR:
			break;
  }
	switch (indx){
		case 1:
			m_stateLogger (now, duration, WifiPhy::OTHER_TX);
			m_other_link_tx_end = Simulator::Now() + duration;
			m_other_link_tx_start = Simulator::Now();
			break;
		case 2:
			break;
			// TNET emlsr swithching delay
		case 200: //switching start for Tx
			m_emlsr_start = Simulator::Now ();
			m_emlsr_end = Simulator::Now() + duration;
			m_rxing = false;
			break;
		case 201: // end
			m_emlsr_end = Simulator::Now() + duration;
			m_rxing = false;
			break;
		case 202: // keep
			m_emlsr_start = Simulator::Now ();
			m_emlsr_end = Simulator::Now() + duration;
			m_rxing = false;
			break;
	}
	for (Listeners::const_iterator i = m_listeners.begin (); i != m_listeners.end (); i++){
		(*i)->NotifyMLDOperation(duration, indx); //DcfManager.cc
	}
	NS_LOG_DEBUG("Transit state by other link operation " << GetState());

}
void
WifiPhyStateHelper::NotifyEarlyTxSet (Time duration){
	for (Listeners::const_iterator i = m_listeners.begin (); i != m_listeners.end (); i++)
	{
		(*i)->NotifyEarlyTxSet(duration);
	}
}

void
WifiPhyStateHelper::StateLogAtDcf (Time a,Time b,  enum WifiPhy::State state){
	m_stateLogger (a, b, state);
	return;
}

void
WifiPhyStateHelper::DcfLogBC(Time a, uint8_t bc){
	m_bcLogger(a, bc);
}


} // namespace ns3
