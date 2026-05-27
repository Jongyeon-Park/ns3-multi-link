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

#include "ns3/assert.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include <cmath>

#include "dcf-manager.h"
#include "wifi-phy.h"
#include "wifi-mac.h"
#include "mac-low.h"

#include "multi-link-mac-low.h"
#include "multi-link-controller.h"
#include "random-stream.h"

NS_LOG_COMPONENT_DEFINE ("DcfManager");

#define MY_DEBUG(x) \
  NS_LOG_DEBUG (Simulator::Now () << " " << this << " " << x)

#define MAX_MLD 101
namespace ns3 {

/****************************************************************
 *      Implement the DCF state holder
 ****************************************************************/

DcfState::DcfState ()
  : m_backoffSlots (0),
    m_backoffStart (Seconds (0.0)),
    m_cwMin (0),
    m_cwMax (0),
    m_cw (0),
    m_accessRequested (false),
		m_channelIdleCounter(0)
{
	m_rng = new RealRandomStream();
	for (int i = 0 ; i < 7 ; i++){
		m_log_accumulate_bc_discount[i] = 0;
	}
}

DcfState::~DcfState ()
{
}

void
DcfState::SetAifsn (uint32_t aifsn)
{
  m_aifsn = aifsn;
}
void
DcfState::SetCwMin (uint32_t minCw)
{
  m_cwMin = minCw;
	d_cwMin = minCw;
  ResetCw ();
}
void
DcfState::SetCwMax (uint32_t maxCw)
{
  m_cwMax = maxCw;
  d_cwMax = maxCw;
  ResetCw ();
}
uint32_t
DcfState::GetAifsn (void) const
{
  return m_aifsn;
}
uint32_t
DcfState::GetCwMin (void) const
{
  return m_cwMin;
}
uint32_t
DcfState::GetCwMax (void) const
{
  return m_cwMax;
}

void
DcfState::ResetCw (void)
{
	m_cw = m_cwMin;
	m_backoffStage=0;
}
void
DcfState::UpdateCwForMLD (uint32_t i){
	if (m_cwMin == i ) return;
	m_dcfLogFor->m_updateCw (Simulator::Now()-MilliSeconds(1), m_cwMin);
	m_dcfLogFor->m_updateCw (Simulator::Now(), i);
	m_cwMin = i;
	m_cwMax = d_cwMax * (m_cwMin+1)/(d_cwMin+1) - 1 ;
	uint32_t cw = m_cwMin+1;
	if (m_backoffStage !=0)
	for (uint8_t k = 0 ; k < m_backoffStage; k++){
		cw = cw*2;
	}
	m_cw = cw-1;
}
void
DcfState::UpdateFailedCw (void)
{
  // see 802.11-2012, section 9.19.2.5
	if (m_cw != m_cwMax){
		m_backoffStage++;
	}
	m_cw = std::min ( 2 * (m_cw + 1) - 1, m_cwMax);
}
void
DcfState::UpdateBackoffSlotsNow (uint32_t nSlots, Time backoffUpdateBound)
{
  m_backoffSlots -= nSlots;
  m_backoffStart = backoffUpdateBound;
  MY_DEBUG ("update slots=" << nSlots << " slots, backoff=" << m_backoffSlots);
}

/*
 * pick the new backoff counter due to
*/
void
DcfState::PickNewBackoff (void){
	return;
	NS_ASSERT(m_backoffSlots == 0 );
	m_backoffSlots = m_rng->GetNext (0, m_cwMin);
	m_backoffStart = Simulator::Now();
}
void
DcfState::PickBackoffOnSameCw (void){
	NS_ASSERT(m_backoffSlots ==0);
	m_backoffSlots = m_rng->GetNext (0, m_cw);
	m_backoffStart = Simulator::Now();	
}

void
DcfState::StartBackoffNow (uint32_t nSlots)
{
  MY_DEBUG ("start backoff=" << nSlots << " slots");
	m_dcfLogFor->m_bc (Simulator::Now() , m_cw, nSlots);
	m_log_accumulate_bc_init[0]+= nSlots;
	m_log_bc_init_count[0] ++;
	m_backoffSlots = nSlots;
	m_backoffStart = Simulator::Now ();
}

void
DcfState::NotifyCannotTransmit(){
}

uint32_t
DcfState::GetCw (void) const
{
  return m_cw;
}
void
DcfState::SetCw (uint32_t Cw)
{
  m_cw = Cw;
}
uint32_t
DcfState::GetBackoffSlots (void) const
{
  return m_backoffSlots;
}
Time
DcfState::GetBackoffStart (void) const
{
  return m_backoffStart;
}
bool
DcfState::IsAccessRequested (void) const
{
  return m_accessRequested;
}
void
DcfState::NotifyAccessRequested (void)
{
	NS_LOG_FUNCTION(this);
  m_accessRequested = true;
}
void
DcfState::NotifyAccessGranted (void)
{
	NS_LOG_FUNCTION(this);
  NS_ASSERT (m_accessRequested);
  m_accessRequested = false;
  DoNotifyAccessGranted ();
}
void
DcfState::NotifyCollision (void)
{
  DoNotifyCollision ();
}
void
DcfState::NotifyInternalCollision (void)
{
  DoNotifyInternalCollision ();
}
void
DcfState::NotifyChannelSwitching (void)
{
  DoNotifyChannelSwitching ();
}

/* TNET */
void
DcfState::NotifySyncMultiTx(bool b){
	DoNotifySyncMultiTx (b);

}

/**
 * Listener for NAV events. Forwards to DcfManager
 */
class LowDcfListener : public ns3::MacLowDcfListener
{
public:
  /**
   * Create a LowDcfListener for the given DcfManager.
   *
   * \param dcf
   */
  LowDcfListener (ns3::DcfManager *dcf)
    : m_dcf (dcf)
  {
  }
  virtual ~LowDcfListener ()
  {
  }
  virtual void NavStart (Time duration)
  {
    m_dcf->NotifyNavStartNow (duration);
  }
  virtual void NavReset (Time duration)
  {
    m_dcf->NotifyNavResetNow (duration);
  }
  virtual void AckTimeoutStart (Time duration)
  {
    m_dcf->NotifyAckTimeoutStartNow (duration);
  }
  virtual void AckTimeoutReset ()
  {
    m_dcf->NotifyAckTimeoutResetNow ();
  }
  virtual void CtsTimeoutStart (Time duration)
  {
    m_dcf->NotifyCtsTimeoutStartNow (duration);
  }
  virtual void CtsTimeoutReset ()
  {
    m_dcf->NotifyCtsTimeoutResetNow ();
  }
private:
  ns3::DcfManager *m_dcf;  //!< DcfManager to forward events to
};

/**
 * Listener for PHY events. Forwards to DcfManager
 */
class PhyListener : public ns3::WifiPhyListener
{
public:
  /**
   * Create a PhyListener for the given DcfManager.
   *
   * \param dcf
   */
  PhyListener (ns3::DcfManager *dcf)
    : m_dcf (dcf)
  {
  }
  virtual ~PhyListener ()
  {
  }
  virtual void NotifyRxStart (Time duration)
  {
    m_dcf->NotifyRxStartNow (duration);
  }
  virtual void NotifyRxEndOk (void)
  {
    m_dcf->NotifyRxEndOkNow ();
  }
  virtual void NotifyRxEndError (void)
  {
    m_dcf->NotifyRxEndErrorNow ();
  }
  virtual void NotifyTxStart (Time duration, double txPowerDbm)
  {
    m_dcf->NotifyTxStartNow (duration);
  }
  virtual void NotifyMaybeCcaBusyStart (Time duration)
  {
    m_dcf->NotifyMaybeCcaBusyStartNow (duration);
  }
  virtual void NotifySwitchingStart (Time duration)
  {
    m_dcf->NotifySwitchingStartNow (duration);
  }
  virtual void NotifySleep (void)
  {
    m_dcf->NotifySleepNow ();
  }
  virtual void NotifyWakeup (void)
  {
    m_dcf->NotifyWakeupNow ();
  }
	// IoTJ
	virtual void NotifyEarlyTxSet (Time duration)
	{
		if (!m_dcf->m_earlyTxSet.IsNull())
			m_dcf->m_earlyTxSet (m_dcf, duration);

	}
	virtual void NotifyMLDOperation (Time duration, int indx) 
	{
		switch (indx){
			case 1:
				m_dcf->NotifyMultiLinkTxStartNow(duration);
				break;
			case 2:
				m_dcf->NotifyMultiLinkRxStartNow(duration); 
				break;
			case 3:
				break;
			case 4:  // IoTJ
				m_dcf->NotifyOtherLinkPreamble (duration);
				break;
			case 5:
				m_dcf->NotifyOtherLinkRxFromMLD (duration, false, 0);
				break;
			case 6:
			case 7:
			case 8:
			case 9:
			case 10:
			case 11:
			case 12:
			case 13:
			case 14:
			case 15:
			case 16:
			case 17:
			case 18:
			case 19:
			case 20:
			case 21:
			case 22:
			case 23:
			case 24:
			case 25:
			case 26:
				m_dcf->NotifyOtherLinkRxFromMLD (duration, true, indx-6);
				break;
			case 200:
				m_dcf->NotifyEmlsrStart (duration);
				break;
			case 201:
				m_dcf->NotifyEmlsrEnd (duration);
				break;
			case 202:
				m_dcf->NotifyEmlsrOngoing(duration);	
				break;
			case 203:
				m_dcf->ResetBackoffDueToWaitOtherLink ();
				break;
			default:
				NS_ASSERT( indx < 100);
				NS_LOG_DEBUG(static_cast<int>(indx));
				m_dcf->NotifyOtherLinkRxFromMLD (duration, true, indx-6);
		}
	}
private:
  ns3::DcfManager *m_dcf;  //!< DcfManager to forward events to
};

/****************************************************************
 *      Implement the DCF manager of all DCF state holders
 ****************************************************************/

DcfManager::DcfManager ()
  : m_lastAckTimeoutEnd (MicroSeconds (0)),
    m_lastCtsTimeoutEnd (MicroSeconds (0)),
    m_lastNavStart (MicroSeconds (0)),
    m_lastNavDuration (MicroSeconds (0)),
    m_lastRxStart (MicroSeconds (0)),
    m_lastRxDuration (MicroSeconds (0)),
    m_lastRxReceivedOk (true),
    m_lastRxEnd (MicroSeconds (0)),
    m_lastTxStart (MicroSeconds (0)),
    m_lastTxDuration (MicroSeconds (0)),
    m_lastBusyStart (MicroSeconds (0)),
    m_lastBusyDuration (MicroSeconds (0)),
    m_lastSwitchingStart (MicroSeconds (0)),
    m_lastSwitchingDuration (MicroSeconds (0)),
    m_rxing (false),
    m_sleeping (false),
    m_slotTimeUs (0),
    m_sifs (Seconds (0.0)),
    m_phyListener (0),
    m_lowListener (0),
		m_lastMultiLinkTxStart(MicroSeconds(0)),
		m_lastMultiLinkTxDuration(MicroSeconds(0)),
		m_secondToLastMultiLinkTxStart(MicroSeconds(0)),
		m_secondToLastMultiLinkTxDuration(MicroSeconds(0)),
		m_lastMultiLinkRxEnd (MicroSeconds (0)),
		m_lastMultiLinkRxEnd2 (MicroSeconds (0)),
		m_non_str(false),
		m_test_count(0),
		test_bool(false), next(NULL), m_log_multiTx(0), m_txBlock(false)
{
  NS_LOG_FUNCTION (this);
	m_dcfLog = CreateObject<DcfLog> ();//IoTJ

	m_log_time[0]=m_log_time[1]=m_log_time[2]= m_log_time[3]=m_log_time[4]=m_log_time[5]=MicroSeconds(0);
	memset(&cou, 0, sizeof(sCount));
	m_msdTimerEndTime = Seconds(0);
	m_mslTimerEndTime = Seconds(0);
	m_endLinkSwitchDelay = Seconds(0);
}

DcfManager::~DcfManager ()
{
  delete m_phyListener;
  delete m_lowListener;
  m_phyListener = 0;
  m_lowListener = 0;
}

void
DcfManager::SetupPhyListener (Ptr<WifiPhy> phy)
{
  NS_LOG_FUNCTION (this << phy);
  if (m_phyListener != 0)
    {
      delete m_phyListener;
    }
  m_phyListener = new PhyListener (this);
  phy->RegisterListener (m_phyListener);
	
	// IoTJ
	// For log
	m_stateLog = MakeCallback( &YansWifiPhy::LogAtDcf, phy->GetObject<YansWifiPhy>());
	m_bcLog = MakeCallback( &YansWifiPhy::LogBC, phy->GetObject<YansWifiPhy>());
	phy->GetObject<WifiPhy>()->SetDcfManager(this);
	m_txBlock = (phy->GetObject<YansWifiPhy>()->m_earlyT_type>=5)? true:false; //TNET

}
void
DcfManager::SetupLowListener (Ptr<MacLow> low)
{
  NS_LOG_FUNCTION (this << low);
  if (m_lowListener != 0)
    {
      delete m_lowListener;
    }
  m_lowListener = new LowDcfListener (this);
  low->RegisterDcfListener (m_lowListener);
  m_low = low;
}

void
DcfManager::SetSlot (Time slotTime)
{
  NS_LOG_FUNCTION (this << slotTime);
  m_slotTimeUs = slotTime.GetMicroSeconds ();
}
void
DcfManager::SetSifs (Time sifs)
{
  NS_LOG_FUNCTION (this << sifs);
  m_sifs = sifs;
}
void
DcfManager::SetEifsNoDifs (Time eifsNoDifs)
{
  NS_LOG_FUNCTION (this << eifsNoDifs);
  m_eifsNoDifs = eifsNoDifs;
}
Time
DcfManager::GetEifsNoDifs () const
{
  NS_LOG_FUNCTION (this);
  return m_eifsNoDifs;
}

void
DcfManager::Add (DcfState *dcf)
{
  NS_LOG_FUNCTION (this << dcf);
  m_states.push_back (dcf);
	dcf->m_dcfLogFor = m_dcfLog;
}

Time
DcfManager::MostRecent (Time a, Time b) const
{
  return Max (a, b);
}
Time
DcfManager::MostRecent (Time a, Time b, Time c) const
{
  Time retval;
  retval = Max (a, b);
  retval = Max (retval, c);
  return retval;
}
Time
DcfManager::MostRecent (Time a, Time b, Time c, Time d) const
{
  Time e = Max (a, b);
  Time f = Max (c, d);
  Time retval = Max (e, f);
  return retval;
}
Time
DcfManager::MostRecent (Time a, Time b, Time c, Time d, Time e, Time f) const
{
  Time g = Max (a, b);
  Time h = Max (c, d);
  Time i = Max (e, f);
  Time k = Max (g, h);
  Time retval = Max (k, i);
  return retval;
}

Time
DcfManager::MostRecent (Time a, Time b, Time c, Time d, Time e, Time f, Time g) const
{
  Time h = Max (a, b);
  Time i = Max (c, d);
  Time j = Max (e, f);
  Time k = Max (h, i);
  Time l = Max (j, g);
  Time retval = Max (k, l);
  return retval;
}

bool
DcfManager::IsBusy (void) const
{
  NS_LOG_FUNCTION (this);
  // PHY busy
  if (m_rxing)
    {
      return true;
    }
  Time lastTxEnd = m_lastTxStart + m_lastTxDuration;
  if (lastTxEnd > Simulator::Now ())
    {
      return true;
    }
  // NAV busy
  Time lastNavEnd = m_lastNavStart + m_lastNavDuration;
  if (lastNavEnd > Simulator::Now ())
    {
      return true;
    }
  return false;
}


void
DcfManager::RequestAccess (DcfState *state)
{
  NS_LOG_FUNCTION (this << state);
  NS_LOG_DEBUG("1 RequestAccess");
  // Deny access if in sleep mode
  if (m_sleeping)
    return;
  UpdateBackoff ();
  NS_ASSERT (!state->IsAccessRequested ());
  state->NotifyAccessRequested ();
  /**
   * If there is a collision, generate a backoff
   * by notifying the collision to the user.
   */
  if (state->GetBackoffSlots () == 0
      && IsBusy ())
    {
      MY_DEBUG ("medium is busy: collision");
      /* someone else has accessed the medium.
       * generate a backoff.
       */

			
      state->NotifyCollision ();
    }
  DoGrantAccess ();
  DoRestartAccessTimeoutIfNeeded ();
	NS_LOG_DEBUG("JYP: Finish");
}

void
DcfManager::DoGrantAccess (void)
{
  NS_LOG_FUNCTION (this);
  NS_LOG_DEBUG("1 DoGrantAccess");
	
  uint32_t k = 0;
  for (States::const_iterator i = m_states.begin (); i != m_states.end (); k++)
    {
      DcfState *state = *i;
	  NS_LOG_DEBUG("access requested: " << state->IsAccessRequested() << ", GetBackoffEndFor: " << GetBackoffEndFor(state) << ", Now: " << Simulator::Now());
			if (state->IsAccessRequested() && m_low->m_precedeTransition && m_low->m_emlsrLike && Simulator::Now () > Seconds(4)){ 
				NS_ASSERT(false);
				Time now = Simulator::Now ();
				Time expectedBackoffDelay = GetBackoffEndFor(state) - now;
				Time delay;

				Time transitionDelay = m_low->GetPrecedeTransitionDelay(expectedBackoffDelay);
				if (expectedBackoffDelay > transitionDelay)
					delay = expectedBackoffDelay - transitionDelay;
				else
					delay = Seconds(0);

				Time precedeStartTime = now + delay; 

				if (m_precedeTransitionTimer.IsRunning()){
					m_precedeTransitionTimer.Cancel();
				}
				//Time idle = GetAccessGrantStart();
				NS_LOG_DEBUG("CHECK " << transitionDelay << " " << delay);
				NS_LOG_DEBUG(Simulator::Now () << " " <<m_low->GetAddress() <<" PrecedeStart time call " << precedeStartTime - now);
				NS_LOG_DEBUG("Expected backoff end delay " << expectedBackoffDelay );
				m_precedeTransitionTimer = Simulator::Schedule (precedeStartTime - now, &DcfManager::PrecedeTransition, this, state);		
			}

			if (state->IsAccessRequested() && m_low->m_emlsrLike && false && Simulator::Now () > Seconds(4)){ //TNET emlsr (
				Time now = Simulator::Now ();
				Time expectedBackoffDelay = GetBackoffEndFor(state) - now;

				m_low->GetPrecedeTransitionDelay(expectedBackoffDelay);
			}


      if (state->IsAccessRequested ()
          && GetBackoffEndFor (state) <= Simulator::Now () )
        {



					if (m_lastMultiLinkRxEnd > Simulator::Now()){
							NS_LOG_DEBUG(m_multiLinkRxTimeout.GetTs() << " " << m_lastMultiLinkRxEnd);
							NS_LOG_FUNCTION("Call NotifyMultiLinkRxEndNow()");
						if (m_multiLinkRxTimeout.IsRunning()){
								m_multiLinkRxTimeout.Cancel();
						}
						m_multiLinkRxTimeout = Simulator::Schedule (m_lastMultiLinkRxEnd - Simulator::Now(),
								&DcfManager::NotifyMultiLinkRxEndNow, this);
						return;
					}

					// IoTJ
					{

					
					uint8_t indx = m_low->GetPhy()->GetObject<YansWifiPhy>()->GetLinkIndx();
					bool link_select;
					NS_LOG_DEBUG(static_cast<int>(indx));
					if (m_update_indx > 2){
						link_select = true;	
					}else if (indx == m_update_indx){

						link_select = true;
					}else{
						link_select = false;
					}
						
					if (Simulator::Now () > Seconds(4) && m_non_str && m_low->GetPhy()->GetObject<YansWifiPhy>()->m_alwaysMLTx){ // 241232 TNET

						Time a = m_stt(this, &(m_dcfLog->TL));

						Time delay;
						if (a < Simulator::Now ()){
							if (next->GetBackoffEndFor () != Seconds(0)){
								delay = next->GetBackoffEndFor() - Simulator::Now () ;
								if (m_sTTTimeout.IsRunning())
									m_sTTTimeout.Cancel();
								m_sTTTimeout = Simulator::Schedule (delay, &DcfManager::AccessTimeout, this);
								i++;
								continue;
							}else{

								state->NotifySyncMultiTx(false);
							}
						}else if (a> Simulator::Now ()){
							delay = a - Simulator::Now () ;
							if (m_sTTTimeout.IsRunning())
								m_sTTTimeout.Cancel();
							m_sTTTimeout = Simulator::Schedule (delay, &DcfManager::AccessTimeout, this);
							i++;
							continue;
						}else{
							state->NotifySyncMultiTx(true);
							state->m_lastSyncMultiTx = Simulator::Now();
						}
					}
					else if (m_STTPropertyOn && m_non_str && link_select ){
						NS_LOG_DEBUG("For STT" << this<< " " << Simulator::Now());
						Time a = m_stt(this, &(m_dcfLog->TL));
						if (a > Simulator::Now()){
      				//Time expectedBackoffDelay = GetBackoffEndFor (state) - Simulator::Now ();

							state->m_lastWaitOtherLinkBackoffEndStart = Simulator::Now();
							state->m_lastWaitOtherLinkBackoffEndDuration = a - Simulator::Now();
						
							if (m_sTTTimeout.IsRunning())
								m_sTTTimeout.Cancel();
							m_sTTTimeout = Simulator::Schedule (a-Simulator::Now(), &DcfManager::AccessTimeout, this);
							MY_DEBUG("Wait other link\t"<< Simulator::Now().GetMicroSeconds()<<"\t"
									<<a.GetMicroSeconds() << "\t" << (a-Simulator::Now()).GetMicroSeconds());
							NS_LOG_DEBUG("Wait until other links' backoff counter go to zero");	
							i++;
							continue;
						}
						else if (a==Simulator::Now()){
							state->NotifySyncMultiTx(true);
							state->m_lastSyncMultiTx = Simulator::Now();
						}else{
							state->NotifySyncMultiTx(false);
						}
					}else{
						Time a =Seconds(0);
						if (m_non_str){
							 a = m_stt(this, &(m_dcfLog->TL));
						}
						if (a == Simulator::Now()){
							state->NotifySyncMultiTx(true);
							state->m_lastSyncMultiTx = Simulator::Now();
						}else{
							state->NotifySyncMultiTx(false);
						}
					}
					if (m_lastMultiLinkTxStart == Simulator::Now())
					{
						num_multiTx++;
					}
					else
					{
						num_singleTx++;
					}
					if (test_bool){
					}
					if (m_STTPropertyOn){
						m_STTPropertyOff = Simulator::Now();
					}else{
					}
					m_STTPropertyOn = false;
				}


          /**
           * This is the first dcf we find with an expired backoff and which
           * needs access to the medium. i.e., it has data to send.
           */
          MY_DEBUG ("dcf " << k << " needs access. backoff expired. access granted. slots=" << state->GetBackoffSlots ());
          i++; // go to the next item in the list.
          k++;
          std::vector<DcfState *> internalCollisionStates;
          for (States::const_iterator j = i; j != m_states.end (); j++, k++)
            {
              DcfState *otherState = *j;
              if (otherState->IsAccessRequested ()
                  && GetBackoffEndFor (otherState) <= Simulator::Now ())
                {
                  MY_DEBUG ("dcf " << k << " needs access. backoff expired. internal collision. slots=" <<
                            otherState->GetBackoffSlots ());
                  /**
                   * all other dcfs with a lower priority whose backoff
                   * has expired and which needed access to the medium
                   * must be notified that we did get an internal collision.
                   */
                  internalCollisionStates.push_back (otherState);
                }
            }

          /**
           * Now, we notify all of these changes in one go. It is necessary to
           * perform first the calculations of which states are colliding and then
           * only apply the changes because applying the changes through notification
           * could change the global state of the manager, and, thus, could change
           * the result of the calculations.
           */

          state->NotifyAccessGranted ();
          for (std::vector<DcfState *>::const_iterator k = internalCollisionStates.begin ();
               k != internalCollisionStates.end (); k++)
            {
              (*k)->NotifyInternalCollision ();
            }
          break;
        }
      i++;
    }
}

void
DcfManager::AccessTimeout (void)
{
  NS_LOG_FUNCTION (this);
  NS_LOG_DEBUG("1 AccessTimeout");
  UpdateBackoff ();
  DoGrantAccess ();
  DoRestartAccessTimeoutIfNeeded ();
}

Time
DcfManager::GetAccessGrantStart (void) const
{
  NS_LOG_FUNCTION (this);
  Time rxAccessStart;
  if (!m_rxing)
    {
      rxAccessStart = m_lastRxEnd + m_sifs;
      if (!m_lastRxReceivedOk)
        {
	  			NS_LOG_DEBUG("EIFS used instead of DIFS");
          rxAccessStart += m_eifsNoDifs;
        }
    }
  else
    {
      rxAccessStart = m_lastRxStart + m_lastRxDuration + m_sifs;
    }
  Time busyAccessStart = m_lastBusyStart + m_lastBusyDuration + m_sifs;
  Time txAccessStart = m_lastTxStart + m_lastTxDuration + m_sifs;
  Time navAccessStart = m_lastNavStart + m_lastNavDuration + m_sifs;
  Time ackTimeoutAccessStart = m_lastAckTimeoutEnd + m_sifs;
  Time ctsTimeoutAccessStart = m_lastCtsTimeoutEnd + m_sifs;
  Time switchingAccessStart = m_lastSwitchingStart + m_lastSwitchingDuration + m_sifs;

	Time multiLinkTxStart = m_lastMultiLinkTxStart + m_lastMultiLinkTxDuration + m_eifsNoDifs;//m_sifs+ m_sifs; //+ MicroSeconds(32); // IoTJ

	Time multiLinkBeforeTxStart = m_secondToLastMultiLinkTxStart + m_secondToLastMultiLinkTxDuration + m_sifs+ m_sifs+ MicroSeconds(32);	Time multiLinkRxStart = m_lastMultiLinkRxEnd; // IoTJ

  Time accessGrantedStart = MostRecent (rxAccessStart,
                                        busyAccessStart,
                                        txAccessStart,
                                        navAccessStart,
                                        ackTimeoutAccessStart,
                                        ctsTimeoutAccessStart,
                                        switchingAccessStart
                                        );
	accessGrantedStart = MostRecent (accessGrantedStart , multiLinkBeforeTxStart);

	//TNET emlsr-like
	accessGrantedStart = MostRecent (accessGrantedStart , m_endLinkSwitchDelay+m_sifs);
	
	// msd timer
	if (m_msdTimer.IsRunning()){
		accessGrantedStart = MostRecent ( accessGrantedStart, m_msdTimerEndTime);
	}
	if (m_disableLink.IsRunning()){
		accessGrantedStart = MostRecent ( accessGrantedStart, Simulator::Now () + Seconds(1));
	}

	if ( accessGrantedStart < multiLinkRxStart ){
		NS_LOG_INFO(this << " " << Simulator::Now() << " New code | accessGrantedStart: " 
				<<accessGrantedStart << " , multiLinkRxStart: " << multiLinkRxStart 
				<<" , diff: " << multiLinkRxStart- accessGrantedStart );
	}
	//accessGrantedStart = MostRecent (accessGrantedStart, multiLinkRxStart);
  if (m_lastMultiLinkTxStart != Simulator::Now () ) // error 
	{
		accessGrantedStart = MostRecent (accessGrantedStart, multiLinkTxStart); // IoTJ
	} else{
		NS_LOG_DEBUG("Multi-link transmission");
	}

  NS_LOG_INFO ("access grant start=" << accessGrantedStart <<
               ", rx access start=" << rxAccessStart <<
               ", busy access start=" << busyAccessStart <<
               ", tx access start=" << txAccessStart <<
               ", nav access start=" << navAccessStart << 
               ", ack timeout access start=" << ackTimeoutAccessStart <<
               ", cts timeout access start=" << ctsTimeoutAccessStart <<
               ", switching access start=" << switchingAccessStart <<
							 ", multi link transmission start="<<multiLinkTxStart <<
							 ", multi link Before transmission start="<<multiLinkBeforeTxStart);
  return accessGrantedStart;
}

Time
DcfManager::GetAccessGrantStart (bool a) const
{
  NS_LOG_FUNCTION (this);
  Time rxAccessStart;
  if (!m_rxing)
    {
      rxAccessStart = m_lastRxEnd + m_sifs;
      if (!m_lastRxReceivedOk)
        {
	  NS_LOG_DEBUG("EIFS used instead of DIFS");
          rxAccessStart += m_eifsNoDifs;
        }
    }
  else
    {
      rxAccessStart = m_lastRxStart + m_lastRxDuration + m_sifs;
    }
  Time busyAccessStart = m_lastBusyStart_temp + m_lastBusyDuration_temp + m_sifs;
  Time txAccessStart = m_lastTxStart + m_lastTxDuration + m_sifs;
  Time navAccessStart = m_lastNavStart + m_lastNavDuration + m_sifs;
  Time ackTimeoutAccessStart = m_lastAckTimeoutEnd + m_sifs;
  Time ctsTimeoutAccessStart = m_lastCtsTimeoutEnd + m_sifs;
  Time switchingAccessStart = m_lastSwitchingStart + m_lastSwitchingDuration + m_sifs;

  Time accessGrantedStart = MostRecent (rxAccessStart,
                                        busyAccessStart,
                                        txAccessStart,
                                        navAccessStart,
                                        ackTimeoutAccessStart,
                                        ctsTimeoutAccessStart,
                                        switchingAccessStart
                                        );

  NS_LOG_INFO ("access grant start=" << accessGrantedStart <<
               ", rx access start=" << rxAccessStart <<
               ", busy access start=" << busyAccessStart <<
               ", tx access start=" << txAccessStart <<
               ", nav access start=" << navAccessStart << 
               ", ack timeout access start=" << ackTimeoutAccessStart <<
               ", cts timeout access start=" << ctsTimeoutAccessStart <<
               ", switching access start=" << switchingAccessStart);
  return accessGrantedStart;
}

Time
DcfManager::GetBackoffStartFor (DcfState *state)
{
  NS_LOG_FUNCTION (this << state);
	Time mostRecentEvent = MostRecent (state->GetBackoffStart (),
			GetAccessGrantStart () + MicroSeconds (state->GetAifsn () * m_slotTimeUs));
	NS_LOG_INFO("GetBackoffStartFor " << state->GetBackoffStart() << " " << GetAccessGrantStart () << " "
			<< MicroSeconds (state->GetAifsn()*m_slotTimeUs));
	return mostRecentEvent;
}

Time
DcfManager::GetBackoffEndFor (DcfState *state)
{
  NS_LOG_INFO("GetBackoffEndFor " << GetBackoffStartFor(state) << " " << MicroSeconds(state->GetBackoffSlots()*m_slotTimeUs));
  return GetBackoffStartFor (state) + MicroSeconds (state->GetBackoffSlots () * m_slotTimeUs);
}
Time
DcfManager::GetBackoffEndFor (void)
{
  Time endTime = Seconds(0);
  bool initialize = true;
  for (States::const_iterator i = m_states.begin (); i != m_states.end (); i++)
    {
      DcfState *state = *i;
	  Time tmp = GetBackoffEndFor(state);
      if (state->IsAccessRequested ()
          && (tmp >= Simulator::Now ()) )
        {
			if (initialize) {
				endTime = tmp;
				initialize = false;
			}
			if (endTime > tmp) {
				endTime = tmp;
			}
		}
	}
  return endTime;
}
void
DcfManager::GetBackoffEndSave(){
  Time endTime = Seconds(0);
  bool initialize = true;

  for (States::const_iterator i = m_states.begin (); i != m_states.end (); i++)
    {
      DcfState *state = *i;
	  Time tmp = GetBackoffEndFor(state);
      if (state->IsAccessRequested ()
          && (tmp >= Simulator::Now ()) )
        {
			if (initialize) {
				endTime = tmp;
				initialize = false;
				m_savedState = state;
			}
			if (endTime > tmp) {
				endTime = tmp;
				m_savedState = state;
			}
		}
	}
	m_forcefullyTransmitTime = endTime;
}

void
DcfManager::ForcefullyTransmit(){

	if (m_savedState->IsAccessRequested()){
		Time a =Seconds(0);
		if (m_non_str){
			a = m_stt(this, &(m_dcfLog->TL));
		}
		if (a == Simulator::Now()){
			m_savedState->NotifySyncMultiTx(true);
			m_savedState->m_lastSyncMultiTx = Simulator::Now();
		}else if (Simulator::Now () > Seconds(4) && m_non_str && m_low->GetPhy()->GetObject<YansWifiPhy>()->m_alwaysMLTx){ 
			return;
		}else if(a > Simulator::Now () && m_STTPropertyOn){
			return;
		}else{
			m_savedState->NotifySyncMultiTx(false);
		}
		m_savedState->NotifyAccessGranted ();
	}
}

void
DcfManager::UpdateBackoff (void)
{
  NS_LOG_FUNCTION (this);
  uint32_t k = 0;
  for (States::const_iterator i = m_states.begin (); i != m_states.end (); i++, k++)
    {
      DcfState *state = *i;

      Time backoffStart = GetBackoffStartFor (state);
			if (k==3)
			NS_LOG_DEBUG(Simulator::Now() <<" "<< this << " "
							 	<< static_cast<int>(k) <<" Idle time " << 	state->m_channelIdle[1] <<" " << state->m_channelIdleForMLD[1][0]
								<< " " << backoffStart);

			if (preamble_no_count){
				if (Simulator::Now() >= m_lastMultiLinkRxStart){
					backoffStart = MostRecent (backoffStart, m_lastMultiLinkRxEnd) ;
				}
			}
      if (backoffStart <= Simulator::Now ())
        {
          uint32_t nus = (Simulator::Now () - backoffStart).GetMicroSeconds ();
          uint32_t nIntSlots = nus / m_slotTimeUs;
          uint32_t n = std::min (nIntSlots, state->GetBackoffSlots ());
					if (nIntSlots > state->GetBackoffSlots()&& state->IsAccessRequested()){
					}
          MY_DEBUG ("dcf " << k << " dec backoff slots=" << n);
          Time backoffUpdateBound = backoffStart + MicroSeconds (n * m_slotTimeUs);
      		//uint32_t remainingSlots = state->GetBackoffSlots ();
          state->UpdateBackoffSlotsNow (n, backoffUpdateBound);
					if (backoffUpdateBound != Simulator::Now() && state->IsAccessRequested()){
						//		(Simulator::Now() - backoffUpdateBound).GetMicroSeconds());
					}
					if (n > 0 ){
						/*std::cout<<this << "  " << Simulator::Now() << "Update backoff slots " 
								<< static_cast<int> (remainingSlots)<< " - " << static_cast<int> (n)
								<< " (" << static_cast<int>(nIntSlots) << ")"<< std::endl;
								*/
					}
					
					if (k==3 && m_wei!=0){
					// IoTJ
					Time period = MilliSeconds( 5000 ); // 5000->400
					if (Simulator::Now () > period * state->m_channelIdleCounter ){
						for (int i = 4 ; i > 0 ; i--){
							state->m_channelIdle[i] = state->m_channelIdle[i-1];
							for (uint8_t j = 0 ; j < MAX_MLD ; j++){
								state->m_channelIdleForMLD[i][j] = state->m_channelIdleForMLD[i-1][j];
							}
						}

						NS_LOG_DEBUG(Simulator::Now() <<" Update time "<< this 
							 << " Idle time " << 	state->m_channelIdle[2] <<  " " << state->m_channelIdle[1]
							 << " -> " << NanoSeconds(state->m_channelIdle[1].GetNanoSeconds()*m_wei
																			+ state->m_channelIdle[2].GetNanoSeconds()*(1-m_wei)));
						NS_LOG_DEBUG(Simulator::Now() <<" Update time "<< this 
							 << " MLD time " << 	state->m_channelIdleForMLD[2][1] <<  " " << state->m_channelIdleForMLD[1][1]
							 << " -> " << NanoSeconds(state->m_channelIdleForMLD[1][1].GetNanoSeconds()*m_wei
																			+ state->m_channelIdleForMLD[2][1].GetNanoSeconds()*(1-m_wei)));


						state->m_channelIdle[1] = NanoSeconds(state->m_channelIdle[1].GetNanoSeconds()*m_wei
																			+ state->m_channelIdle[2].GetNanoSeconds()*(1-m_wei));
						for (uint8_t j = 0 ; j < MAX_MLD ; j++){
							state->m_channelIdleForMLD[1][j] = NanoSeconds(state->m_channelIdleForMLD[1][j].GetNanoSeconds()*m_wei
																				+ state->m_channelIdleForMLD[2][j].GetNanoSeconds()*(1-m_wei));
						}
						NS_LOG_DEBUG(Simulator::Now() << " Update Ratio " << this
								<< " Prev. " << (double)state->m_channelIdleForMLD[2][1].GetMicroSeconds() /
								state->m_channelIdle[2].GetMicroSeconds() 
								<< " Now " <<  (double)state->m_channelIdleForMLD[1][1].GetMicroSeconds() /
								state->m_channelIdle[1].GetMicroSeconds() );

						state->m_channelIdleCounter +=1;
						state->m_channelIdle[0]=MicroSeconds(0);
						for (uint8_t j = 0 ; j < MAX_MLD ; j++){
							state->m_channelIdleForMLD[0][j] = MicroSeconds(0);
						}
					}
					if (Simulator::Now() > Seconds(4)){
						Time IdleStart = MostRecent(backoffStart, state->m_channelIdleBound);	
						Time UpdateTime = Simulator::Now () - IdleStart; 
						NS_ASSERT ( UpdateTime >= MicroSeconds(0));
						if (UpdateTime > MicroSeconds(0)){
							state->m_channelIdle[0] = state->m_channelIdle[0] + UpdateTime ;
							if (Simulator::Now() <= m_unlog)
								state->m_channelIdleSave = state->m_channelIdleSave + UpdateTime;
							else if (Simulator::Now () > m_fromMLD){
								for (uint8_t j = 0 ; j < MAX_MLD ; j++ ){
									state->m_channelIdleForMLD[0][j] = state->m_channelIdleForMLD[0][j] +state->m_channelIdleSave+ UpdateTime ;
								}
								state->m_channelIdleSave = MicroSeconds(0);
							}else if (Simulator::Now () <= m_fromMLD){
								for ( uint8_t j = 0 ; j < MAX_MLD ; j ++){
									if (j!=m_srcMLD){
										NS_ASSERT(state->m_channelIdleSave==MicroSeconds(0));
										state->m_channelIdleForMLD[0][j] = state->m_channelIdleForMLD[0][j] +state->m_channelIdleSave+ UpdateTime ;
									}
								}
							}
							state->m_channelIdleBound = Simulator::Now(); 
							NS_LOG_DEBUG (this <<  " " << Simulator::Now () 
									<< " " << UpdateTime <<   " " << state->m_channelIdle[0]);
						}

					}

				} // 
					// end

					state->m_log_accumulate_bc_discount[0] += n;
					
        }
			// IoTJ
			{
				Time update_time = GetAccessGrantStart (true) + MicroSeconds (state->GetAifsn () * m_slotTimeUs);
				update_time = MostRecent(update_time, state->repository_update_time);
				if( update_time <= Simulator::Now()  && state->IsAccessRequested()){

					uint32_t nus = (Simulator::Now () - update_time).GetMicroSeconds ();
					uint32_t nIntSlots = nus / m_slotTimeUs;
					//Time backoffUpdateBound = backoffStart + MicroSeconds (nIntSlots * m_slotTimeUs);
					NS_LOG_DEBUG(Simulator::Now () << " Now: " << static_cast<int>(state->repository_bc_discount)<<" Update time " << update_time<< " Bc discount "<<static_cast<int>(nIntSlots)<< " " << this);

					state->repository_update_time = update_time + MicroSeconds(m_slotTimeUs * nIntSlots);
					state->repository_bc_discount += nIntSlots; // information can be duplicated, so need to control by using time	
				}
			}
    }
}
// IoTJ
Time
DcfManager::UpdateMLDBackoff (DcfLog::TimeLog * TL){
	UpdateBackoff();
	uint8_t k=0;
	bool tx_exist = false;

	bool syncMultiTx=false;
	Time ret = MicroSeconds (0);
	
	Time RxEnd = MicroSeconds(0);
  RxEnd = m_lastRxEnd + m_sifs;
  if ((!m_rxing))
    {
      if (!m_lastRxReceivedOk)
        {
	  			NS_LOG_DEBUG("EIFS used instead of DIFS");
          RxEnd += m_eifsNoDifs;
        }
    }
		 // 2106xx IoTJ
		if (m_lastRxReceivedOk){
			/**
			 * After receive the packet(dst!=mine), dev set the NAV to protect the ACK 
			 * Thus, dev doesn't record the ACK receiving.
			 * So, we increase the RX End value in above case
			 **/ 
			if (m_lastNavStart == m_lastRxEnd && m_lastNavDuration <= m_eifsNoDifs){
				//RxEnd += m_eifsNoDifs;
				RxEnd += m_eifsNoDifs;
			}
		}
		TL->RxEnd = RxEnd;
		 // end

	for (States::const_iterator i = m_states.begin(); i!= m_states.end() ; i++, k++)
	{

		Time temp;
		DcfState *state = *i;
		
		if (state->IsAccessRequested ()){
			tx_exist = true;	

			Time backoffEnd = GetBackoffEndFor (state);
			if (m_pScheme) {
				if (backoffEnd > Simulator::Now() &&
						//GetAccessGrantStart () <= MostRecent(RxEnd, 
						GetBackoffStartFor (state) <= MostRecent(RxEnd, 
							Simulator::Now() + m_sifs) + MicroSeconds(state->GetAifsn() * m_slotTimeUs)){
						//Log
						TL->IdleStart = GetAccessGrantStart();
						temp = backoffEnd;	
				}else if (backoffEnd <= Simulator::Now()){
					temp = backoffEnd;
				}else if (GetAccessGrantStart () > Simulator::Now()){
					temp = Simulator::Now() - MicroSeconds(1);
					NS_LOG_DEBUG("c "<< GetAccessGrantStart() 
						<< " " << Simulator::Now()
						<<" " << Simulator::Now()+m_sifs + MicroSeconds(state->GetAifsn() * m_slotTimeUs));

				/* IoTJ
				 * Return the last time of Receiving
				 */
					static int count=0;
					if (m_resolveSTR && (m_lastMultiLinkTxStart + m_lastMultiLinkTxDuration == m_lastBusyStart)){
						temp = m_lastBusyStart + m_lastBusyDuration;
						count++;
						NS_LOG_DEBUG("# of Resolve STR " << static_cast<int> (count));
					}
				}
				if (ret == MicroSeconds(0)){
					ret = temp;
				}else{
					ret = Min(ret, temp);
				}
			}
			else{
				if (m_forcefullyTransmitTime == Simulator::Now()){
					temp = Simulator::Now();
				}else if (backoffEnd > Simulator::Now() && GetBackoffStartFor (state) <= Simulator::Now()){
					temp = backoffEnd;	
				}else if (backoffEnd <= Simulator::Now()){
					//temp = backoffEnd;
					temp = Simulator::Now();
				}else if (GetAccessGrantStart () > Simulator::Now()){
					temp = Simulator::Now() - MicroSeconds(1);
				}
				if (ret == MicroSeconds(0)){
					ret = temp;
				}else{
					ret = Min(ret, temp);
				}
			}
		}else if (state->m_lastSyncMultiTx == Simulator::Now()){
			syncMultiTx=true;
			ret = Simulator::Now();
		}
	}


	if ( (tx_exist && m_STTPropertyOn) || syncMultiTx ){
		NS_LOG_DEBUG(this<< " A " << ret << " " << Simulator::Now() << " " <<  ret-Simulator::Now());
		return ret;
	}else if ((!m_STTPropertyOn ) && ret==Simulator::Now() ){
		return ret;
	}else if ((!m_STTPropertyOn) && ( m_STTPropertyOff < Simulator::Now())){
		// not transmit packet right now
		NS_LOG_DEBUG(this<< " B " << m_lastTxStart << Simulator::Now() << m_lastTxStart-Simulator::Now());
		return m_lastTxStart + m_lastTxDuration;
	}
	else{
		NS_LOG_DEBUG(this<< " C " << m_lastTxStart << Simulator::Now() << m_lastTxStart-Simulator::Now());
		return m_lastTxStart;
	}
}
void
DcfManager::DoRestartAccessTimeoutIfNeeded (void)
{
  NS_LOG_FUNCTION (this);
  /**
   * Is there a DcfState which needs to access the medium, and,
   * if there is one, how many slots for AIFS+backoff does it require ?
   */
  bool accessTimeoutNeeded = false;
  Time expectedBackoffEnd = Simulator::GetMaximumSimulationTime ();

	// IoTJ
	if (m_multiLinkRxTimeout.IsRunning())
	{
		return;
	}
	NS_LOG_DEBUG(Simulator::Now() << " DoRestartAccessTimeout " << this);
  for (States::const_iterator i = m_states.begin (); i != m_states.end (); i++)
    {
      DcfState *state = *i;
      if (state->IsAccessRequested ())
        {
          Time tmp = GetBackoffEndFor (state);
					if (m_sTTTimeout.IsRunning() ) return;
					NS_LOG_DEBUG(Simulator::Now() << " my indx : " << static_cast<int> (state->m_lId) << ", "<< tmp);
          if ( tmp > Simulator::Now () )
            {
              accessTimeoutNeeded = true;
              expectedBackoffEnd = std::min (expectedBackoffEnd, tmp);
            }
					NS_LOG_DEBUG(Simulator::Now () << " Set TimeOut: "<< static_cast<int> (state->m_lId) << " " <<  expectedBackoffEnd);
        }
    }

  if (accessTimeoutNeeded)
    {
      MY_DEBUG ("expected backoff end=" << expectedBackoffEnd);
      Time expectedBackoffDelay = expectedBackoffEnd - Simulator::Now ();
      NS_LOG_DEBUG ("1 expected backoff end=" << expectedBackoffEnd << " delay=" << expectedBackoffDelay);
      if (m_accessTimeout.IsRunning ()
          && Simulator::GetDelayLeft (m_accessTimeout) > expectedBackoffDelay)
        {
          m_accessTimeout.Cancel ();
        }
      if (m_accessTimeout.IsExpired ())
        {
          m_accessTimeout = Simulator::Schedule (expectedBackoffDelay,
                                                 &DcfManager::AccessTimeout, this);
        }
    }
	NS_LOG_DEBUG("DoRestartAccessTimeout Finish");
}

void
DcfManager::NotifyRxStartNow (Time duration)
{
  NS_LOG_FUNCTION (this << duration);
  MY_DEBUG ("rx start for=" << duration);
	
	LossChannelDueToWaitOtherLink ();
  UpdateBackoff ();

  m_lastRxStart = Simulator::Now ();
  m_lastRxDuration = duration;
  m_lastRxReceivedOk = true;
  m_rxing = true;
	/*
	* Log for debug
	*/
	{
		for (States::const_iterator i = m_states.begin(); i != m_states.end(); i++){
			DcfState *state = *i;
			if (state->IsAccessRequested()) {
			NS_LOG_DEBUG("Aifsn " << static_cast<int>( state->GetAifsn()));
			NS_LOG_DEBUG("SlotTime "<< m_slotTimeUs);
				m_bcLog(Simulator::Now(), state->GetBackoffSlots());
				if (state->m_lastWaitOtherLinkBackoffEndStart + state->m_lastWaitOtherLinkBackoffEndDuration > Simulator::Now()){
					state->m_lastWaitOtherLinkBackoffEndDuration = Simulator::Now() - state->m_lastWaitOtherLinkBackoffEndStart;
					m_stateLog (state->m_lastWaitOtherLinkBackoffEndStart, Simulator::Now() - state->m_lastWaitOtherLinkBackoffEndStart, WifiPhy::SLEEP);
					m_dcfLog->m_lost(Simulator::Now(),0,
							Simulator::Now() - m_dcfLog->TL.IdleStart,
							Simulator::Now() - state->m_lastWaitOtherLinkBackoffEndStart);

					state->PickNewBackoff();	
					NS_LOG_DEBUG("Miss the transmission opportunity");

				}
			}
		}	
	}
}
void
DcfManager::NotifyRxEndOkNow (void)
{
  NS_LOG_FUNCTION (this);
  MY_DEBUG ("rx end ok");
  m_lastRxEnd = Simulator::Now ();
  m_lastRxDuration = m_lastRxEnd - m_lastRxStart;
  m_lastRxReceivedOk = true;
  m_rxing = false;

	m_log_time[1] += m_lastRxDuration;


  UpdateBackoff ();
  DoRestartAccessTimeoutIfNeeded ();
}
void
DcfManager::NotifyRxEndErrorNow (void)
{
  NS_LOG_FUNCTION (this);
  MY_DEBUG ("rx end error");
  m_lastRxEnd = Simulator::Now ();
  m_lastRxDuration = m_lastRxEnd - m_lastRxStart;
  m_lastRxReceivedOk = false;
  m_rxing = false;

	m_log_time[1] += m_lastRxDuration;


  UpdateBackoff();
  DoRestartAccessTimeoutIfNeeded ();
}
void
DcfManager::NotifyTxStartNow (Time duration)
{
  NS_LOG_FUNCTION (this << duration);
	NS_LOG_DEBUG (this <<":"<<Simulator::Now()<<":"<<duration);

	/* IoTJ
	 */
	if (next!=NULL )
		Simulator::Schedule (MicroSeconds(2), &DcfManager::CheckState, this->next);

	
  if (m_rxing)
    {
      m_lastRxEnd = Simulator::Now ();
      m_lastRxDuration = m_lastRxEnd - m_lastRxStart;
      m_lastRxReceivedOk = true;
      m_rxing = false;
    }
  MY_DEBUG ("tx start for " << duration);
  UpdateBackoff ();
  m_lastTxStart = Simulator::Now ();
  m_lastTxDuration = duration;

	m_log_time[3] += duration;
	// IoTJ
	/**
	 * Now, we annoticate transmission to another link (DcfStateManager).
	 */

	m_dcfLog->m_Tx(Simulator::Now(), duration);	

	if (m_lastMultiLinkTxStart == Simulator::Now()){
		m_dcfLog->m_multiTx(Simulator::Now(), duration);
		m_low->m_flag_multi=true;
		m_log_multiTx++;
		NS_LOG_DEBUG("Multi transmission");
		m_txState = DcfManager::MultiTx;
	}else{
		m_low->m_flag_multi=false;
		if (Simulator::Now () == m_lastEarlyTerminateTime){
			m_txState = DcfManager::EarlyTerminate;
		}else{
			m_txState = DcfManager::Default;
		}
	}

	
	{
		if (Simulator::Now () > m_lastMultiLinkRxStart 
				&& Simulator::Now() < m_lastMultiLinkRxEnd2
				&& duration > MicroSeconds(32)){
			NS_LOG_DEBUG("Now::\t" <<Simulator::Now());	
			NS_LOG_DEBUG("TxEnd::\t" << Simulator::Now() + duration);
			NS_LOG_DEBUG("MRxS::\t"<<m_lastMultiLinkRxStart);	
			NS_LOG_DEBUG("MRxE::\t"<<m_lastMultiLinkRxEnd2);	
			NS_LOG_DEBUG(m_lastMultiLinkRxEnd2 - Simulator::Now());
			/*
			 * the case where the given duration is exceeded due to retransmission.
			 */
			if (m_lastMultiLinkRxEnd2 < Simulator::Now() + duration){
				NS_LOG_DEBUG(this << " "<< Simulator::Now() << " " << test_time);
				NS_LOG_DEBUG(this << " " << "Multilink Rx Start::" << m_lastMultiLinkRxStart);
				NS_LOG_DEBUG(this << " "<< "abcde "<<  m_test_count++<< " "<< duration << " " 
						<<Simulator::Now()+duration - m_lastMultiLinkRxEnd2); 
			}
		}
	}

}
void
DcfManager::NotifyMaybeCcaBusyStartNow (Time duration)
{
  NS_LOG_FUNCTION (this << duration);
  MY_DEBUG ("busy start for " << duration);
	
	LossChannelDueToWaitOtherLink ();

  UpdateBackoff ();


	// IoTJ 
	/*
	 * If reception is started during the transmission of another link (STR),
	 * the CCA start time shall be after transmission of the other link.
	 */
	Time now = Simulator::Now();
	if (now < m_lastMultiLinkTxStart + m_lastMultiLinkTxDuration ){
		if ( (now + duration ) > (m_lastMultiLinkTxStart + m_lastMultiLinkTxDuration)){
			m_lastBusyDuration = (now + duration) - (m_lastMultiLinkTxStart + m_lastMultiLinkTxDuration);
			m_lastBusyStart = m_lastMultiLinkTxStart + m_lastMultiLinkTxDuration;
			if (m_eeta == true)	{
				test_time = Simulator::Now() + duration;
				DcfManager * dcf = this;
				dcf = dcf->next;
				
			}
		}
	}else{
			m_lastBusyStart = Simulator::Now ();
			m_lastBusyDuration = duration;
	}
		
	m_lastBusyStart_temp = Simulator::Now();
	m_lastBusyDuration_temp = duration;
}


void
DcfManager::NotifySwitchingStartNow (Time duration)
{
  NS_LOG_FUNCTION (this << duration);
	LossChannelDueToWaitOtherLink ();
  Time now = Simulator::Now ();
  NS_ASSERT (m_lastTxStart + m_lastTxDuration <= now);
  NS_ASSERT (m_lastSwitchingStart + m_lastSwitchingDuration <= now);

  if (m_rxing)
    {
      // channel switching during packet reception
      m_lastRxEnd = Simulator::Now ();
      m_lastRxDuration = m_lastRxEnd - m_lastRxStart;
      m_lastRxReceivedOk = true;
      m_rxing = false;
    }
  if (m_lastNavStart + m_lastNavDuration > now)
    {
      m_lastNavDuration = now - m_lastNavStart;
    }
  if (m_lastBusyStart + m_lastBusyDuration > now)
    {
      m_lastBusyDuration = now - m_lastBusyStart;
    }
  if (m_lastAckTimeoutEnd > now)
    {
      m_lastAckTimeoutEnd = now;
    }
  if (m_lastCtsTimeoutEnd > now)
    {
      m_lastCtsTimeoutEnd = now;
    }

  // Cancel timeout
  if (m_accessTimeout.IsRunning ())
    {
      m_accessTimeout.Cancel ();
    }

  // Reset backoffs
  for (States::iterator i = m_states.begin (); i != m_states.end (); i++)
    {
      DcfState *state = *i;
      uint32_t remainingSlots = state->GetBackoffSlots ();
      if (remainingSlots > 0)
        {
          state->UpdateBackoffSlotsNow (remainingSlots, now);
          NS_ASSERT (state->GetBackoffSlots () == 0);
        }
      state->ResetCw ();
      state->m_accessRequested = false;
      state->NotifyChannelSwitching ();
    }

  MY_DEBUG ("switching start for " << duration);
  m_lastSwitchingStart = Simulator::Now ();
  m_lastSwitchingDuration = duration;

}

void
DcfManager::NotifySleepNow (void)
{
  NS_LOG_FUNCTION (this);
	LossChannelDueToWaitOtherLink ();
  m_sleeping = true;
  // Cancel timeout
  if (m_accessTimeout.IsRunning ())
    {
      m_accessTimeout.Cancel ();
    }
}

// IoTJ
void
DcfManager::NotifyMultiLinkTxStartNow(Time duration){
	NS_LOG_FUNCTION(this);
	NS_LOG_DEBUG(this << ":" << Simulator::Now()<<":"<<duration);
	LossChannelDueToWaitOtherLink ();
	UpdateBackoff();
	for (States::const_iterator i = m_states.begin(); i != m_states.end(); i++){
		DcfState *state = *i;
		state->repository_bc_discount = 0 ;
		state->repository_update_time = Simulator::Now();

	}
	if (m_lastTxStart == Simulator::Now()){
		m_dcfLog->m_multiTx (Simulator::Now(),duration);
		m_low->m_flag_multi=true;
		m_log_multiTx++;
		m_txState = DcfManager::MultiTx;

	}else{
		m_low->m_flag_multi=false;
	}
  m_txTimeout = Simulator::Schedule (duration, &DcfManager::NotifyMultiLinkTxEndNow, this);

	m_secondToLastMultiLinkTxStart = m_lastMultiLinkTxStart;
	m_secondToLastMultiLinkTxDuration = m_lastMultiLinkTxDuration;
	
  m_lastMultiLinkTxStart = Simulator::Now ();
  m_lastMultiLinkTxDuration = duration;
}

void
DcfManager::NotifyMultiLinkTxEndNow(void){
	NS_LOG_DEBUG (this);

	if (true){
		uint8_t compensation = 0;
		UpdateBackoff();
		for (States::const_iterator i = m_states.begin(); i != m_states.end(); i++){
			DcfState *state = *i;
			if (state->IsAccessRequested()) {
				NS_LOG_DEBUG(this  <<":"<<Simulator::Now()<<":"<<static_cast<int>(state->repository_bc_discount) 
						<< "\t"<< static_cast<int> (state->GetBackoffSlots()));
				NS_LOG_DEBUG(state->GetAifsn()); 
					if (Simulator::Now () > Seconds(5))
					m_log_time[5] += MicroSeconds(m_slotTimeUs *  state->repository_bc_discount);
				if (false){
					Time backoffStart = GetBackoffStartFor (state);
					//uint32_t 
					uint32_t n = std::min (uint32_t(state->repository_bc_discount+compensation), state->GetBackoffSlots ());
					Time backoffUpdateBound = backoffStart + MicroSeconds (n * m_slotTimeUs);
					state->UpdateBackoffSlotsNow (n, backoffUpdateBound);
				}
			}
		}
	}
	{
		if ( m_lastMultiLinkTxStart < m_lastRxStart ) {
			if (m_lastRxStart+ m_lastRxDuration < Simulator::Now()){
				m_log_time[2] += m_lastRxDuration;
			}else{
				m_log_time[2] += Simulator::Now() - m_lastRxStart;
			}
		}else if( m_lastRxStart + m_lastRxDuration <= Simulator::Now() && 
				m_lastRxStart + m_lastRxDuration >= m_lastMultiLinkTxStart) {
			m_log_time[2] += m_lastRxStart + m_lastRxDuration - m_lastMultiLinkTxStart;

		}else if ( m_lastRxStart + m_lastRxDuration > Simulator::Now() ){
			m_log_time[2] += m_lastMultiLinkTxDuration;
		}
		m_log_time[0] += m_lastMultiLinkTxDuration;

		if ( m_lastMultiLinkTxStart == m_lastTxStart ) {
			if (m_lastTxDuration > m_lastMultiLinkTxDuration ){
				m_log_time[4] += m_lastMultiLinkTxDuration;
			}else{
				m_log_time[4] += m_lastTxDuration;
			}
		}

	}
	
	if ( !m_low->m_flag_multi && m_lastMultiLinkTxDuration > MicroSeconds(72) && m_msdTimerVal!=0 && Simulator::Now() > Seconds(4))
	{
		if (m_low->GetPhy()->GetObject<YansWifiPhy>()->m_mslTxOn){

			Time endTime = Simulator::Now () + MicroSeconds(m_msdTimerVal);
			if (m_msdTimer.IsRunning()){
				m_msdTimer.Cancel();
				endTime = MostRecent (endTime, m_msdTimerEndTime);
			}
			if (m_mslTimer.IsRunning()){
				m_mslTimer.Cancel();
				endTime = MostRecent (endTime, m_mslTimerEndTime);
			}								

			m_mslTimerEndTime = endTime; // MostRecent (m_msdTimerEndTime, Simulator::Now() + MicroSeconds(m_msdTimerVal));
			m_mslTimer = Simulator::Schedule(endTime - Simulator::Now (), &DcfManager::MsdTimerEnd, this);

			//	<< "\t" << m_low->GetPhy()->ApRecentI() <<"\t"<<m_low->GetPhy()->CalMediumSyncLossSnr()<<std::endl;
			m_low->GetPhy()->m_print=true;
		}
		else //if (m_low->GetRecentI () > -92 || m_low->IsRetxAmpdu() )
		{
			NS_ASSERT(m_low->GetTypeOfStation() == STA);	

			Time endTime = Simulator::Now () + MicroSeconds(m_msdTimerVal);
			if (m_msdTimer.IsRunning()){
				m_msdTimer.Cancel();
				endTime = MostRecent (endTime, m_msdTimerEndTime);
			}
			if (m_mslTimer.IsRunning()){
				m_mslTimer.Cancel();
				endTime = MostRecent (endTime, m_mslTimerEndTime);
			}		

			m_msdTimerEndTime = endTime;//MostRecent (m_msdTimerEndTime, Simulator::Now() + MicroSeconds(m_msdTimerVal));
			m_msdTimer = Simulator::Schedule(endTime - Simulator::Now(), &DcfManager::MsdTimerEnd, this);

		}
	}
	
	

	UpdateBackoff ();
	DoGrantAccess ();
	DoRestartAccessTimeoutIfNeeded ();

}

void
DcfManager::MsdTimerEnd (){
	NS_LOG_FUNCTION(this);
	m_low->GetPhy()->m_print=false;

	UpdateBackoff ();
	DoGrantAccess ();
	DoRestartAccessTimeoutIfNeeded ();

}

void
DcfManager::ResetMsdTimer(){
	NS_LOG_FUNCTION(this);
	if (m_msdTimer.IsRunning()){
		m_msdTimer.Cancel();
	}
	if (m_mslTimer.IsRunning()){
		m_mslTimer.Cancel();
	}
	m_low->GetPhy()->m_print=false;
	UpdateBackoff ();
	DoGrantAccess ();
	DoRestartAccessTimeoutIfNeeded ();
}

void
DcfManager::NotifyMultiLinkRxStartNow(Time duration){
	NS_LOG_FUNCTION(this);

	if (m_txBlock){ // TNET add if
	 return;
	}else{
		m_lastMultiLinkRxStart = Simulator::Now();
		m_lastMultiLinkRxEnd = Simulator::Now() + duration; 
		m_lastMultiLinkRxEnd2 = Simulator::Now() + duration; 
	
	m_multi_rxing = true;
	if ( m_lastMultiLinkTxStart + m_lastMultiLinkTxDuration > Simulator::Now())
		NS_ASSERT(false);

	m_multiLinkRxTimeout = Simulator::Schedule (duration,
								&DcfManager::NotifyMultiLinkRxEndNow, this); //IoTJ

	}
	// IoTJ
	for (States::const_iterator i = m_states.begin(); i != m_states.end(); i++){
		DcfState *state = *i;

		if (state->IsAccessRequested()) {
			if (m_sTTTimeout.IsRunning()){

				state->PickBackoffOnSameCw ();
				m_sTTTimeout.Cancel();
			}
			NS_LOG_DEBUG(Simulator::Now() << "Remain BackoffCounter "
					<< static_cast<int> (state->GetBackoffSlots()) );
				if (state->m_lastWaitOtherLinkBackoffEndStart + state->m_lastWaitOtherLinkBackoffEndDuration > Simulator::Now()){
					state->m_lastWaitOtherLinkBackoffEndDuration = Simulator::Now() - state->m_lastWaitOtherLinkBackoffEndStart;
					m_stateLog (state->m_lastWaitOtherLinkBackoffEndStart, Simulator::Now() - state->m_lastWaitOtherLinkBackoffEndStart, WifiPhy::SLEEP);
					m_dcfLog->m_lost(Simulator::Now(), 1,
							Simulator::Now() - m_dcfLog->TL.IdleStart,
							Simulator::Now() - state->m_lastWaitOtherLinkBackoffEndStart);

					state->PickNewBackoff();	
				NS_LOG_DEBUG("Miss transmission opportunity due to other link's Rx");
			}
		}
	}
		UpdateBackoff ();
		DoGrantAccess ();
		DoRestartAccessTimeoutIfNeeded ();
}

void
DcfManager::NotifyMultiLinkRxEndNow ( ){
	NS_LOG_FUNCTION(this);
	m_multi_rxing = false;

		if (true)
		{
			NS_LOG_DEBUG("Dca 1: " << GetAccessGrantStart());
		}

  UpdateBackoff ();
		if (true)
		{
			NS_LOG_DEBUG("Dca 2: "<< GetAccessGrantStart());
		}
  DoGrantAccess ();
  DoRestartAccessTimeoutIfNeeded ();
}

void
DcfManager::NotifyEarlyTx(Time duration){ // none,, need to use another link's function
	NS_LOG_FUNCTION (this);
	
	NS_LOG_DEBUG(this << " EarlyTerminate " << Simulator::Now() << duration);
	{ // IoTJ
		test_time = Simulator::Now()+duration;

		if (m_eeta == true)	
			m_low->SetEETA(duration);
	}
	if (m_lastMultiLinkRxEnd > Simulator::Now()){
		m_lastMultiLinkRxEnd = Simulator::Now();

		if (duration == 0){ // Cannot decode preamble
			if (m_lastMultiLinkRxEnd2 > Simulator::Now()){
			}

		}else{
			m_lastEarlyTerminateTime = Simulator::Now();
		}
		if (m_multiLinkRxTimeout.IsRunning()){
			m_multiLinkRxTimeout.Cancel();
			Simulator::Schedule (Seconds(0), &DcfManager::NotifyMultiLinkRxEndNow, this);
		}
	}
	
}


void
DcfManager::NotifyWakeupNow (void)
{
  NS_LOG_FUNCTION (this);
  m_sleeping = false;
  // Reset backoffs
  for (States::iterator i = m_states.begin (); i != m_states.end (); i++)
    {
      DcfState *state = *i;
      uint32_t remainingSlots = state->GetBackoffSlots ();
			if (remainingSlots > 0)
			{
				state->UpdateBackoffSlotsNow (remainingSlots, Simulator::Now ());
				NS_ASSERT (state->GetBackoffSlots () == 0);
			}
			state->ResetCw ();
			state->m_accessRequested = false;
    }
}

void
DcfManager::NotifyNavResetNow (Time duration)
{
  NS_LOG_FUNCTION (this << duration);
  MY_DEBUG ("nav reset for=" << duration);
  UpdateBackoff ();
  m_lastNavStart = Simulator::Now ();
  m_lastNavDuration = duration;
  UpdateBackoff ();
  /**
   * If the nav reset indicates an end-of-nav which is earlier
   * than the previous end-of-nav, the expected end of backoff
   * might be later than previously thought so, we might need
   * to restart a new access timeout.
   */
  DoRestartAccessTimeoutIfNeeded ();
}
void
DcfManager::NotifyNavStartNow (Time duration)
{
  NS_LOG_FUNCTION (this << duration);

	LossChannelDueToWaitOtherLink ();

  NS_ASSERT (m_lastNavStart <= Simulator::Now ());
  MY_DEBUG ("nav start for=" << duration);
  UpdateBackoff ();
  Time newNavEnd = Simulator::Now () + duration;
  Time lastNavEnd = m_lastNavStart + m_lastNavDuration;
  if (newNavEnd > lastNavEnd)
    {
      m_lastNavStart = Simulator::Now ();
      m_lastNavDuration = duration;
    }
}
void
DcfManager::NotifyAckTimeoutStartNow (Time duration)
{
  NS_LOG_FUNCTION (this << duration);
  NS_ASSERT (m_lastAckTimeoutEnd < Simulator::Now ());
  m_lastAckTimeoutEnd = Simulator::Now () + duration;
}
void
DcfManager::NotifyAckTimeoutResetNow ()
{
  NS_LOG_FUNCTION (this);
  m_lastAckTimeoutEnd = Simulator::Now ();
  DoRestartAccessTimeoutIfNeeded ();
}
void
DcfManager::NotifyCtsTimeoutStartNow (Time duration)
{
  NS_LOG_FUNCTION (this << duration);
  m_lastCtsTimeoutEnd = Simulator::Now () + duration;
}
void
DcfManager::NotifyCtsTimeoutResetNow ()
{
  NS_LOG_FUNCTION (this);
  m_lastCtsTimeoutEnd = Simulator::Now ();
  DoRestartAccessTimeoutIfNeeded ();
}


// IoTJ
void DcfManager::SetNumMLD (uint8_t num){
}
DcfManager* DcfManager::GetManager (uint8_t indx){return NULL;}


void
DcfManager::SetEarlyTxCallback (Callback<void, DcfManager *, Time> callback){
	m_earlyTxSet = callback;
	NS_ASSERT(!m_earlyTxSet.IsNull());
}

void
DcfManager::SetSTTCallback (Callback<Time, DcfManager *, DcfLog::TimeLog *> callback){
	m_stt = callback;
}

void
DcfManager::SetNSTR(){
	NS_LOG_FUNCTION(this);
	m_non_str = true; // no - move the negitiation of non-STR operation to YansWifiPhy, and no longer use this value
}

void
DcfManager::SetFlag(bool pScheme, bool resolveSTR, uint8_t update_indx, bool eeta,
		bool contCW, bool discountSim, double division1, double division2){
	m_pScheme = pScheme;
	m_resolveSTR = false;//resolveSTR;
	test_bool = true;
	m_update_indx = update_indx;
	m_eeta = eeta;
	m_discSim = discountSim;
	if (division1 !=1 || division2!=1)
		for (States::const_iterator i = m_states.begin (); i != m_states.end (); i++)
		{
			DcfState *state = *i;
			if (state->m_lId==0)
				state->SetCwMin ((uint32_t)(round(state->GetCwMin()*division1)));
			else
				state->SetCwMin ((uint32_t)(round(state->GetCwMin()*division2)));
			NS_LOG_UNCOND(state << " GetCwMin " << static_cast<int>(state->GetCwMin ()));
		}
	if (resolveSTR){ // piggyback ACK on/off
		m_low->m_piggybackAck = true;
	}
	preamble_no_count = false;
	preamble_no_count = true;}

void
DcfManager::SetWeightedSum (double wei){
	m_wei = wei;
}

void
DcfManager::SetEnableSTT (void){
	static int num;
	if (m_low->m_emlsrLike || ! m_low->GetPhy()->GetObject<YansWifiPhy>()->m_oppTx){
		m_STTPropertyOn = false;
		return;
	}

	if (this->next!=NULL){
		DcfManager * otherLink = this->next;
		if ( otherLink->m_retxDur != MicroSeconds(6000) && m_retxDur != MicroSeconds(6000) ){
			if (otherLink->m_retxDur != m_retxDur){
				NS_LOG_UNCOND("Not enable STT: (" << otherLink->m_retxDur << ", " 
						<< m_retxDur <<") - " << static_cast<int> (num++));
				m_STTPropertyOn = false;
				return;
			}
		}
	}
	if (this->next!=NULL) this->next->m_STTPropertyOn = true;
	m_STTPropertyOn = true;
}


void
DcfManager::PrintTime (){
	Time rxAccessStart;
  if (!m_rxing)
    {
      rxAccessStart = m_lastRxEnd + m_sifs;
      if (!m_lastRxReceivedOk)
        {
	  			NS_LOG_DEBUG("EIFS used instead of DIFS");
          rxAccessStart += m_eifsNoDifs;
        }
    }
  else
    {
      rxAccessStart = m_lastRxStart + m_lastRxDuration + m_sifs;
    }
  Time busyAccessStart = m_lastBusyStart + m_lastBusyDuration + m_sifs;
  Time txAccessStart = m_lastTxStart + m_lastTxDuration + m_sifs;
  Time navAccessStart = m_lastNavStart + m_lastNavDuration + m_sifs;
  Time ackTimeoutAccessStart = m_lastAckTimeoutEnd + m_sifs;
  Time ctsTimeoutAccessStart = m_lastCtsTimeoutEnd + m_sifs;
  Time switchingAccessStart = m_lastSwitchingStart + m_lastSwitchingDuration + m_sifs;

	Time multiLinkTxStart = m_lastMultiLinkTxStart + m_lastMultiLinkTxDuration + m_sifs; // IoTJ
	Time secondToLastMultiLinkTxStart = m_secondToLastMultiLinkTxStart + m_secondToLastMultiLinkTxDuration;

  Time accessGrantedStart = MostRecent (rxAccessStart,
                                        busyAccessStart,
                                        txAccessStart,
                                        navAccessStart,
                                        ackTimeoutAccessStart,
                                        ctsTimeoutAccessStart,
                                        switchingAccessStart
                                        );
	accessGrantedStart = MostRecent ( accessGrantedStart , secondToLastMultiLinkTxStart);
  if (m_lastMultiLinkTxStart != Simulator::Now () ) // error 
	{
		accessGrantedStart = MostRecent (accessGrantedStart, multiLinkTxStart); // IoTJ
	} else{
		NS_LOG_DEBUG("Multi-link transmission");
	}

  NS_LOG_UNCOND ("access grant start=" << accessGrantedStart);
	NS_LOG_UNCOND ("Rx start=" << m_lastRxStart << ", duration=" <<m_lastRxDuration
			<<", Rx end=" << m_lastRxStart + m_lastRxDuration + m_sifs << " , " << rxAccessStart);
	NS_LOG_UNCOND ("Busy start=" << m_lastBusyStart << ", duration=" <<m_lastBusyDuration);
	NS_LOG_UNCOND ("Tx start=" << m_lastTxStart << ", duration=" <<m_lastTxDuration);
	NS_LOG_UNCOND ("NAV start=" << m_lastNavStart << ", duration=" <<m_lastNavDuration
			<< ", Nav END=" << navAccessStart);

	NS_LOG_UNCOND ("Ack timeoutaccess start=" << m_lastAckTimeoutEnd +m_sifs);
	NS_LOG_UNCOND ("MO start=" << m_lastMultiLinkTxStart << ", duration=" <<m_lastMultiLinkTxDuration);
	NS_LOG_UNCOND ("MO before start=" << m_secondToLastMultiLinkTxStart << ", duration=" <<m_secondToLastMultiLinkTxDuration);
	NS_LOG_UNCOND ("Multi-Rx start=" << m_lastMultiLinkRxStart << ", end=" <<m_lastMultiLinkRxEnd);


}


void 
DcfManager::SetRetxDur (Time dur){
	NS_LOG_DEBUG("SetRetxDur " << dur);
	m_retxDur = dur;
}
Time
DcfManager::GetRetxDur (void){
	NS_LOG_DEBUG("GetRetxDur " << m_retxDur);
	Time temp = m_retxDur;
	m_retxDur = MicroSeconds(6000);
	return temp;
}

std::vector<DcfState *>
DcfManager::GetStates(void) const{
	return m_states;
}

// IoTJ
NS_OBJECT_ENSURE_REGISTERED (DcfLog);
TypeId
DcfLog::GetTypeId(void)
{
	static TypeId tid = TypeId ("ns3::DcfLog")
		.SetParent<ns3::Object>()
		.AddConstructor<DcfLog> ()
		.AddTraceSource ("Multi-Tx", "",
										 MakeTraceSourceAccessor (&DcfLog::m_multiTx))
		.AddTraceSource ("Lost", "",
										 MakeTraceSourceAccessor (&DcfLog::m_lost))
		.AddTraceSource ("Tx", "",
										MakeTraceSourceAccessor (&DcfLog::m_Tx))
		.AddTraceSource ("CWandBC", "",
									MakeTraceSourceAccessor (&DcfLog::m_bc))
		.AddTraceSource ("UpdateCW", "",
									MakeTraceSourceAccessor (&DcfLog::m_updateCw))
		;
	return tid;
}
DcfLog::~DcfLog(){
}
DcfLog::DcfLog(){
}


void
DcfManager::CheckState(void){
	NS_LOG_FUNCTION(this);
	DcfManager * dcf = this->next;

	if (Simulator::Now () < Seconds(m_low->m_recordTime)) return;

	if (dcf->m_lastTxDuration <= MicroSeconds(72)) return;
	Time now = Simulator::Now() - MicroSeconds(2);	

	bool multi_tx = false;


	if (m_non_str){
		if (m_lastTxStart == now ){
			NS_LOG_DEBUG(Simulator::Now () << " " << this<<" CheckState m_tx");
			NS_LOG_DEBUG("MTX start " << static_cast<int> (dcf->cou.tx));
			dcf->cou.tx++;
			multi_tx = true;

		}else if (m_lastRxStart < now && m_lastRxStart + m_lastRxDuration > now){
			NS_LOG_DEBUG(Simulator::Now () << " " << this<<" CheckState rx");
			NS_LOG_DEBUG("JYPARK2" << m_lastRxStart +m_lastRxDuration << " " << now);
			if ( m_lastRxDuration > MicroSeconds(72)){
				dcf->cou.rx++;
			}else{
				dcf->cou.rxSmallPkt++;
			}

		}else if (m_lastBusyStart <= now && m_lastBusyStart + m_lastBusyDuration + MicroSeconds(43) >= now){
			if (m_msdTimer.IsRunning()){
				dcf->cou.busy_msd++;
			}else{
				dcf->cou.busy++;
			}
		}else if ( m_lastNavStart <= now && m_lastNavStart + m_lastNavDuration + MicroSeconds(43) >= now){
			dcf->cou.nav++;
		} else if ( m_msdTimer.IsRunning()){
			dcf->cou.msd++;
		}else{

			dcf->cou.ow++;
		}
	}
	if (dcf->m_low->GetTypeOfStation() == STA && false){
		if (multi_tx){
				std::cout << "TxLinkTrace " << (dcf->m_low->GetAddress()) <<" " << Simulator::Now().GetNanoSeconds() << " 1" <<std::endl;
		}else{
			std::cout << "TxLinkTrace " << (dcf->m_low->GetAddress()) <<" " << Simulator::Now().GetNanoSeconds() << " 0"<<std::endl;
		}
	}
}

//IoTJ
bool
DcfManager::RejectTransmit(DcfState * dcf){
	NS_LOG_FUNCTION(Simulator::Now() << " " << this << " Reject Transmit");
	return false;
	static int num;
	if ( (!m_non_str) || m_lastMultiLinkTxStart == Seconds(0)) return false;
	
	if ( (m_STTPropertyOn == true|| m_STTPropertyOff == Simulator::Now()) && m_lastMultiLinkTxStart == Simulator::Now()){
		return false;
	}else if(((m_STTPropertyOn == false && m_STTPropertyOff != Simulator::Now()) && m_lastMultiLinkTxStart == Simulator::Now() )){
		NS_LOG_UNCOND("Reject Transmit ???? -2");

    dcf->NotifyInternalCollision ();
		NS_LOG_UNCOND(this << " # of Rejected transmission: "<< num++);

		return true;
	}
	else{
		NS_LOG_UNCOND("Reject Transmit ???? -3");
		NS_LOG_UNCOND(this << " # of Rejected transmission: "<< num++ );
		if (this->next!=NULL){
			this->next->m_STTPropertyOn = false;
		}
		return false;
	}
	NS_ASSERT(false);
	return false;
}


std::ostream &operator << (std::ostream &os, const Time &t){
	os << static_cast<int>(t.GetSeconds()) <<"s"
		 << static_cast<int>(t.GetMilliSeconds()%1000)<<"ms"
		 << static_cast<int>(t.GetMicroSeconds()%1000)<<"us"
		 << static_cast<int>(t.GetNanoSeconds()%1000)<<"ns";
	return os;

}

uint8_t
DcfManager::GetTimeSync (void){
	Time backoffStart;
	UpdateBackoff();
	int m = 0;
	for (States::const_iterator i = m_states.begin(); i != m_states.end(); i++, m++){	
		if (m == 3){
			DcfState *state = *i;
			backoffStart = GetBackoffStartFor (state);
			if (backoffStart <= Simulator::Now () ){
				uint32_t nus = (Simulator::Now () - backoffStart).GetMicroSeconds();
				return nus;
			}
			return 0;
		}
	}
	return 0;
}

Time
DcfManager::GetLastRxEnd(void){
	Time ret;
	if (!m_rxing){
		if (m_lastRxReceivedOk){
			ret = m_lastRxEnd;
		}else{
			ret = m_lastRxEnd + m_eifsNoDifs - m_sifs;
		}
	}else{
		ret = m_lastRxEnd;
	}
	return ret;
}

void
DcfManager::NotifyOtherLinkPreamble (Time dur){
	NS_LOG_FUNCTION(this);
	UpdateBackoff();
	m_unlog=Simulator::Now() + dur;
	uint32_t k = 0;
  for (States::const_iterator i = m_states.begin (); i != m_states.end (); i++, k++)
    {
      DcfState *state = *i;
			for (uint8_t j = 0 ; j < MAX_MLD ; j++){
				state->m_channelIdleForMLD[0][j] += state->m_channelIdleSave;					
			}
			state->m_channelIdleSave = MicroSeconds(0);
		}
}

void
DcfManager::NotifyOtherLinkRxFromMLD ( Time dur, bool fromMLD, uint8_t indx){
	NS_LOG_FUNCTION(this);
	UpdateBackoff();
	if (fromMLD){
		m_fromMLD = Simulator::Now() + dur;
		m_srcMLD = indx;
	}
  uint32_t k = 0;
  for (States::const_iterator i = m_states.begin (); i != m_states.end (); i++, k++)
    {
			DcfState *state = *i;
			for ( uint8_t j =0 ; j < MAX_MLD; j++ ){
				if ( (!fromMLD) || j!=m_srcMLD ) {
					state->m_channelIdleForMLD[0][j]+= state->m_channelIdleSave;
				
				}
			}
			state->m_channelIdleSave = MicroSeconds(0);
		}
	Simulator::Schedule(dur,&DcfManager::UpdateBackoff, this);
}

void
DcfManager::DisableLink(Time dur){
	if (m_disableLink.IsRunning()){
		m_disableLink.Cancel();
	}
	m_disableLink = Simulator::Schedule(dur,&DcfManager::EnableLink, this); 
}

void
DcfManager::EnableLink(){
	NS_LOG_FUNCTION(this);
	UpdateBackoff ();
  DoGrantAccess ();
  DoRestartAccessTimeoutIfNeeded ();
}

// TNET emlsr
void
DcfManager::NotifyEmlsrStart (Time duration){
	NS_LOG_FUNCTION(this);
	UpdateBackoff ();
	m_endLinkSwitchDelay = Simulator::Now () + duration;
}

void
DcfManager::NotifyEmlsrEnd (Time duration){
	NS_LOG_FUNCTION(this);
	UpdateBackoff ();
	m_endLinkSwitchDelay = Simulator::Now() + duration;
	Simulator::Schedule(duration , &DcfManager::EnableLink, this);
}

void
DcfManager::NotifyEmlsrOngoing (Time duration){
	NS_LOG_FUNCTION(this);
	UpdateBackoff ();
	m_endLinkSwitchDelay = Simulator::Now () + duration;
}
// TNET emlsr
void
DcfManager::PrecedeTransition (DcfState * state){

	NS_LOG_FUNCTION(this);

		Time dur = GetBackoffEndFor(state) - Simulator::Now ();

	if (dur	<= m_low->GetPrecedeTransitionDelay(dur) )
	{
		m_low->PrecedeLinkTransition(dur);
	}
}
void
DcfManager::LossChannelDueToWaitOtherLink (){
	if (m_sTTTimeout.IsRunning()){
		m_sTTTimeout.Cancel();

		for (States::const_iterator i = m_states.begin (); i != m_states.end (); i++)
		{
			DcfState *state = *i;
			if (state->IsAccessRequested() && state->GetBackoffSlots() == 0 ){
				state->PickBackoffOnSameCw ();
			}

		}
	}
}

void
DcfManager::ResetBackoffDueToWaitOtherLink (){
		for (States::const_iterator i = m_states.begin (); i != m_states.end (); i++)
		{
			DcfState *state = *i;
			if (state->IsAccessRequested()){
			}
		}

	if (m_sTTTimeout.IsRunning()){
		m_sTTTimeout.Cancel();

		for (States::const_iterator i = m_states.begin (); i != m_states.end (); i++)
		{
			DcfState *state = *i;
			if (state->IsAccessRequested() && state->GetBackoffSlots() == 0){
				state->PickBackoffOnSameCw ();
			}
		}
	}
  UpdateBackoff ();
	DoGrantAccess ();
	DoRestartAccessTimeoutIfNeeded ();
}

} // namespace ns3
