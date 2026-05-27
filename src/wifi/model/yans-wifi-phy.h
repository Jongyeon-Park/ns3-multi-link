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
 * Author: ghada Badawy <gbadawy@gmail.com>
 */

#ifndef YANS_WIFI_PHY_H
#define YANS_WIFI_PHY_H

#include "wifi-bonding.h"
#include <stdint.h>
#include "ns3/callback.h"
#include "ns3/event-id.h"
#include "ns3/packet.h"
#include "ns3/object.h"
#include "ns3/traced-callback.h"
#include "ns3/nstime.h"
#include "ns3/ptr.h"
#include "ns3/random-variable-stream.h"
#include "wifi-phy.h"
#include "wifi-mode.h"
#include "wifi-preamble.h"
#include "wifi-phy-standard.h"
#include "interference-helper.h"
#include "mpdu-aggregator.h"
#include "ns3/mac48-address.h"
#include "multi-link-table.h" //IoTJ

namespace ns3 {

#define HT_PHY 127

class YansWifiChannel;
class WifiPhyStateHelper;
class DcfLog;


/**
 * \brief 802.11 PHY layer model
 * \ingroup wifi
 *
 * This PHY implements a model of 802.11a. The model
 * implemented here is based on the model described
 * in "Yet Another Network Simulator",
 * (http://cutebugs.net/files/wns2-yans.pdf).
 *
 *
 * This PHY model depends on a channel loss and delay
 * model as provided by the ns3::PropagationLossModel
 * and ns3::PropagationDelayModel classes, both of which are
 * members of the ns3::YansWifiChannel class.
 */
class YansWifiPhy : public WifiPhy
{
public:
  static TypeId GetTypeId (void);

  YansWifiPhy ();
  virtual ~YansWifiPhy ();


  /**
   * Set the YansWifiChannel this YansWifiPhy is to be connected to.
   *
   * \param channel the YansWifiChannel this YansWifiPhy is to be connected to
   */
  void SetChannel (Ptr<YansWifiChannel> channel);

  // receive ampdu
	typedef std::list<Ptr<InterferenceHelper::Event> > Events;
	typedef std::list<Ptr<InterferenceHelper::Event> >::const_iterator EventsCI;
	typedef std::list<struct InterferenceHelper::SnrPer> SnrPers;
	typedef std::list<struct InterferenceHelper::SnrPer>::const_iterator SnrPersCI;
  
  TracedCallback<double> m_txTime;

	TracedCallback<Time, double> m_thptLog; //TNET

  /**
   * Set the current channel number.
   *
   * \param id the channel number
   */
  void SetChannelNumber (uint16_t id);
  /**
   * Return the current channel number.
   *
   * \return the current channel number
   */
  uint16_t GetChannelNumber () const;
  /**
   * Return current center channel frequency in MHz.
   *
   * \return the current center channel frequency in MHz
   */  
  double GetChannelFrequencyMhz () const;

  /**
   * Starting receiving the packet (i.e. the first bit of the preamble has arrived).
   *
   * \param packet the arriving packet
   * \param rxPowerDbm the receive power in dBm
   * \param txVector the TXVECTOR of the arriving packet
   * \param preamble the preamble of the arriving packet
   */
  void StartReceivePacket (Ptr<Packet> packet,
                           double rxPowerDbm,
                           WifiTxVector txVector,
                           WifiPreamble preamble,
													 enum ChannelBonding ch);

  /**
   * Sets the RX loss (dB) in the Signal-to-Noise-Ratio due to non-idealities in the receiver.
   *
   * \param noiseFigureDb noise figure in dB
   */
  void SetRxNoiseFigure (double noiseFigureDb);
  void SetPPSINRmodel (bool set);
  /**
   * Sets the minimum available transmission power level (dBm).
   *
   * \param start the minimum transmission power level (dBm)
   */
  virtual void SetTxPowerStart (double start);
  /**
   * Sets the maximum available transmission power level (dBm).
   *
   * \param end the maximum transmission power level (dBm)
   */
  virtual void SetTxPowerEnd (double end);
  virtual void SetCtsTxPower (double power);
  bool GetSubframeErr (uint32_t i) const;
  uint32_t GetRtsCtsThreshold(void);
  Time GetDelayRecentIdle (void) const;
  /**
   * Sets the number of transmission power levels available between the
   * minimum level and the maximum level.  Transmission power levels are
   * equally separated (in dBm) with the minimum and the maximum included.
   *
   * \param n the number of available levels
   */
  void SetNTxPower (uint32_t n);
  /**
   * Sets the transmission gain (dB).
   *
   * \param gain the transmission gain in dB
   */
  virtual void SetTxGain (double gain);
  /**
   * Sets the reception gain (dB).
   *
   * \param gain the reception gain in dB
   */
  virtual void SetRxGain (double gain);
  /**
   * Sets the energy detection threshold (dBm).
   * The energy of a received signal should be higher than
   * this threshold (dbm) to allow the PHY layer to detect the signal.
   *
   * \param threshold the energy detction threshold in dBm
   */
  void SetEdThreshold (double threshold);
  /**
   * Sets the CCA threshold (dBm).  The energy of a received signal
   * should be higher than this threshold to allow the PHY
   * layer to declare CCA BUSY state.
   *
   * \param threshold the CCA threshold in dBm
   */
  void SetCcaMode1Threshold (double threshold);
  /**
   * Sets the error rate model.
   *
   * \param rate the error rate model
   */
  void SetErrorRateModel (Ptr<ErrorRateModel> rate);
  /**
   * Sets the device this PHY is associated with.
   *
   * \param device the device this PHY is associated with
   */
  void SetDevice (Ptr<Object> device);
  /**
   * Sets the mobility model.
   *
   * \param mobility the mobility model this PHY is associated with
   */
  void SetMobility (Ptr<Object> mobility);
  /**
   * Return the RX noise figure (dBm).
   *
   * \return the RX noise figure in dBm
   */
  double GetRxNoiseFigure (void) const;
  /**
   * Return the transmission gain (dB).
   *
   * \return the transmission gain in dB
   */
  virtual double GetTxGain (void) const;
  /**
   * Return the reception gain (dB).
   *
   * \return the reception gain in dB
   */
  virtual double GetRxGain (void) const;
  /**
   * Return the energy detection threshold (dBm).
   *
   * \return the energy detection threshold in dBm
   */
  double GetEdThreshold (void) const;
  /**
   * Return the CCA threshold (dBm).
   *
   * \return the CCA threshold in dBm
   */
  double GetCcaMode1Threshold (void) const;
  /**
   * Return the error rate model this PHY is using.
   *
   * \return the error rate model this PHY is using
   */
  Ptr<ErrorRateModel> GetErrorRateModel (void) const;
  /**
   * Return the device this PHY is associated with
   *
   * \return the device this PHY is associated with
   */
  Ptr<Object> GetDevice (void) const;
  /**
   * Return the mobility model this PHY is associated with.
   *
   * \return the mobility model this PHY is associated with
   */
  Ptr<Object> GetMobility (void);

  /**
   * Return the minimum available transmission power level (dBm).
   * \return the minimum available transmission power level (dBm)
   */
  virtual double GetTxPowerStart (void) const;
  /**
   * Return the maximum available transmission power level (dBm).
   * \return the maximum available transmission power level (dBm)
   */
  virtual double GetTxPowerEnd (void) const;
  /**
   * Return the number of available transmission power levels.
   *
   * \return the number of available transmission power levels
   */
  virtual uint32_t GetNTxPower (void) const;
  virtual void SetReceiveOkCallback (WifiPhy::RxOkCallback callback);
  virtual void SetReceiveErrorCallback (WifiPhy::RxErrorCallback callback);
  virtual void SendPacket (Ptr<const Packet> packet, WifiTxVector txvector, enum WifiPreamble preamble, uint16_t currentWidth);
  virtual void RegisterListener (WifiPhyListener *listener);
  virtual void SetSleepMode (void);
  virtual void ResumeFromSleep (void);
  virtual bool IsStateCcaBusy (void);
  virtual bool IsStateIdle (void);
  virtual bool IsStateBusy (void);
  virtual bool IsStateRx (void);
	virtual bool IsStateEmlsr(void);	virtual bool IsStateOtherLinkTx (void);	virtual bool IsStateOtherLinkTxOnHeader (void);  virtual bool IsStateTx (void);
  virtual bool IsStateSwitching (void);
  virtual bool IsStateSleep (void);
  virtual Time GetStateDuration (void);
  virtual Time GetDelayUntilIdle (void);
  virtual Time GetLastRxStartTime (void) const;
  virtual double GetLastRxpowerDbm (void) const;
  virtual uint32_t GetNModes (void) const;
  virtual WifiMode GetMode (uint32_t mode) const;
  virtual bool IsModeSupported (WifiMode mode) const;
  virtual bool IsMcsSupported (WifiMode mode);
  virtual bool IsAcMcsSupported (WifiMode mode); //11ac: vht_standard
  virtual double CalculateSnr (WifiMode txMode, double ber) const;

  virtual InterferenceHelper GetInterferenceHelper(void);
  virtual Ptr<WifiChannel> GetChannel (void) const;
  
  virtual void ConfigureStandard (enum WifiPhyStandard standard);

 /**
  * Assign a fixed random variable stream number to the random variables
  * used by this model.  Return the number of streams (possibly zero) that
  * have been assigned.
  *
  * \param stream first stream index to use
  * \return the number of stream indices assigned by this model
  */
  int64_t AssignStreams (int64_t stream);

  /**
   * \param freq the operating frequency on this node (2.4 GHz or 5GHz).
   */
  virtual void SetFrequency (uint32_t freq);
  /**
   * \return the operating frequency on this node
   */
  virtual uint32_t GetFrequency (void) const;
  /**
   * \param tx the number of transmitters on this node.
   */
  virtual void SetNumberOfTransmitAntennas (uint32_t tx);
  virtual uint32_t GetNumberOfTransmitAntennas (void) const;
  /**
   * \param rx the number of receivers on this node.
   */
  virtual void SetNumberOfReceiveAntennas (uint32_t rx) ;
  /**
   * \return the number of receivers on this node.
   */
  virtual uint32_t GetNumberOfReceiveAntennas (void) const;
  /**
   * Enable or disable short/long guard interval.
   *
   * \param guardInterval Enable or disable guard interval
   */
  virtual void SetGuardInterval (bool guardInterval);
  /**
   * Return whether guard interval is being used.
   *
   * \return true if guard interval is being used, false otherwise
   */
  virtual bool GetGuardInterval (void) const;
  /**
   * Enable or disable LDPC.
   * \param ldpc Enable or disable LDPC
   */
  virtual void SetLdpc (bool ldpc);
  /**
   * Return if LDPC is supported.
   *
   * \return true if LDPC is supported, false otherwise
   */
  virtual bool GetLdpc (void) const;
  /**
   * Enable or disable STBC.
   *
   * \param stbc Enable or disable STBC
   */
  virtual void SetStbc (bool stbc);
  /**
   * Return whether STBC is supported. 
   *
   * \return true if STBC is supported, false otherwise
   */
  virtual bool GetStbc (void) const;
  /**
   * Enable or disable Greenfield support.
   *
   * \param greenfield Enable or disable Greenfield
   */
  virtual void SetGreenfield (bool greenfield);
  /**
   * Return whether Greenfield is supported.
   *
   * \return true if Greenfield is supported, false otherwise
   */
  virtual bool GetGreenfield (void) const;
  /**
   * Return whether channel bonding is supported.
   * 
   * \return true if channel bonding is supported, false otherwise
   */
  virtual bool GetChannelBonding (void) const ;
  /**
   * Enable or disable channel bonding support.
   * 
   * \param channelbonding Enable or disable channel bonding
   */
  virtual void SetChannelBonding (bool channelbonding) ;

  virtual uint32_t GetNBssMembershipSelectors (void) const;
  virtual uint32_t GetBssMembershipSelector (uint32_t selector) const;
  virtual WifiModeList GetMembershipSelectorModes(uint32_t selector);
  /**
   * \return the number of MCS supported by this phy
   */
  virtual uint8_t GetNMcs (void) const;
  virtual uint8_t GetMcs (uint8_t mcs) const;

  virtual uint32_t WifiModeToMcs (WifiMode mode);
  virtual WifiMode McsToWifiMode (uint8_t mcs);

  //11ac: vht_standard
  virtual uint32_t WifiModeToAcMcs (WifiMode mode);
  virtual WifiMode AcMcsToWifiMode (uint8_t mcs, uint16_t bw);

	//802.11ac channel bonding
  double FindBusyThreshold (enum ChannelBonding ch, uint16_t bw) const;
  DynamicAccessFlag RestartBackoff (uint16_t) const;
  Ptr<WifiPhyStateHelper> GetPrimaryState(void) const;
  uint16_t GetChannelNumberS20 () const;
  void SetOperationalBandwidth (uint16_t id);
  void SetDynamicAccess (uint16_t id);
  void SetCurrentWidth (uint16_t id);
  uint16_t GetDynamicAccess () const;
  uint16_t GetOperationalBandwidth () const;
  uint16_t GetCurrentWidth () const;
  enum ChannelBonding OverlapCheck (uint16_t ch, uint16_t bw, uint16_t s20);

private:
  //YansWifiPhy (const YansWifiPhy &o);
  virtual void DoDispose (void);
  /**
   * Configure YansWifiPhy with appropriate channel frequency and
   * supported rates for 802.11a standard.
   */
  void Configure80211a (void);
  /**
   * Configure YansWifiPhy with appropriate channel frequency and
   * supported rates for 802.11b standard.
   */
  void Configure80211b (void);
  /**
   * Configure YansWifiPhy with appropriate channel frequency and
   * supported rates for 802.11g standard.
   */
  void Configure80211g (void);
  /**
   * Configure YansWifiPhy with appropriate channel frequency and
   * supported rates for 802.11a standard with 10MHz channel spacing.
   */
  void Configure80211_10Mhz (void);
  /**
   * Configure YansWifiPhy with appropriate channel frequency and
   * supported rates for 802.11a standard with 5MHz channel spacing.
   */
  void Configure80211_5Mhz ();
  void ConfigureHolland (void);
  /**
   * Configure YansWifiPhy with appropriate channel frequency and
   * supported rates for 802.11n standard.
   */
  void Configure80211n (void);
  /**
   * Return the energy detection threshold.
   *
   * \return the energy detection threshold.
   */

	//802.11ac standard
  void Configure80211ac (void);

  double GetEdThresholdW (void) const;
  /**
   * Convert from dBm to Watts.
   *
   * \param dbm the power in dBm
   * \return the equivalent Watts for the given dBm
   */
  double DbmToW (double dbm) const;
  /**
   * Convert from dB to ratio.
   *
   * \param db
   * \return ratio
   */
  double DbToRatio (double db) const;
  /**
   * Convert from Watts to dBm.
   *
   * \param w the power in Watts
   * \return the equivalent dBm for the given Watts
   */
  double WToDbm (double w) const;
  /**
   * Convert from ratio to dB.
   *
   * \param ratio
   * \return dB
   */
  double RatioToDb (double ratio) const;
  /**
   * Get the power of the given power level in dBm.
   * In YansWifiPhy implementation, the power levels are equally spaced (in dBm).
   *
   * \param power the power level
   * \return the transmission power in dBm at the given power level
   */
  
public:
	double GetPowerDbm (uint8_t power) const;
  /**
   * The last bit of the packet has arrived.
   *
   * \param packet the packet that the last bit has arrived
   * \param event the corresponding event of the first time the packet arrives
   */
private:
  void EndReceive (Ptr<Packet> packet, Ptr<InterferenceHelper::Event> event0,
			Ptr<InterferenceHelper::Event> event1);
  void EndAmpduReceive (Ptr<Packet> packet, Ptr<InterferenceHelper::Event> event0,
			Ptr<InterferenceHelper::Event> event1);
  void EndHeaderReceive (Ptr<Packet> packet, Ptr<InterferenceHelper::Event> event0,
			Ptr<InterferenceHelper::Event> event1, uint16_t bw);


private:
  double   m_edThresholdW;        //!< Energy detection threshold in watts
  double   m_ccaMode1ThresholdW;  //!< Clear channel assessment (CCA) threshold in watts

  double   m_txGainDb;            //!< Transmission gain (dB)
  double   m_rxGainDb;            //!< Reception gain (dB)
  double   m_txPowerBaseDbm;      //!< Minimum transmission power (dBm)
  double   m_txPowerEndDbm;       //!< Maximum transmission power (dBm)
  double   m_ctsTxPower;

  bool m_ignoreAck;
  uint32_t m_rtsCtsThreshold;
  bool m_subframeErr[64];

  uint32_t m_nTxPower;            //!< Number of available transmission power levels

  Ptr<YansWifiChannel> m_channel;        //!< YansWifiChannel that this YansWifiPhy is connected to
  uint16_t             m_channelNumber;  //!< Operating channel number
  Ptr<Object>          m_device;         //!< Pointer to the device
  Ptr<Object>          m_mobility;       //!< Pointer to the mobility model

  uint32_t m_numberOfTransmitters;  //!< Number of transmitters
  uint32_t m_numberOfReceivers;     //!< Number of receivers
  bool     m_ldpc;                  //!< Flag if LDPC is used
  bool     m_stbc;                  //!< Flag if STBC is used      
  bool     m_greenfield;            //!< Flag if GreenField format is supported
  bool     m_guardInterval;         //!< Flag if short guard interval is used
  bool     m_channelBonding;        //!< Flag if channel conding is used

	//802.11ac channel bonding
	uint16_t m_secondary20;
  uint16_t m_currentWidth;
  uint16_t m_operationalBandwidth;
  uint16_t m_da;

  //11ac: second_capture
  bool     m_secondCaptureCapability;
  Ptr<Packet> m_prevPacket;
  double m_prevSnr;
  double m_prevSnr1;
  double m_prevRxPowerW;
  double m_prevRxpowerDbm;  Time m_prevEndRx;
  Time m_prevStartRx;
  WifiMode m_prevMode;
  uint16_t m_prevBandwidth;
  bool m_prevWidth[2];


  /**
   * This vector holds the set of transmission modes that this
   * WifiPhy(-derived class) can support. In conversation we call this
   * the DeviceRateSet (not a term you'll find in the standard), and
   * it is a superset of standard-defined parameters such as the
   * OperationalRateSet, and the BSSBasicRateSet (which, themselves,
   * have a superset/subset relationship).
   *
   * Mandatory rates relevant to this WifiPhy can be found by
   * iterating over this vector looking for WifiMode objects for which
   * WifiMode::IsMandatory() is true.
   *
   * A quick note is appropriate here (well, here is as good a place
   * as any I can find)...
   *
   * In the standard there is no text that explicitly precludes
   * production of a device that does not support some rates that are
   * mandatory (according to the standard) for PHYs that the device
   * happens to fully or partially support.
   *
   * This approach is taken by some devices which choose to only support,
   * for example, 6 and 9 Mbps ERP-OFDM rates for cost and power
   * consumption reasons (i.e., these devices don't need to be designed
   * for and waste current on the increased linearity requirement of
   * higher-order constellations when 6 and 9 Mbps more than meet their
   * data requirements). The wording of the standard allows such devices
   * to have an OperationalRateSet which includes 6 and 9 Mbps ERP-OFDM
   * rates, despite 12 and 24 Mbps being "mandatory" rates for the
   * ERP-OFDM PHY.
   *
   * Now this doesn't actually have any impact on code, yet. It is,
   * however, something that we need to keep in mind for the
   * future. Basically, the key point is that we can't be making
   * assumptions like "the Operational Rate Set will contain all the
   * mandatory rates".
   */
  WifiModeList m_deviceRateSet;
  
  std::vector<uint32_t> m_bssMembershipSelectorSet;
  std::vector<uint8_t> m_deviceMcsSet;
  EventId m_endRxEvent;


  EventId m_endMpduRxEvent; // TNET

  Ptr<UniformRandomVariable> m_random;  //!< Provides uniform random variables.
  double m_channelStartingFrequency;    //!< Standard-dependent center frequency of 0-th channel in MHz
  Ptr<WifiPhyStateHelper> m_state[2];      //!< Pointer to WifiPhyStateHelper
  InterferenceHelper m_interference[2];    //!< Pointer to InterferenceHelper
  Time m_channelSwitchDelay;            //!< Time required to switch between channel

	/*
	 * For MLD IoTJ
	 */
private:
	//Ptr<Object> m_low;
	uint8_t m_link_indx; 
 	bool m_non_str;	bool m_earlyTxOn;
	Callback<void, Ptr<YansWifiPhy>, Time> m_notifyRxToOtherLink;	Callback<void, Ptr<YansWifiPhy>, Time> m_notifyTxToOtherLink;	Callback<void, Ptr<YansWifiPhy>, Time, uint8_t> m_notifyToOtherLink;
public:
	void SetMLDCallback (Callback <void, Ptr<YansWifiPhy>, Time> rxCallback,
										Callback <void, Ptr<YansWifiPhy>, Time> txCallback,
										Callback <void, Ptr<YansWifiPhy>, Time, uint8_t>callback);	void SwitchToOtherLinkRx (Time duration);	void SwitchToOtherLinkTx (Time duration);	void SwitchToOtherLink (Time duration, uint8_t indx);
	void LinkSwitchingOnOtherLink (Time dur, uint8_t indx) ; //TNET
	virtual void SetNumMLD (uint8_t num);
	virtual Ptr<WifiPhy> GetPhy(uint8_t indx) const;
	uint8_t GetLinkIndx() const;
	void SetNonStr();
	void LogAtDcf (Time A, Time B, enum WifiPhy::State C);
	void LogBC (Time a, uint8_t b);

	uint32_t m_logCollision [4][300];// TNET

	Ptr<MultiLinkTable> m_infoTable; //IoTJ
	uint8_t m_mldLinkBusyCounter;
	bool m_mldOn; //IoTJ

	WifiMacType m_lastTxFormat;


	void EndMpduReceive (Ptr<Packet> packet, Ptr<InterferenceHelper::Event> event0,
		Ptr<InterferenceHelper::Event> event1);//, Time mpdu_duration ,Time endTime);
	Time m_mpduDur; 
	uint8_t m_mpduIdx;
	uint8_t m_mpduMaxIdx;
	double m_per[64];
	Time m_subframeDuration[64];
	double m_randomLog[64];
	bool m_prevSet[64];
	uint8_t m_earlyT_type;

	uint32_t m_firstDecodedMpdu [128];

	double GetNoiseDbm();

	bool CurrentBssStatus();
	double ApRecentI();
	double CalMediumSyncLossSnr();

	bool m_mslTxOn;	void StateLog();
	bool m_fromMslTx;
	uint32_t m_fromMslTxNum;
	uint32_t m_fromMslSeq;

	Time m_totalTxInterval;
	Time m_lastTxTime;
	uint32_t m_totalTxNum;

	bool m_mslSeqTx;

	std::map<Mac48Address, double> m_interferenceSrcList;
	void RemoveInterferenceSrcList( Mac48Address addr);
	Time m_endPreamblePassing;

	virtual enum WifiPhy::State GetPhyState();

	EventId m_forceToTransmitTimer;
	bool m_oppTx;
	bool m_alwaysMLTx;
};

} // namespace ns3


#endif /* YANS_WIFI_PHY_H */
