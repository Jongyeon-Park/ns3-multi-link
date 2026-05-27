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
#include "interference-helper.h"
#include "wifi-phy.h"
#include "error-rate-model.h"
#include "ns3/simulator.h"
#include "ns3/log.h"
#include <algorithm>
#include "rbir.h" //11ac: mutiple_stream_tx_per
#include "correlation-matrix.h" //11ac: mutiple_stream_tx_per

NS_LOG_COMPONENT_DEFINE ("InterferenceHelper");

namespace ns3 {

/****************************************************************
 *       Phy event class
 ****************************************************************/

InterferenceHelper::Event::Event (uint32_t size, WifiMode payloadMode,
                                  enum WifiPreamble preamble,
                                  Time duration, double rxPower, WifiTxVector txVector)
  : m_size (size),
    m_payloadMode (payloadMode),
    m_preamble (preamble),
    m_startTime (Simulator::Now ()),
    m_endTime (m_startTime + duration),
    m_rxPowerW (rxPower),
    m_txVector (txVector),
		m_onDevice(false)
{
}

//TNET
InterferenceHelper::Event::Event (Time duration, double rxPower)
	:
    m_startTime (Simulator::Now ()),
  	 m_endTime (m_startTime + duration),
    m_rxPowerW (rxPower),m_onDevice (true)
{
}
InterferenceHelper::Event::~Event ()
{
}

Time
InterferenceHelper::Event::GetDuration (void) const
{
  return m_endTime - m_startTime;
}
Time
InterferenceHelper::Event::GetStartTime (void) const
{
  return m_startTime;
}
Time
InterferenceHelper::Event::GetEndTime (void) const
{
  return m_endTime;
}
double
InterferenceHelper::Event::GetRxPowerW (void) const
{
  return m_rxPowerW;
}


// consider txvector for power calculations
double 
InterferenceHelper::Event::GetRealRxPowerW (void) 
{	
	if (m_onDevice){
		return m_rxPowerW;
	}
	uint8_t nss = 	m_txVector.GetNss();
	double realRxPowerW = m_rxPowerW;
	if (nss == 1){
		std::complex<double> **ch = new std::complex<double> *[nss];
		for (int i=0;i<nss;i++)
			ch[i] = new std::complex<double>[nss];
		m_txVector.GetChannelMatrix (ch);
		double a = ch[0][0].real();
		double b = ch[0][0].imag();
		double squareValue = (a*a + b*b);
		realRxPowerW = m_rxPowerW*squareValue/2; 
		for(int j=0; j<nss; j++)
		{
			delete [] ch[j];
		}
		delete [] ch; 
	}
	else if (nss == 2){		std::complex<double> **ch = new std::complex<double> *[nss];
		for (int i=0;i<nss;i++)
			ch[i] = new std::complex<double>[nss];
		m_txVector.GetChannelMatrix (ch);
		double squareValue = 0;
		for (int i=0;i<nss;i++) {
			for (int j=0;j<nss;j++) {
				double a = ch[0][0].real();
				double b = ch[0][0].imag();
				squareValue += (a*a + b*b)/2;
			}
		}
		realRxPowerW = m_rxPowerW*squareValue/2; 
		for(int j=0; j<nss; j++)
		{
			delete [] ch[j];
		}
		delete [] ch; 
	}		
	if ((nss == 1)&&(m_txVector.GetNtx() > 1)) {
		realRxPowerW *= static_cast<double>(m_txVector.GetNtx());
		//realRxPowerDbm = WToDbm(realRxPowerW);
	}

	return realRxPowerW;
}
uint32_t
InterferenceHelper::Event::GetSize (void) const
{
  return m_size;
}
WifiMode
InterferenceHelper::Event::GetPayloadMode (void) const
{
  return m_payloadMode;
}
enum WifiPreamble
InterferenceHelper::Event::GetPreambleType (void) const
{
  return m_preamble;
}

WifiTxVector
InterferenceHelper::Event::GetTxVector (void) const
{
  return m_txVector;
}


/****************************************************************
 *       Class which records SNIR change events for a
 *       short period of time.
 ****************************************************************/

InterferenceHelper::NiChange::NiChange (Time time, double delta)
  : m_time (time),
    m_delta (delta)
{
}
Time
InterferenceHelper::NiChange::GetTime (void) const
{
  return m_time;
}
double
InterferenceHelper::NiChange::GetDelta (void) const
{
  return m_delta;
}
bool
InterferenceHelper::NiChange::operator < (const InterferenceHelper::NiChange& o) const
{
  return (m_time < o.m_time);
}

/****************************************************************
 *       The actual InterferenceHelper
 ****************************************************************/

InterferenceHelper::InterferenceHelper ()
  : m_errorRateModel (0),
    m_firstPower (0.0),
    m_rxing (false),
    m_PI (3.141592653589793),
    m_antennaCorrelation (0)
{
	for(int i=0; i < 2;i++){
		for(int j=0; j < 2;j++){
			WH[i][j] = 0.0;
			WW[i][j] = 0.0;
		}
		A[i] = 0.0;
		B[i] = 0.0;
	}
	m_PPSINR = true;
}
InterferenceHelper::~InterferenceHelper ()
{
  EraseEvents ();
  m_errorRateModel = 0;
}

Ptr<InterferenceHelper::Event>
InterferenceHelper::Add (uint32_t size, WifiMode payloadMode,
                         enum WifiPreamble preamble,
                         Time duration, double rxPowerW, WifiTxVector txVector)
{
  Ptr<InterferenceHelper::Event> event;

  event = Create<InterferenceHelper::Event> (size,
                                             payloadMode,
                                             preamble,
                                             duration,
                                             rxPowerW,
                                             txVector);
  AppendEvent (event);
  return event;
}

// TNET
Ptr<InterferenceHelper::Event>
InterferenceHelper::Add (Time duration, double rxPowerW)
{
  Ptr<InterferenceHelper::Event> event;

  event = Create<InterferenceHelper::Event> (duration,
                                             rxPowerW);
  AppendEvent (event);
  return event;
}

//11ac: mutiple_stream_tx_per
void 
InterferenceHelper::SetAntennaCorrelation (bool antennaCorrelation)
{
	m_antennaCorrelation = antennaCorrelation;
}

void
InterferenceHelper::SetNoiseFigure (double value)
{
  m_noiseFigure = value;
}

void
InterferenceHelper::SetPPSINRmodel (bool set)
{
  m_PPSINR = set;
}

double
InterferenceHelper::GetNoiseFigure (void) const
{
  return m_noiseFigure;
}

void
InterferenceHelper::SetErrorRateModel (Ptr<ErrorRateModel> rate)
{
  m_errorRateModel = rate;
}

Ptr<ErrorRateModel>
InterferenceHelper::GetErrorRateModel (void) const
{
  return m_errorRateModel;
}

Time
InterferenceHelper::GetEnergyDuration (double energyW)
{
  Time now = Simulator::Now ();
  double noiseInterferenceW = 0.0;
  Time end = now;
  noiseInterferenceW = m_firstPower;
  for (NiChanges::const_iterator i = m_niChanges.begin (); i != m_niChanges.end (); i++)
    {
      noiseInterferenceW += i->GetDelta ();
      end = i->GetTime ();
      if (end < now)
        {
          continue;
        }
      if (noiseInterferenceW < energyW)
        {
          break;
        }
    }
  return end > now ? end - now : MicroSeconds (0);
}

void
InterferenceHelper::AppendEvent (Ptr<InterferenceHelper::Event> event)
{
  Time now = Simulator::Now ();
	NS_LOG_DEBUG ("start=" << event->GetStartTime ().GetMicroSeconds() <<
				"us, end=" <<  event->GetEndTime ().GetMicroSeconds() <<
				"us, power=" << WToDbm(event->GetRealRxPowerW ()) );
  if (!m_rxing)
    {
      NiChanges::iterator nowIterator = GetPosition (now);
      for (NiChanges::iterator i = m_niChanges.begin (); i != nowIterator; i++)
        {
          m_firstPower += i->GetDelta ();
        }
	  if (m_firstPower < 0) {		  m_firstPower = 0;
	  }
      m_niChanges.erase (m_niChanges.begin (), nowIterator);
      m_niChanges.insert (m_niChanges.begin (), NiChange (event->GetStartTime (), event->GetRealRxPowerW ())); //channel bug fix
    }
  else
    {
      AddNiChangeEvent (NiChange (event->GetStartTime (), event->GetRealRxPowerW ()));// channel bug fix
    }
  AddNiChangeEvent (NiChange (event->GetEndTime (), -event->GetRealRxPowerW ()));// channel bug fix

}


double
InterferenceHelper::CalculateSnr (double signal, double noiseInterference, WifiMode mode) const
{
  // thermal noise at 290K in J/s = W
  static const double BOLTZMANN = 1.3803e-23;
  // Nt is the power of thermal noise in W
  double Nt = BOLTZMANN * 290.0 * 20000000; //mode.GetBandwidth ();  // receiver noise Floor (W) which accounts for thermal noise and non-idealities of the receiver
  double noiseFloor = m_noiseFigure * Nt;
  double noise = noiseFloor + noiseInterference;
  double snr = signal / noise;
  return snr;
}

//11ac: mutiple_stream_tx_per
double
InterferenceHelper::CalculateSnr (double signal, double noiseInterference, WifiTxVector txVector)
{
	NS_LOG_DEBUG("signal " << signal << " noise " << noiseInterference << " nss " << (int) txVector.GetNss() << " mode " << txVector.GetMode() << " bw " << (int)txVector.GetBandwidth());
  // thermal noise at 290K in J/s = W
  static const double BOLTZMANN = 1.3803e-23;
  // Nt is the power of thermal noise in W
  double Nt = BOLTZMANN * 290.0 * 20000000; //txVector.GetMode().GetBandwidth ();  // receiver noise Floor (W) which accounts for thermal noise and non-idealities of the receiver
  uint8_t nss = txVector.GetNss();

  double noiseFloor = nss*m_noiseFigure * Nt;  double noise = noiseFloor + noiseInterference;
  double snr = signal / noise;

  if (nss == 1)
  {
    std::complex<double> **ch = new std::complex<double> *[nss];
    for (int i=0;i<nss;i++)
  	  ch[i] = new std::complex<double>[nss];
    txVector.GetChannelMatrix (ch);
    double a = ch[0][0].real();
    double b = ch[0][0].imag();
    double squareValue = (a*a + b*b);
    snr = snr*squareValue/2; 
      for(int j=0; j<nss; j++)
      {
        delete [] ch[j];
      }
      delete [] ch;
  } else if (nss == 2) {    std::complex<double> **ch = new std::complex<double> *[nss];
    for (int i=0;i<nss;i++)
  	  ch[i] = new std::complex<double>[nss];
    txVector.GetChannelMatrix (ch);
    double squareValue = 0;
    for (int i=0;i<nss;i++) {
	for (int j=0;j<nss;j++) {
	    double a = ch[0][0].real();
	    double b = ch[0][0].imag();
	    squareValue += (a*a + b*b)/2;
	}
    }
    snr = snr*squareValue/2;      for(int j=0; j<nss; j++)
      {
        delete [] ch[j];
      }
      delete [] ch;
  }
	if ((nss == 1)&&(txVector.GetNtx() > 1)) {
		snr *= static_cast<double>(txVector.GetNtx());
		//realRxPowerDbm = WToDbm(realRxPowerW);
	}

  return snr;
 
}
double
InterferenceHelper::GetNoiseFloor () const
{
  // thermal noise at 290K in J/s = W
  static const double BOLTZMANN = 1.3803e-23;
  // Nt is the power of thermal noise in W
  double Nt = BOLTZMANN * 290.0 * 20000000; //txVector.GetMode().GetBandwidth ();  // receiver noise Floor (W) which accounts for thermal noise and non-idealities of the receiver
  double noiseFloor = m_noiseFigure * Nt;
  return noiseFloor;
}

double
InterferenceHelper::CalculateSnr (double signal, double noiseInterference, WifiTxVector txVector, uint16_t subframeIdx)
{
	NS_LOG_DEBUG("signal " << signal << " noise " << noiseInterference << " nss " << (int) txVector.GetNss() << " mode " << txVector.GetMode() << " bw " << (int)txVector.GetBandwidth());
  if(subframeIdx==0 || subframeIdx==1)
    subframeIdx=0;
  else
    subframeIdx=subframeIdx-1;
  // thermal noise at 290K in J/s = W
  static const double BOLTZMANN = 1.3803e-23;
  // Nt is the power of thermal noise in W
  double Nt = BOLTZMANN * 290.0 * 20000000; //txVector.GetMode().GetBandwidth ();  // receiver noise Floor (W) which accounts for thermal noise and non-idealities of the receiver
  uint8_t nss = txVector.GetNss();
  double noiseFloor = nss*m_noiseFigure * Nt;  double noise = noiseFloor + noiseInterference;
  double snr = signal / noise;
  
  if (nss == 1)
  {
    std::complex<double> **ch = new std::complex<double> *[nss];
    for (int i=0;i<nss;i++)
    {
      ch[i] = new std::complex<double>[nss];
    }
    txVector.GetChannelMatrix(ch);

    double a = ch[0][0].real();
    double b = ch[0][0].imag();
    double squareValue = (a*a + b*b);
    snr = snr*squareValue/2;

    NS_LOG_DEBUG("org=" << 10*log10(snr));
    for(int j=0; j<nss; j++)
    {
      delete [] ch[j];
    }
    delete [] ch;
    return snr;
  } else if (nss == 2) {    std::complex<double> **ch = new std::complex<double> *[nss];
    for (int i=0;i<nss;i++)
  	  ch[i] = new std::complex<double>[nss];
    txVector.GetChannelMatrix (ch);
    double squareValue = 0;
    for (int i=0;i<nss;i++) {
	for (int j=0;j<nss;j++) {
	    double a = ch[0][0].real();
	    double b = ch[0][0].imag();
	    squareValue += (a*a + b*b)/2;
	}
    }
    snr = snr*squareValue/2;	if ((nss == 1)&&(txVector.GetNtx() > 1)) {
		snr *= static_cast<double>(txVector.GetNtx());
		//realRxPowerDbm = WToDbm(realRxPowerW);
	}

      for(int j=0; j<nss; j++)
      {
        delete [] ch[j];
      }
      delete [] ch;
    return snr;
  }


  std::complex<double> **ch = new std::complex<double> *[nss];
  for (int i=0;i<nss;i++)
  	{
  	ch[i] = new std::complex<double>[nss];
  	}
  std::complex<double> **mmse = new std::complex<double> *[nss];
  std::complex<double> **temp = new std::complex<double> *[nss];
  for (int i=0;i<nss;i++)
  	{
  	mmse[i] = new std::complex<double>[nss];
	temp[i] = new std::complex<double>[nss];
  	}

  for (int i=0;i<nss;i++)
  	for (int j=0;j<nss;j++)
	{	mmse[i][j] = RTx[i][j]; //mmse = RTx
	}

  txVector.GetChannelMatrix(ch);

  //bug report : input channel variance 1
  for (int i=0;i<nss;i++)
  	for (int j=0;j<nss;j++)
	{	ch[i][j] /= std::sqrt(2);
	}

  MtxMultiplication(ch, mmse, nss, temp); //temp = ch*RTx
  for (int i=0;i<nss;i++)
  	for (int j=0;j<nss;j++)
	{ mmse[i][j] = RRx[i][j]; //mmse = RRx
	}

  if (m_antennaCorrelation)
      {MtxMultiplication(mmse, temp, nss, ch); }//ch = RRx*ch*RTx: channel which reflect antenna correlation
  	
  for (int i=0;i<nss;i++)
  	for (int j=0;j<nss;j++)
	{	temp[i][j] = ch[i][j];}

  
  Hermitian(temp, nss); //temp = hermitian(ch)
  MtxMultiplication(temp, ch, nss, mmse); //mmse = hermitian(ch)*ch
  
  for(int i=0;i<nss;i++)
      mmse[i][i].real() +=noise*nss /signal; //mmse = hermitian(ch)*ch + N0I

  Inverse(mmse, nss, temp); //temp = inverse(hermitian(ch)*ch + N0I)
  Hermitian(ch, nss); //ch = hermitian(ch)
  MtxMultiplication(temp, ch, nss, mmse); //mmse = MMSE weight matrix
  Hermitian(ch, nss); //ch = ch
  Transpose(ch, nss); //ch = transpose(ch)

  double *sinr = new double[nss];
  double interference;
  double noiseAmplification;
  for (int i=0; i<nss; i++)
  {
    interference = 0;
    noiseAmplification = 0;
    for (int j=0; j<nss; j++)
    {
      noiseAmplification += std::norm (mmse[i][j]) ;
      if (j!=i)
      	interference += std::norm(VectorMultiplication(mmse[i],ch[j],nss));
    }
    interference += nss*noise*noiseAmplification/signal;
    sinr[i] = std::norm(VectorMultiplication(mmse[i],ch[i],nss)) / interference;
    NS_LOG_DEBUG("sinr of " << i << "th stream=" << 10*log10(sinr[i]) << " if=" << 10*log10(interference));
  }

  for(int i=0; i<nss;i++)
  {
  delete [] ch[i];
  delete [] mmse[i];
  delete [] temp[i];
  }
  delete [] ch;
  delete [] mmse;
  delete [] temp;

  uint8_t cons_mode;
  switch (txVector.GetMode().GetConstellationSize () ) 
  {
	case 2:cons_mode=0; break;
	case 4:cons_mode=1; break;
	case 16:cons_mode=2; break;
	case 64:cons_mode=3; break;
	default:cons_mode=0; 
  }

  double eesm = 0;
  double esnr ;
  uint8_t snr_idx ;
  double min_sinr = 100;
  for (int i=0; i<nss; i++)
  {
     sinr[i] = 10.0*std::log10(sinr[i]);
     if (sinr[i] < min_sinr)
	 {	min_sinr = sinr[i];}
     if (sinr[i] < -20.0){sinr[i]= -20.0;}
     if (sinr[i] > 27.0){sinr[i]= 27.0;}
     snr_idx = (uint8_t)( (sinr[i]+20)*2 );
     eesm += RBIR[	cons_mode][snr_idx];
     
  }
  eesm /= nss;
  
  delete [] sinr;

  uint8_t current, prev = 0;
  for (int sidx =0; sidx<95; sidx++)
  {
	current = sidx;
	if (eesm <= RBIR[cons_mode][sidx])
	{	break;}
       prev = sidx;
  }
  if ( (RBIR[cons_mode][current]-eesm) > (eesm-RBIR[cons_mode][prev]) )
  	{esnr = prev;}
  else
  	{esnr = current;}
  esnr = esnr/2 - 20;
  if(esnr < min_sinr)
  	{esnr = min_sinr;}


  esnr = std::pow (10.0, esnr/10.0);
  NS_LOG_DEBUG("esnr=" << 10*std::log10(esnr)); 
  return esnr;
}
// for Preamble Passing (nss=1)
double
InterferenceHelper::CalculateDecodingSnr (double signal, double noiseInterference, WifiTxVector txVector, uint16_t subframeIdx)
{
	NS_LOG_DEBUG("signal " << signal << " noise " << noiseInterference << " nss " << (int) txVector.GetNss() << " mode " << txVector.GetMode() << " bw " << (int)txVector.GetBandwidth());
  if(subframeIdx==0 || subframeIdx==1)
    subframeIdx=0;
  else
    subframeIdx=subframeIdx-1;
  // thermal noise at 290K in J/s = W
  static const double BOLTZMANN = 1.3803e-23;
  // Nt is the power of thermal noise in W
  double Nt = BOLTZMANN * 290.0 * 20000000; //txVector.GetMode().GetBandwidth ();  // receiver noise Floor (W) which accounts for thermal noise and non-idealities of the receiver
  uint8_t nss = txVector.GetNss();
  double noiseFloor = nss*m_noiseFigure * Nt;  double noise = noiseFloor + noiseInterference;
  double snr = signal / noise;
  double chgain;
  double iSINR = snr;
  double pSINR = signal / (noiseFloor + m_lastHeaderI);
 
  if (nss == 1)
  {
    std::complex<double> **ch = new std::complex<double> *[nss];
    for (int i=0;i<nss;i++)
    {
      ch[i] = new std::complex<double>[nss];
    }
    txVector.GetChannelMatrix(ch);

    double a = ch[0][0].real();
    double b = ch[0][0].imag();
    double squareValue = (a*a + b*b);
    chgain = squareValue/2;
    snr = snr*squareValue/2;

    NS_LOG_DEBUG("org=" << 10*log10(snr) << " with channel gain: " << a << " " << b << " " << chgain);
    for(int j=0; j<nss; j++)
    {
      delete [] ch[j];
    }
    delete [] ch;
    double num=chgain*iSINR;
    double denum=(1/chgain)+iSINR;
    denum *= (1/pSINR);
    denum += 1;
	if (!m_PPSINR) {
		denum = 1;
	}
    double decSINR = num/denum;
    NS_LOG_DEBUG("sinr: " << 10*log10(decSINR) << " with iSINR=" << 10*log10(num) << " & pSINR=" << 10*log10(m_lastHeaderSnr) << ", chgain=" << chgain);

    return decSINR;
  }

  return snr;
 
 }
// MMSE SNR
double
InterferenceHelper::CalculateMMSESnr (double signal, double noiseInterference, WifiTxVector txVector, uint16_t subframeIdx, uint16_t ss)
{
	NS_LOG_DEBUG("signal " << signal << " noise " << noiseInterference << " nss " << (int) txVector.GetNss() << " mode " << txVector.GetMode() << " bw " << (int)txVector.GetBandwidth());
  if(subframeIdx==0 || subframeIdx==1)
    subframeIdx=0;
  else
    subframeIdx=subframeIdx-1;
  // thermal noise at 290K in J/s = W
  static const double BOLTZMANN = 1.3803e-23;
  // Nt is the power of thermal noise in W
  double Nt = BOLTZMANN * 290.0 * 20000000; //txVector.GetMode().GetBandwidth ();  // receiver noise Floor (W) which accounts for thermal noise and non-idealities of the receiver
  double noiseFloor = m_noiseFigure * Nt;
  double noise = noiseFloor + noiseInterference;
  double snr = signal / noise;
  double iSINR = snr;
  double pSINR = signal / (noiseFloor + m_lastHeaderI);
  
  //caudal loss: obtaining channel information
  //bool caudalOn = txVector.GetCaudalLoss();
  uint8_t nss = txVector.GetNss();

  NS_ASSERT(nss > 1);
  
  double interference = 0.0;
  double noiseAmplification;
  
  noiseAmplification = WW[ss][ss];
  for (int i=0; i<nss; i++)
  {
	if(i!=ss)
	{ interference += WH[ss][i]; }
  }
  interference *= iSINR;
  double noise_pre = (A[ss] + iSINR*B[ss])/(static_cast<double>(nss)*pSINR);
  if (!m_PPSINR) {
	  noise_pre = 0;
  }
  double num=iSINR*WH[ss][ss];
  double denum=interference + noiseAmplification + noise_pre;
  double decSINR = num/denum;
  NS_LOG_DEBUG("sinr of " << ss << "th stream=" << 10*log10(decSINR) << " with iSINR=" << 10*log10(iSINR) << " & pSINR=" << 10*log10(pSINR));

  return decSINR;
  
}

double
InterferenceHelper::GetCurrentI (void)
{
  double currentI = m_firstPower;
  Time now = Simulator::Now();
  NiChanges::iterator nowIterator = GetPosition(now);
  for (NiChanges::iterator i = m_niChanges.begin(); i != nowIterator; i++)
  {
	currentI += i->GetDelta();
  }
  return currentI;
}
double
InterferenceHelper::GetRecentI(Time window)
{
	double currentI = m_firstPower;
	if (currentI < 0) {
		currentI = 0;
	}
	Time now = Simulator::Now();
	Time pifsBefore = now - window;
	NiChanges::iterator nowIterator = GetPosition(now);
	double pifsPower = 1e-33;
	for (NiChanges::iterator i = m_niChanges.begin(); i != nowIterator; i++)
	{
		Time t = i->GetTime();
		if (t < pifsBefore) {
			currentI += i->GetDelta();
			pifsPower = currentI;
		} else {
			if (currentI > pifsPower) {
				pifsPower = currentI;
			}
			currentI += i->GetDelta();
			if (currentI > pifsPower) {
				pifsPower = currentI;
			}
		}
	}
	return pifsPower;
}

double
InterferenceHelper::CalculateNoiseInterferenceW (Ptr<InterferenceHelper::Event> event, NiChanges *ni) const
{
  double noiseInterference = m_firstPower;
  NS_ASSERT (m_rxing);
  for (NiChanges::const_iterator i = m_niChanges.begin () + 1; i != m_niChanges.end (); i++)
    {
      if ((event->GetEndTime () == i->GetTime ()) && event->GetRealRxPowerW () == -i->GetDelta ())
        {
          break;
        }
      ni->push_back (*i);
    }
  ni->insert (ni->begin (), NiChange (event->GetStartTime (), noiseInterference));
  ni->push_back (NiChange (event->GetEndTime (), 0));
  return noiseInterference;
}
double
InterferenceHelper::CalculateNoiseInterferenceW (Ptr<InterferenceHelper::Event> event, NiChanges *ni, double *strongest)
{
  double noiseInterference = m_firstPower;
  *strongest = m_firstPower;
  double tmpI = m_firstPower;
  NS_ASSERT (m_rxing);
  for (NiChanges::const_iterator i = m_niChanges.begin () + 1; i != m_niChanges.end (); i++)
    {
	  tmpI += i->GetDelta();
	  if (tmpI > *strongest) {
		  *strongest = tmpI;
	  }
      if ((event->GetEndTime () == i->GetTime ()) && event->GetRealRxPowerW () == -i->GetDelta ())
        {
          break;
        }
      ni->push_back (*i);
    }
  ni->insert (ni->begin (), NiChange (event->GetStartTime (), noiseInterference));
  ni->push_back (NiChange (event->GetEndTime (), 0));
  return noiseInterference;
}

//802.11ac channel bonding
double
InterferenceHelper::CalculateChunkSuccessRate (double snir, Time duration, WifiMode mode, uint16_t bw) const
{
  if (duration == NanoSeconds (0))
    {
      return 1.0;
    }
  uint32_t rate = mode.GetPhyRate ();
  uint16_t bandWidth = bw/20;
  uint64_t nbits = (uint64_t)(rate * duration.GetSeconds ()) / bandWidth;
  double csr = m_errorRateModel->GetChunkSuccessRate (mode, snir, (uint32_t)nbits);
  return csr;
}
double
InterferenceHelper::CalculateChunkSuccessRate (double snir1, double snir2, Time duration, WifiMode mode, uint16_t bw) const
{
  if (duration == NanoSeconds (0))
    {
      return 1.0;
    }
  uint32_t rate = mode.GetPhyRate ();
  uint16_t bandWidth = bw/20;
  uint64_t nbits = (uint64_t)(rate * duration.GetSeconds ()) / bandWidth;
  double csr1 = m_errorRateModel->GetChunkSuccessRate (mode, snir1, (uint32_t)nbits);
  double csr2 = m_errorRateModel->GetChunkSuccessRate (mode, snir2, (uint32_t)nbits);
  return csr1*csr2;
}
double
InterferenceHelper::CalculateChunkSuccessRate (double snir, Time duration, WifiMode mode) const
{
  if (duration == NanoSeconds (0))
    {
      return 1.0;
    }
  uint32_t rate = mode.GetPhyRate ();
  uint64_t nbits = (uint64_t)(rate * duration.GetSeconds ());
  double csr = m_errorRateModel->GetChunkSuccessRate (mode, snir, (uint32_t)nbits);
  return csr;
}

//11ac: mutiple_stream_tx_per -CalculateSnr(payloadMode) -> CalculateSnr(payloadTxVector)
double
InterferenceHelper::CalculatePer (Ptr<const InterferenceHelper::Event> event, NiChanges *ni) 
{
  double psr = 1.0; /* Packet Success Rate */
  NiChanges::iterator j = ni->begin ();
  Time previous = (*j).GetTime ();
  WifiMode payloadMode = event->GetPayloadMode ();
  WifiTxVector txVector = event->GetTxVector ();
  bool MMSE = false;
  if (txVector.GetNss() > 1) { MMSE = true; }
  WifiPreamble preamble = event->GetPreambleType ();
  //WifiMode headerMode = WifiPhy::GetPlcpHeaderMode (payloadMode, preamble);
  Time plcpHeaderStart = (*j).GetTime () + MicroSeconds (WifiPhy::GetPlcpPreambleDurationMicroSeconds (payloadMode, preamble)); //packet start time+ preamble
  Time PayloadStart = plcpHeaderStart + MicroSeconds (WifiPhy::GetPlcpHeaderDurationMicroSeconds (payloadMode, preamble)) + MicroSeconds (WifiPhy::GetPlcpHtSigHeaderDurationMicroSeconds (payloadMode, preamble)) + MicroSeconds (WifiPhy::GetPlcpHtTrainingSymbolDurationMicroSeconds (payloadMode, preamble, txVector));
  double noiseInterferenceW = (*j).GetDelta ();
  //double noiseFloor = GetNoiseFloor();
  double powerW = event->GetRxPowerW ();
  uint16_t bw = payloadMode.GetBandwidth()/1000000;
  j++;
  while (ni->end () != j)
    {
      Time current = (*j).GetTime ();
      //Case 1: Both prev and curr point to the payload
      if (previous >= PayloadStart)
        {
	if (MMSE) {
		double snr1 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,0);
		double snr2 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,1);
	        psr *= CalculateChunkSuccessRate (snr1, snr2,
                                            current - previous,
                                            payloadMode, bw);
	} else {
	
	  double instSnr = CalculateDecodingSnr (powerW, noiseInterferenceW, txVector,1);
          psr *= CalculateChunkSuccessRate (instSnr,
                                            current - previous,
                                            payloadMode, bw);
	}
        }
      else if (previous >= plcpHeaderStart)
        {
          //Case 4a: current after payload start  
          if (current >= PayloadStart)
             {
		if (MMSE) {
			double snr1 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,0);
			double snr2 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,1);
		        psr *= CalculateChunkSuccessRate (snr1, snr2,
              	                              current - previous,
               	                             payloadMode, bw);
		} else {

		   double instSnr = CalculateDecodingSnr (powerW, noiseInterferenceW, txVector,1);
 	           psr *= CalculateChunkSuccessRate (instSnr,
                                                      current - PayloadStart,
                                                      payloadMode, bw);
		}
             }
        }
      //Case 5: previous is in the preamble works for all cases
      else
        {
          if (current >= PayloadStart)
            {
		if (MMSE) {
			double snr1 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,0);
			double snr2 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,1);
		        psr *= CalculateChunkSuccessRate (snr1, snr2,
              	                              current - previous,
               	                             payloadMode, bw);
		} else {

	      double instSnr = CalculateDecodingSnr (powerW, noiseInterferenceW, txVector,1);
 	  
        psr *= CalculateChunkSuccessRate (instSnr,
                                                current - PayloadStart,
                                                payloadMode, bw); 
		}
            }
        }
      noiseInterferenceW += (*j).GetDelta ();
      previous = (*j).GetTime ();
      j++;
    }

  double per = 1 - psr;
  return per;
}


struct InterferenceHelper::SnrPer
InterferenceHelper::CalculateSnrPer (Ptr<InterferenceHelper::Event> event)
{
  NiChanges ni;
  double noiseInterferenceW = CalculateNoiseInterferenceW (event, &ni);
  double snr = CalculateSnr (event->GetRxPowerW (),
                             noiseInterferenceW,
                             event->GetTxVector());
  /* calculate the SNIR at the start of the packet and accumulate
   * all SNIR changes in the snir vector.
   */
  double per = CalculatePer (event, &ni);

  struct SnrPer snrPer;
  snrPer.snr = snr;
  snrPer.per = per;
  
  return snrPer;
}

//phy module for ampdu reception
double
InterferenceHelper::CalculateAmpduSubframePer (WifiMode payloadMode,double snr, uint32_t size) const
{
	NS_LOG_FUNCTION(this);

	double per = 1 - m_errorRateModel->GetChunkSuccessRate (payloadMode, snr, size * 8);

  return per;
}

//802.11ac channel bonding: per mpdu error calculation
std::list<struct InterferenceHelper::SnrPer>
InterferenceHelper::CalculateAmpduSnrPer (Ptr<InterferenceHelper::Event> event, uint32_t size, uint16_t ampduSize, Ptr<Packet> packet)
{
	NS_LOG_FUNCTION(this << event);
  NiChanges ni;
  double noiseInterferenceW = CalculateNoiseInterferenceW (event, &ni);
  double snr = CalculateSnr (event->GetRxPowerW (),
                             noiseInterferenceW,
                             event->GetTxVector ());
	std::list<struct InterferenceHelper::SnrPer> snrPers;
  double per[ampduSize+1];
  double sinr[ampduSize+1];
  uint16_t k=0;
  for(k=0;k<ampduSize+1;k++)
  {
    per[k]=0;
    sinr[k]=0;
  }
  sinr[0] = snr;
  CalculateAmpduPer(event, &ni, packet, per, sinr);
  struct SnrPer snrPer;
  for(k=0;k<ampduSize+1;k++)
  {
    snrPer.snr = sinr[k];
    snrPer.per = per[k];
    snrPers.push_back(snrPer);
  }
  return snrPers;
}

void
InterferenceHelper::DeleteChannelMatrix(Ptr<const InterferenceHelper::Event> event)
{
  event->GetTxVector().DeleteChannelMatrix();
}

//2409 TNET calculate per of MPDU on A-MPDU
double
InterferenceHelper::CalculateMpduPerInAmpdu (Ptr<InterferenceHelper::Event> event, 
							Ptr<Packet> packet, Time startTime,  Time duration, uint8_t subframeIndex)
{
	NS_LOG_FUNCTION(this << event);
  NiChanges ni;

  double noiseInterference = m_firstPower;
	for (NiChanges::const_iterator i = m_niChanges.begin () + 1; i != m_niChanges.end (); i++)
	{
		if ((event->GetEndTime () == i->GetTime ()) && event->GetRealRxPowerW () == -i->GetDelta ())
		{
			break;
		}
		ni.push_back (*i);
	}
	ni.insert (ni.begin (), NiChange (event->GetStartTime (), noiseInterference));
  ni.push_back (NiChange (event->GetEndTime (), 0));
  
	Time mpdu_start = startTime;
	Time mpdu_end = startTime + duration;
  NiChanges::iterator j = ni.begin ();
  Time previous = (*j).GetTime ();

  WifiMode payloadMode = event->GetPayloadMode ();
  WifiTxVector txVector = event->GetTxVector();

	bool MMSE=false;
  if (txVector.GetNss() > 1) { MMSE = true; }
  //WifiPreamble preamble = event->GetPreambleType ();
  //WifiMode headerMode = WifiPhy::GetPlcpHeaderMode (payloadMode, preamble);
  double noiseInterferenceW = (*j).GetDelta ();
  //double noiseFloor = GetNoiseFloor();
  double powerW = event->GetRxPowerW ();
  NS_LOG_DEBUG("Preamble RxPower=" << 10*log10(powerW));
  //double ampduSize = packet->GetSize();
  uint16_t bw = payloadMode.GetBandwidth()/1000000;
  //ampdu subframe time location
  double psr=1.0;
  //uint16_t k=0;

	j++;

  while(ni.end () != j)
	{
		Time current = (*j).GetTime();

    NS_LOG_DEBUG("previous="<< previous << " current=" << current << ", subframeIndex=" << +subframeIndex);
		if ( previous <= mpdu_start && current >= mpdu_start ){ // interence before mpdu

			if (current<= mpdu_end){
				if (MMSE){
					NS_ASSERT(false);
					double snr1 =  CalculateMMSESnr (powerW, noiseInterferenceW, txVector, 1, 0);
					double snr2 =  CalculateMMSESnr (powerW, noiseInterferenceW, txVector, 1, 1);
					psr *= CalculateChunkSuccessRate(snr1, snr2, current - previous, payloadMode, bw);
				}else{
					double instSnr = CalculateDecodingSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
					psr *= CalculateChunkSuccessRate (instSnr, 
							current - mpdu_start, payloadMode, bw);
				}
			}else{
				if (MMSE){
					NS_ASSERT(false);
				}else{
					double instSnr = CalculateDecodingSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
					psr *= CalculateChunkSuccessRate (instSnr, 
							mpdu_end - mpdu_start, payloadMode, bw);
				}
			}

			previous = current;
		}else if (previous >= mpdu_start && previous <= mpdu_end){ // interference after mpdu
			if ( current <= mpdu_end){
				if (MMSE){
					NS_ASSERT(false);
					/* TO DO */
				}else{
					double instSnr = CalculateDecodingSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
					psr *= CalculateChunkSuccessRate (instSnr, 
							current - previous, payloadMode, bw);
				}
			}else{
				if (MMSE){
					NS_ASSERT(false);
					/* TO DO */
				}else{
					double instSnr = CalculateDecodingSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
					psr *= CalculateChunkSuccessRate (instSnr, 
							mpdu_end - previous, payloadMode, bw);
				}
			}
		}else if (previous > mpdu_end ){ // END
			return 1-psr;
		}
		noiseInterferenceW += (*j).GetDelta();
		previous = current;
		j++;
	}
	return 1-psr;
}
//ampdu per calculation
void
InterferenceHelper::CalculateAmpduPer (Ptr<const InterferenceHelper::Event> event, NiChanges *ni, Ptr<Packet> packet, double per[], double sinr[]) 
{
	NS_LOG_FUNCTION(this);
  NiChanges::iterator j = ni->begin ();
  Time previous = (*j).GetTime ();
  WifiMode payloadMode = event->GetPayloadMode ();
  WifiTxVector txVector = event->GetTxVector();
  bool MMSE = false;
  if (txVector.GetNss() > 1) { MMSE = true; }
  WifiPreamble preamble = event->GetPreambleType ();
  //WifiMode headerMode = WifiPhy::GetPlcpHeaderMode (payloadMode, preamble);
  Time plcpHeaderStart = (*j).GetTime () + MicroSeconds (WifiPhy::GetPlcpPreambleDurationMicroSeconds (payloadMode, preamble));
  Time PayloadStart = plcpHeaderStart + MicroSeconds (WifiPhy::GetPlcpHeaderDurationMicroSeconds (payloadMode, preamble)) + MicroSeconds (WifiPhy::GetPlcpHtSigHeaderDurationMicroSeconds (payloadMode, preamble)) + MicroSeconds (WifiPhy::GetPlcpHtTrainingSymbolDurationMicroSeconds (payloadMode, preamble, txVector));
  double noiseInterferenceW = (*j).GetDelta ();
  //double noiseFloor = GetNoiseFloor();
  double powerW = event->GetRxPowerW ();
  NS_LOG_DEBUG("Preamble RxPower=" << 10*log10(powerW));
  double ampduSize = packet->GetSize();
  uint16_t bw = payloadMode.GetBandwidth()/1000000;
  //ampdu subframe time location
  MpduAggregator::DeaggregatedMpdus packets;
  packets = MpduAggregator::Deaggregate(packet);
  uint16_t numOfSubframe = packets.size();
  double psr[numOfSubframe+1];
  uint16_t k=0;
  Time subframeDuration_us[numOfSubframe+1];
  for(k=0;k<numOfSubframe;k++)
  {
    subframeDuration_us[k+1] = PayloadStart;
    psr[k+1]=1.0;
  }
  //'0' is only for the plcp header
  psr[0]=1.0; 
  subframeDuration_us[0] = PayloadStart;

  j++;

  //set subframe transmission time
  Time ampduTime = (*(--ni->end())).GetTime() - PayloadStart;
  uint16_t subframeIndex = 1;
  for (MpduAggregator::DeaggregatedMpdusCI i = packets.begin();
      i != packets.end(); ++i)
  {
    if (subframeIndex == numOfSubframe)
    {
      subframeDuration_us[numOfSubframe] = (*(--ni->end())).GetTime();
    }
    else
    {
      subframeDuration_us[subframeIndex] = subframeDuration_us[subframeIndex-1]
        + MicroSeconds(ampduTime.GetMicroSeconds() *(*i).first->GetSize()/ampduSize);
    }
    subframeIndex++;
  }

  subframeIndex=0;

  NS_LOG_DEBUG("subframeEnd=" << subframeDuration_us[numOfSubframe] <<
      ", nichangeEnd=" << (*(--ni->end())).GetTime() << 
      ", diff=" << subframeDuration_us[numOfSubframe] - (*(--ni->end())).GetTime() <<
      ", datarate=" << (double)payloadMode.GetDataRate()/1000000);
	NS_LOG_DEBUG("payload duration " << subframeDuration_us[numOfSubframe] -  PayloadStart);
  
  while(ni->end () != j)
  {
  	if (subframeIndex > packets.size())			break;
    Time current = (*j).GetTime ();
    NS_LOG_DEBUG("previous="<< previous << " current=" << current << ", subframeIndex=" << subframeIndex << ", nisize=" << ni->size());

    if(previous >= PayloadStart)
    {
      if(current >= subframeDuration_us[subframeIndex])
			{
				if (MMSE) {
					double snr1 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,0);
					double snr2 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,1);
					psr[subframeIndex] *= CalculateChunkSuccessRate (snr1, snr2,
							current - previous,
							payloadMode, bw);
				} else {

					double instSnr = CalculateDecodingSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
					psr[subframeIndex] *= CalculateChunkSuccessRate (instSnr,
							subframeDuration_us[subframeIndex] - previous, payloadMode, bw);

				}
				sinr[subframeIndex] = CalculateSnr (powerW, noiseInterferenceW, txVector, subframeIndex); 
				previous = subframeDuration_us[subframeIndex];

				if(subframeIndex == packets.size()+0)// +1 -> +0
				{
					noiseInterferenceW += (*j).GetDelta ();
					previous = (*j).GetTime ();
					j++;
					if(ni->end() == j)
					{
						break;
					}
				}
				else
					subframeIndex++;

				if(current <= previous)
				{
					noiseInterferenceW += (*j).GetDelta();					j++;
				}
				continue;
			}
			else
			{
				if (MMSE) {
					double snr1 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,0);
					double snr2 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,1);
					psr[subframeIndex] *= CalculateChunkSuccessRate (snr1, snr2,
							current - previous,
							payloadMode, bw);
				} else {
					double instSnr = CalculateDecodingSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
					//double instSnr = CalculateSnr (powerW, m_lastHeaderI+noiseInterferenceW+noiseFloor, txVector, subframeIndex) + ((m_lastHeaderI+noiseFloor)/(m_lastHeaderI+noiseInterferenceW+2*noiseFloor));
					//double instSnr = CalculateSnr (powerW, m_lastHeaderI+noiseInterferenceW, txVector, subframeIndex) + (m_lastHeaderI/(m_lastHeaderI+noiseInterferenceW+noiseFloor));
					psr[subframeIndex] *= CalculateChunkSuccessRate (instSnr,
							current - previous, payloadMode, bw);
				}
				sinr[subframeIndex] = CalculateSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
			}
		}
		else if (previous >= plcpHeaderStart)
		{
			if (current >= PayloadStart)
			{
				//psr[subframeIndex] *= CalculateChunkSuccessRate (CalculateSnr (powerW, noiseInterferenceW, headerMode),
				//                                              plcpPayloadStart - previous, headerMode, bw);
				sinr[subframeIndex] = CalculateSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
				subframeIndex++; //from now on, subframe psr will be calculated
				if(current >= subframeDuration_us[subframeIndex])
				{
					if (MMSE) {
						double snr1 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,0);
						double snr2 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,1);
						psr[subframeIndex] *= CalculateChunkSuccessRate (snr1, snr2,
								current - previous,
								payloadMode, bw);
					} else {
						double instSnr = CalculateDecodingSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
						//double instSnr = CalculateSnr (powerW, m_lastHeaderI+noiseInterferenceW+noiseFloor, txVector, subframeIndex) + ((m_lastHeaderI+noiseFloor)/(m_lastHeaderI+noiseInterferenceW+2*noiseFloor));
						//double instSnr = CalculateSnr (powerW, m_lastHeaderI+noiseInterferenceW, txVector, subframeIndex) + (m_lastHeaderI/(m_lastHeaderI+noiseInterferenceW+noiseFloor));
						psr[subframeIndex] *= CalculateChunkSuccessRate (instSnr,
								subframeDuration_us[subframeIndex] - PayloadStart, payloadMode, bw);
					}
					sinr[subframeIndex] = CalculateSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
					previous = subframeDuration_us[subframeIndex];
					subframeIndex++;
					if(current <= previous)
					{
						j++;
					}
					continue;
				}
				else
				{
					if (MMSE) {
						double snr1 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,0);
						double snr2 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,1);
						psr[subframeIndex] *= CalculateChunkSuccessRate (snr1, snr2,
								current - previous,
								payloadMode, bw);
					} else {
						double instSnr = CalculateDecodingSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
						//double instSnr = CalculateSnr (powerW, m_lastHeaderI+noiseInterferenceW+noiseFloor, txVector, subframeIndex) + ((m_lastHeaderI+noiseFloor)/(m_lastHeaderI+noiseInterferenceW+2*noiseFloor));
						//double instSnr = CalculateSnr (powerW, m_lastHeaderI+noiseInterferenceW, txVector, subframeIndex) + (m_lastHeaderI/(m_lastHeaderI+noiseInterferenceW+noiseFloor));
						psr[subframeIndex] *= CalculateChunkSuccessRate (instSnr,
								current - PayloadStart, payloadMode, bw);
					}
					sinr[subframeIndex] = CalculateSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
				}
			}
			else
			{
				NS_ASSERT (current >= plcpHeaderStart);
				sinr[subframeIndex] = CalculateSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
			}
		}
		else //this is for initial position
		{
			if (current >= PayloadStart)
			{
				sinr[subframeIndex] = CalculateSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
				subframeIndex++;
    		NS_LOG_DEBUG("previous="<< previous << " current=" << current << ", subframeIndex=" << subframeIndex << ", nisize=" << ni->size());

				if(current >= subframeDuration_us[subframeIndex])
				{
					if (MMSE) {
						double snr1 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,0);
						double snr2 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,1);
						psr[subframeIndex] *= CalculateChunkSuccessRate (snr1, snr2,
								current - previous,
								payloadMode, bw);
					} else {
						double instSnr = CalculateDecodingSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
						psr[subframeIndex] *= CalculateChunkSuccessRate (instSnr,
								subframeDuration_us[subframeIndex] - PayloadStart, payloadMode, bw);
					}
					sinr[subframeIndex] = CalculateSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
					previous = subframeDuration_us[subframeIndex];
					subframeIndex++;
					if(current <= previous)
					{
						j++;
					}
					continue;
				}
				else
				{
					if (MMSE) {
						double snr1 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,0);
						double snr2 = CalculateMMSESnr(powerW, noiseInterferenceW, txVector,1,1);
						psr[subframeIndex] *= CalculateChunkSuccessRate (snr1, snr2,
								current - previous,
								payloadMode, bw);
					} else {
						double instSnr = CalculateDecodingSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
						//double instSnr = CalculateSnr (powerW, m_lastHeaderI+noiseInterferenceW+noiseFloor, txVector, subframeIndex) + ((m_lastHeaderI+noiseFloor)/(m_lastHeaderI+noiseInterferenceW+2*noiseFloor));
						//double instSnr = CalculateSnr (powerW, m_lastHeaderI+noiseInterferenceW, txVector, subframeIndex) + (m_lastHeaderI/(m_lastHeaderI+noiseInterferenceW+noiseFloor));
						psr[subframeIndex] *= CalculateChunkSuccessRate (instSnr,
								current - PayloadStart, payloadMode, bw);
					}
					sinr[subframeIndex] = CalculateSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
				}
			}
			else if (current >= plcpHeaderStart)
			{
				//psr[subframeIndex] *= CalculateChunkSuccessRate (CalculateSnr (powerW, noiseInterferenceW, headerMode),
				//                                              current - plcpHeaderStart, headerMode, bw);
				sinr[subframeIndex] = CalculateSnr (powerW, noiseInterferenceW, txVector, subframeIndex);
			}
		}
		noiseInterferenceW += (*j).GetDelta ();
		previous = (*j).GetTime ();
		j++;
	}
  NS_ASSERT(psr[0] == 1.0);
  for(k=0;k<numOfSubframe+1;k++)
    per[k] = 1 - psr[k];
  return;
}


double
InterferenceHelper::CalculatePlcpPer (WifiMode payloadMode, double snr, WifiPreamble preamble) const
{
	NS_LOG_FUNCTION(this);
  WifiMode headerMode = WifiPhy::GetPlcpHeaderMode (payloadMode, preamble);
  Time plcpHeaderDuration= MicroSeconds (WifiPhy::GetPlcpHeaderDurationMicroSeconds (payloadMode, preamble));
  double per= 1- CalculateChunkSuccessRate (snr, plcpHeaderDuration, headerMode);

  return per;
}

struct InterferenceHelper::SnrPer
InterferenceHelper::CalculatePlcpSnrPer(Ptr<InterferenceHelper::Event> event)
{
	NS_LOG_FUNCTION(this);
  NiChanges ni;
  double noiseInterferenceW = CalculateNoiseInterferenceW (event, &ni);
  double snr = CalculateSnr (event->GetRxPowerW (),
                             noiseInterferenceW,
                             event->GetPayloadMode ());
  /* calculate the SNIR at the start of the packet and accumulate
   * all SNIR changes in the snir vector.
   */
  double per = CalculatePlcpPer (event->GetPayloadMode (), snr , event->GetPreambleType() );

  struct SnrPer snrPer;
  snrPer.snr = snr;
  snrPer.per = per;
  return snrPer;
}
struct InterferenceHelper::SnrPer
InterferenceHelper::CalculateHeaderSnrPer(Ptr<InterferenceHelper::Event> event)
{
	NS_LOG_FUNCTION(this);
  NiChanges ni;
  double peakI;
  double noiseInterferenceW = CalculateNoiseInterferenceW (event, &ni, &peakI);
  double snr = CalculateSnr (event->GetRxPowerW (),
                             noiseInterferenceW,
                             event->GetTxVector ());
  /* calculate the SNIR at the start of the packet and accumulate
   * all SNIR changes in the snir vector.
   */
  m_lastHeaderSignal = event->GetRxPowerW();
  m_lastHeaderSnr = snr; // SINR including channel gain at the moment of preamble start
  m_lastHeaderI = peakI; // strongest interference during preamble 

  WifiTxVector headerTxVector = event->GetTxVector ();
  double per = CalculateHeaderPer (event, &ni );

	if (peakI > 0.0000000001){
		//per = 1;	 //TNET
	}
  struct SnrPer snrPer;
  snrPer.snr = snr;
  snrPer.per = per;
  return snrPer;
}
double
InterferenceHelper::CalculateHeaderPer (Ptr<const InterferenceHelper::Event> event, NiChanges *ni)
{
  double psr = 1.0; /* Packet Success Rate */
  NiChanges::iterator j = ni->begin ();
  Time previous = (*j).GetTime ();
  WifiMode payloadMode = event->GetPayloadMode ();
  WifiTxVector headerTxVector = event->GetTxVector ();
  WifiPreamble preamble = event->GetPreambleType ();
  WifiMode headerMode = WifiPhy::GetPlcpHeaderMode (payloadMode, preamble);
  Time plcpHeaderStart = (*j).GetTime () + MicroSeconds (WifiPhy::GetPlcpPreambleDurationMicroSeconds (payloadMode, preamble)); //packet start time+ preamble
  double noiseInterferenceW = (*j).GetDelta ();
  double powerW = event->GetRxPowerW ();
	Time now = Simulator::Now();
  j++;
  while (ni->end () != j)
    {
      Time current = (*j).GetTime ();
			if (current > now) current=now;
      //Case 1: Both prev and curr point to the payload
      if (previous >= plcpHeaderStart)
        {       
   	    double instSnr = CalculateDecodingSnr (powerW, noiseInterferenceW, headerTxVector, 0);
            psr *= CalculateChunkSuccessRate (instSnr,
                                                current - previous,
                                                headerMode);
        }
      else
        {
          if (current >= plcpHeaderStart)
            {
   	       double instSnr = CalculateDecodingSnr (powerW, noiseInterferenceW, headerTxVector, 0);
               psr *= CalculateChunkSuccessRate (instSnr,
                                                    current - plcpHeaderStart,
                                                    headerMode);
            }
        }
      noiseInterferenceW += (*j).GetDelta ();
      previous = (*j).GetTime ();
			if (previous > now) break;
      j++;
    }

  double per = 1 - psr;
  return per;
}
void
InterferenceHelper::PrepareForMMSE(Ptr<InterferenceHelper::Event> event)
{
  static const double BOLTZMANN = 1.3803e-23;

  double Nt = BOLTZMANN * 290.0 * 20000000; //txVector.GetMode().GetBandwidth ();  
	double noiseFloor = m_noiseFigure * Nt;

	NS_LOG_FUNCTION(this);
  WifiTxVector txVector = event->GetTxVector();
  uint8_t nss = txVector.GetNss();
  NS_ASSERT(nss == 2);
  std::complex<double> **H = new std::complex<double> *[nss];
  std::complex<double> **W = new std::complex<double> *[nss];
  std::complex<double> **K = new std::complex<double> *[nss];
  std::complex<double> **Hh = new std::complex<double> *[nss];
  std::complex<double> **Wh = new std::complex<double> *[nss];
  std::complex<double> **Kh = new std::complex<double> *[nss];

  std::complex<double> **A1 = new std::complex<double> *[nss];
  std::complex<double> **B1 = new std::complex<double> *[nss];

  std::complex<double> **tmp1 = new std::complex<double> *[nss];
  std::complex<double> **tmp2 = new std::complex<double> *[nss];
  std::complex<double> **tmp3 = new std::complex<double> *[nss];

  for (int i=0;i<nss;i++)
  	{
	H[i] = new std::complex<double>[nss];
  	W[i] = new std::complex<double>[nss];
  	K[i] = new std::complex<double>[nss];
	Hh[i] = new std::complex<double>[nss];
  	Wh[i] = new std::complex<double>[nss];
  	Kh[i] = new std::complex<double>[nss];
	A1[i] = new std::complex<double>[nss];
  	B1[i] = new std::complex<double>[nss];
  	tmp1[i] = new std::complex<double>[nss];
  	tmp2[i] = new std::complex<double>[nss];
 	tmp3[i] = new std::complex<double>[nss];
  	}

  for (int i=0;i<nss;i++)
  	for (int j=0;j<nss;j++)
	{	W[i][j] = RTx[i][j]; //mmse = RTx
	}

  txVector.GetChannelMatrix(H);

  //bug report : input channel variance 1
  for (int i=0;i<nss;i++)
  	for (int j=0;j<nss;j++)
	{	H[i][j] /= std::sqrt(2);
	}

  MtxMultiplication(H, W, nss, K); //temp = ch*RTx
  for (int i=0;i<nss;i++)
  	for (int j=0;j<nss;j++)
	{ W[i][j] = RRx[i][j]; //mmse = RRx
	}

  if (m_antennaCorrelation)
      {MtxMultiplication(W, K, nss, H); }//H = RRx*H*RTx: channel which reflect antenna correlation
  	
  for (int i=0;i<nss;i++)
  	for (int j=0;j<nss;j++)
	{	K[i][j] = H[i][j];}

  
  Hermitian(K, nss); //temp = hermitian(H)
  MtxMultiplication(K, H, nss, W); //W = hermitian(H)*H
  
  for(int i=0;i<nss;i++)
      W[i][i].real() += (noiseFloor+m_lastHeaderI)/m_lastHeaderSignal; //1/m_lastHeaderSnr;//m_lastHeaderI/signal;//noise*nss /signal; // W = hermitian(H)*H + N0I
  Inverse(W, nss, K); //K = inverse(hermitian(H)*H + N0I)
  Hermitian(H, nss); //H = hermitian(H)
  MtxMultiplication(K, H, nss, W); //W = MMSE weight matrix
  Hermitian(H, nss); //H = H

  for (int i=0;i<nss;i++){
  	for (int j=0;j<nss;j++)
	{	
		Hh[i][j] = H[i][j];
		Kh[i][j] = K[i][j];
		Wh[i][j] = W[i][j];
	}
  }
  Hermitian(Hh, nss);
  Hermitian(Kh, nss);
  Hermitian(Wh, nss);

  MtxMultiplication(K, Hh, nss, tmp1); //tmp1 = K*Hh
  MtxMultiplication(tmp1, H, nss, tmp2); //tmp2 = K*Hh*H
  MtxMultiplication(tmp2, Kh, nss, A1); //A1 = K*Hh*H*Kh
  std::complex<double> A_11 = MtxTrace(A1, nss)*A1[0][0];
  std::complex<double> A_22 = MtxTrace(A1, nss)*A1[1][1];
  MtxMultiplication(H, A1, nss, tmp1); //tmp1 = H*A1
  MtxMultiplication(tmp1, Hh, nss, tmp2); //tmp2 = H*A1*Hh
  std::complex<double> tmpA = MtxTrace(tmp2, nss); //tmpA = trace(H*A1*Hh)
  MtxMultiplication(H, K, nss, tmp1); //tmp1 = H*K
  MtxMultiplication(tmp1, Hh, nss, tmp2); //tmp2 = H*K*Hh
  tmpA -= MtxTrace(tmp2, nss); //tmpA = trace(H*A1*Hh) - trace(H*K*Hh)
  MtxMultiplication(H, Kh, nss, tmp1); //tmp1 = H*Kh
  MtxMultiplication(tmp1, Hh, nss, tmp2); //tmp2 = H*Kh*Hh
  tmpA -= MtxTrace(tmp2, nss); //tmpA = trace(H*A1*Hh) - trace(H*K*Hh) - trace(H*Kh*Hh)
  tmpA.real() += static_cast<double>(nss); //2.0;
  MtxMultiplication(K, Kh, nss, tmp3); //tmp3 = K*Kh
  A_11 += tmpA*tmp3[0][0];
  A_22 += tmpA*tmp3[1][1];
  A[0] = A_11.real();
  A[1] = A_22.real();

  MtxMultiplication(K, Hh, nss, tmp1); //tmp1 = K*Hh
  MtxMultiplication(tmp1, H, nss, tmp2); //tmp2 = K*Hh*H
  MtxMultiplication(tmp2, Hh, nss, tmp1); //tmp1 = K*Hh*H*Hh
  MtxMultiplication(tmp1, H, nss, tmp2); //tmp2 = K*Hh*H*Hh*H
  MtxMultiplication(tmp2, Kh, nss, B1); //B1 = K*Hh*H*Hh*H*Kh
  std::complex<double> B_11 = MtxTrace(B1, nss)*A1[0][0];
  std::complex<double> B_22 = MtxTrace(B1, nss)*A1[1][1];
  MtxMultiplication(H, B1, nss, tmp1); //tmp1 = H*B1
  MtxMultiplication(tmp1, Hh, nss, tmp2); //tmp2 = H*B1*Hh
  std::complex<double> tmpB = MtxTrace(tmp2, nss); //tmpB = trace(H*B1*Hh)
  MtxMultiplication(H, K, nss, tmp1); //tmp1 = H*K
  MtxMultiplication(tmp1, Hh, nss, tmp2); //tmp2 = H*K*Hh
  MtxMultiplication(tmp2, H, nss, tmp1); //tmp1 = H*K*Hh*H
  MtxMultiplication(tmp1, Hh, nss, tmp2); //tmp2 = H*K*Hh*H*Hh
  tmpB -= MtxTrace(tmp2, nss); //tmpB = trace(H*B1*Hh) - trace(H*K*Hh*H*Hh)
  MtxMultiplication(H, Hh, nss, tmp1); //tmp1 = H*Hh
  MtxMultiplication(tmp1, H, nss, tmp2); //tmp2 = H*Hh*H
  MtxMultiplication(tmp2, Kh, nss, tmp1); //tmp1 = H*Hh*H*Kh
  MtxMultiplication(tmp1, Hh, nss, tmp2); //tmp2 = H*Hh*H*Kh*Hh
  tmpB -= MtxTrace(tmp2, nss);
  MtxMultiplication(H, Hh, nss, tmp1); //tmp1 = H*Hh
  tmpB += MtxTrace(tmp1, nss);
  B_11 += tmpB*tmp3[0][0];
  B_22 += tmpB*tmp3[1][1];
  B[0] = B_11.real();
  B[1] = B_22.real();
  
  MtxMultiplication(W, Wh, nss, tmp1); //tmp1 = W*Wh
  MtxMultiplication(W, H, nss, tmp2); //tmp2 = W*H
  for (int i=0;i<nss;i++){
  	for (int j=0;j<nss;j++)
	{	
		WW[i][j] = std::abs(tmp1[i][j]);
		WH[i][j] = std::norm(tmp2[i][j]);
	}
  }

  for(int i=0; i<nss;i++)
  {
  delete [] H[i];
  //delete [] ch2[i];
  delete [] W[i];
  delete [] K[i];
  delete [] Hh[i];
  delete [] Wh[i];
  delete [] Kh[i];
  delete [] A1[i];
  delete [] B1[i];
  delete [] tmp1[i];
  delete [] tmp2[i];
  delete [] tmp3[i];
  }
  delete [] H;
  //delete [] ch2;
  delete [] W;
  delete [] K;
  delete [] Hh;
  delete [] Wh;
  delete [] Kh;
  delete [] A1;
  delete [] B1;
  delete [] tmp1;
  delete [] tmp2;
  delete [] tmp3;
}


void
InterferenceHelper::EraseEvents (void)
{
  m_niChanges.clear ();
  m_rxing = false;
  m_firstPower = 0.0;
}
InterferenceHelper::NiChanges::iterator
InterferenceHelper::GetPosition (Time moment)
{
  return std::upper_bound (m_niChanges.begin (), m_niChanges.end (), NiChange (moment, 0));

}
void
InterferenceHelper::AddNiChangeEvent (NiChange change)
{
  m_niChanges.insert (GetPosition (change.GetTime ()), change);
}
void
InterferenceHelper::NotifyRxStart ()
{
  m_rxing = true;
}
void
InterferenceHelper::NotifyRxEnd ()
{
  m_rxing = false;
}

//11ac: mutiple_stream_tx_per 
std::complex<double> 
InterferenceHelper::Determinant (std::complex<double> **mtx, int size)
 {
   
   std::complex<double> det = std::complex<double>(0,0);
   

   if (size< 1) { /* Error */   }
   else if (size== 1) 
   { /* Shouldn't get used */
   	det = mtx[0][0];
    }
   else if (size == 2) 
   {
      det = mtx[0][0] * mtx[1][1] - mtx[1][0] * mtx[0][1];
   } 
   else 
   {
   
      int i,j,j1,j2;
      std::complex<double> **m = new std::complex<double> *[size];
      for (int i=0;i<size;i++)
     {
  	 m[i] = new std::complex<double>[size];
     }
        for (j1=0;j1<size;j1++) 
      {
         for (i=1;i<size;i++) 
	  {
            j2 = 0;
            for (j=0;j<size;j++) 
	     {
               if (j == j1)
                  continue;
               m[i-1][j2] = mtx[i][j];
               j2++;
            }
         }
         det += std::pow(-1.0,j1+2.0) * mtx[0][j1] * Determinant(m,size-1);
      }
      
      for(int i=0; i<size;i++)
	{
	  delete [] m[i];
	}
      delete [] m;

   }
   return(det);
 }
void 
InterferenceHelper::Inverse (std::complex<double> **mtx, int size, std::complex<double> **cmtx)
{
   int i,j,ii,jj,i1,j1;
   std::complex<double> det;
   std::complex<double> **c = new std::complex<double> *[size];
   for (int i=0;i<size;i++)
   {
  	 c[i] = new std::complex<double>[size];
   }

   for (j=0;j<size;j++) {
      for (i=0;i<size;i++) {

         /* Form the adjoint a_ij */
         i1 = 0;
         for (ii=0;ii<size;ii++) {
            if (ii == i)
               continue;
            j1 = 0;
            for (jj=0;jj<size;jj++) {
               if (jj == j)
                  continue;
               c[i1][j1] = mtx[ii][jj];
               j1++;
            }
            i1++;
         }

         /* Calculate the determinate */
         det = Determinant(c,size-1);

         /* Fill in the elements of the cofactor */
         cmtx[i][j] = std::pow(-1.0,i+j+2.0) * det;
      }
   }
   for(int i=0; i<size;i++)
   {
      delete [] c[i];
   }
   delete [] c;
   Transpose(cmtx,size);
   std::complex<double> determinant = Determinant(mtx,size);
   for(int i=0;i<size;i++)
   	for(int j=0; j<size; j++)
		cmtx[i][j] /=determinant;
	
}
void 
InterferenceHelper::Transpose (std::complex<double> **mtx, int size)
{
   int i,j;
   std::complex<double> tmp;

   for (i=1;i<size;i++) {
      for (j=0;j<i;j++) {
         tmp = mtx[i][j];
         mtx[i][j] = mtx[j][i];
         mtx[j][i] = tmp;
      }
   }
}
void 
InterferenceHelper::Hermitian (std::complex<double> **mtx, int size)
{
   Transpose(mtx,size);
   for (int i=0;i<size;i++) {
      for (int j=0;j<size;j++) {
         mtx[i][j] = std::conj(mtx[i][j]);
      }
   }
}
std::complex<double>
InterferenceHelper::MtxTrace (std::complex<double> **mtx, int size)
{
   std::complex<double> output = std::complex<double>(0,0);
   for (int i=0;i<size;i++) {
	output += mtx[i][i];
   }
   return output;
}
void 
InterferenceHelper::MtxMultiplication (std::complex<double> **mtx1, std::complex<double> **mtx2, int size, std::complex<double> **cmtx)
{
  for (int i=0;i<size;i++)
  {
  for (int j=0;j<size;j++)
  	{
		cmtx[i][j]=0;
		for (int k=0;k<size;k++)
  		{
           	    cmtx[i][j] += mtx1[i][k]*mtx2[k][j]; 
  		}
  	}
  }  		
}
std::complex<double>
InterferenceHelper::VectorMultiplication (std::complex<double> *vt1, std::complex<double> *vt2, int size)
{
  std::complex<double> innerproduct = std::complex<double>(0,0);
  for (int i=0;i<size;i++)
  {
      innerproduct += vt1[i]*vt2[i];
  }		
  return innerproduct;
}

double
InterferenceHelper::WToDbm(double powerW){
	return 10.0*std::log10(powerW*1000.0);
}


//TNET
void
InterferenceHelper::RemoveEvent( Ptr<InterferenceHelper::Event> event)
{

	for (NiChanges::const_iterator i = m_niChanges.begin () ; i != m_niChanges.end(); i++){
		if ( event->GetStartTime() <= i->GetTime() ){
			std::cout << "A" <<std::endl;
		}
		if ( event->GetEndTime() == i->GetTime() ){
			std::cout<< i->GetDelta() << " " <<WToDbm(-i->GetDelta()) <<std::endl;		
			break;
		}
	}
}

double
InterferenceHelper::GetFirstPower (){
	return WToDbm(m_firstPower);
}

	
} // namespace ns3
