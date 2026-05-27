/*  
 *	 MLD
 *	 AP - STR, STA: STR/non-STR/EMLXR 
 *	 Traffic: UL
*/

#include "ns3/core-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/network-module.h"
#include "ns3/applications-module.h"
#include "ns3/wifi-module.h"
#include "ns3/wifi-mode.h"
#include "ns3/mobility-module.h"
#include "ns3/csma-module.h"
#include "ns3/internet-module.h"
#include <ostream>
#include "stdio.h"
#include <iostream>
#include <fstream>
#include <vector>
#include <cstdlib>
#include <string>
#include <sstream>
#include <vector>
#include <iomanip>

using namespace ns3;


std::string 
IEEE80211acMode (int index, int bw)
{
	switch(index){
	case 0:
		if(bw==40)
			return "11acMcs0BW40MHz";
		else
			return "11acMcs0BW20MHz";
	case 1:
		if(bw==40)
			return "11acMcs1BW40MHz";
		else
			return "11acMcs1BW20MHz";
	case 2:
		if(bw==40)
			return "11acMcs2BW40MHz";
		else
			return "11acMcs2BW20MHz";
	case 3:
		if(bw==40)
			return "11acMcs3BW40MHz";
		else
			return "11acMcs3BW20MHz";
	case 4:
		if(bw==40)
			return "11acMcs4BW40MHz";
		else
			return "11acMcs4BW20MHz";
	case 5:
		if(bw==40)
			return "11acMcs5BW40MHz";
		else
			return "11acMcs5BW20MHz";
	case 6:
		if(bw==40)
			return "11acMcs6BW40MHz";
		else
			return "11acMcs6BW20MHz";
	case 7:
		if(bw==40)
			return "11acMcs7BW40MHz";
		else
			return "11acMcs7BW20MHz";
	case 8:
		if(bw==40)
			return "11acMcs8BW40MHz";
		else
			return "11acMcs8BW20MHz";
	case 9:
		if(bw==40)
			return "11acMcs9BW40MHz";
		else
			return "11acMcs9BW20MHz";
	default:
		return "11acMcs0BW20MHz";
	}
}
std::string 
	IEEE80211nAckMode (int index )
{
	switch(index){
	case 0:
	default:
		return "OfdmRate6Mbps";
	case 1:
	case 2:
		return "OfdmRate12Mbps";
	case 3:
	case 4:
	case 5:
	case 6:
	case 7:
	case 8:
	case 9:
		return "OfdmRate24Mbps";

	}
}

std::string
toString(int i){
	std::string ret;
	int j = 0;
	int k = i;
	while (true){
		k = k/10;
		if (k==0){
			break;
		}
		j++;
	}
	while (i != 0){
		int temp = i % 10;
		i = i /10;
		char temp2 = '0'+temp;
		ret = temp2+ret;	
		j--;
	}	
	return ret;
}

Vector
GetHexagonalPosition (double r)
{
	Ptr<UniformRandomVariable> rand = CreateObject<UniformRandomVariable> ();
	const double PI = 3.14159265358979323846;
	double x = rand->GetValue(0, r/2.0);
	double y = rand->GetValue(0, r/2.0*std::sqrt(3));
	if (y > x*std::sqrt(3)) {
		x = x + r/2.0;
		y = r/2.0*std::sqrt(3) - y;  
	}
	int i = rand->GetValue(0, 6); 
	double theta = PI/3.0*static_cast<double>(i);

	return Vector (x*std::cos(theta) - y*std::sin(theta), x*std::sin(theta) + y*std::cos(theta), 0.0);
}
Vector
GetHexagonalPositionFix (double r)
{
	Ptr<UniformRandomVariable> rand = CreateObject<UniformRandomVariable> ();
	const double PI = 3.14159265358979323846;
	double x = r/2.0;//rand->GetValue(0, r/2.0);
	double y = r/2.0*std::sqrt(3);//rand->GetValue(0, r/2.0*std::sqrt(3));

	int i = rand->GetValue(0, 6000); 
	double theta = PI/3.0*static_cast<double>(i)/1000.0;

	return Vector (x*std::cos(theta) - y*std::sin(theta), x*std::sin(theta) + y*std::cos(theta), 0.0);
}

int main (int argc, char *argv[])
{
	int nsta_mld = 2;
	int nsta_sld1 = 4;
	int nsta_sld2 = 4;
	uint32_t pktSize = 1460;
	uint32_t thre = 2000000;
	double dist = 0;

	double spacing=0;
	int nss =2;
	double dopplerVel= 0.0247222222;
	bool pcap =0;
  	int mcs = 7;
	int bandwidth = 20;
	bool ampdu = 1;
	int iter = 21422;// 5;
	int sim_time= 5;
	int ra = 3; // 2 : 3 // minstrel : fixed

	bool eeta = false;
	double wei=0;
	int Approxi =0;
	double max_len=5.484*10;
	int nBss = 1;
	int rxType=3;
	double msdTimer = 5484;

	bool randomPos = 1;//true;
	bool mslTx = true;

	bool emlsrLike = false;

	double emlsrDelay = 0;
	bool emlsrPropStart = false;
	bool emlsrPropEnd = false;

	bool nonStr = true;
	
	double addReward = 0;

	bool oppTx = false;
	bool mlTx = false;


	CommandLine cmd;
	cmd.AddValue ("pktSize", "Size of UDP packet", pktSize);
	cmd.AddValue ("thre", "RTC/CTS threshold", thre);

	cmd.AddValue ("Dist", "Distance btw AP and STA", dist);

	cmd.AddValue ("spac", "Distance btw BSS", spacing);
	cmd.AddValue ("Nss", "number of spatial streams", nss);
	cmd.AddValue ("Mcs", "Mcs index for tx", mcs);
	cmd.AddValue ("Dvel", "Doppler velocity", dopplerVel);
	cmd.AddValue ("Pcap", "Pcap", pcap);
	
	cmd.AddValue ("NstaMLD", "number of MLD stations", nsta_mld);
	cmd.AddValue ("NstaSLD1", "number of SLD stations at link 1", nsta_sld1);
	cmd.AddValue ("NstaSLD2", "number of SLD stations at link 2", nsta_sld2);
	cmd.AddValue ("Ampdu", "Enable Ampdu", ampdu);
	cmd.AddValue ("Iter", "iteration number", iter);
	cmd.AddValue ("SimTime", "Simulation Time", sim_time);
	cmd.AddValue ("Ra", "Rate control", ra);


	cmd.AddValue ("ETA", "Enhanced end time alignment", eeta);

	cmd.AddValue ("We", "Weighted sum for Scheme", wei);
	cmd.AddValue ("App", "Appriximation: 0 floor, 1:round, 2: ceil, 3: expectation ", Approxi );

	cmd.AddValue ("Len", "AMPDU length (time) x 10 ", max_len);
	cmd.AddValue ("nBss", "number of BSS", nBss);
	cmd.AddValue ("rxType", "Rx drop type (Early terminate)", rxType);

	cmd.AddValue ("msd", "Msd timer value (us)", msdTimer);
	cmd.AddValue ("mslTx", "Transmit when medium sync. loss", mslTx);

	cmd.AddValue ("emlxr", "Enable EMLSR like operation", emlsrLike);

	cmd.AddValue ("emlxrDelay", "Enable EMLSR RTS like operation", emlsrDelay);
	cmd.AddValue ("RBS", "Enable EMLSR proposed scheme (use CTS-to-self)", emlsrPropStart);
	cmd.AddValue ("SAT", "Enable EMLSR proposed scheme (delay transition until link becomes busy)", emlsrPropEnd);
	cmd.AddValue ("randomPos", "1->random 2->distance fix & random theta", randomPos);
	cmd.AddValue ("AddReward", "CW reward (0~)", addReward);

	cmd.AddValue ("nonStr", "1 or 0 (non-STR or STR) ", nonStr);
	cmd.AddValue ("oTx", "1 or 0 (opportunistic ML-TX) ", oppTx);
	cmd.AddValue ("sync", "1 or 0 (scnchronous mode NSTR) ", mlTx);
	cmd.Parse (argc,argv);

	NS_ASSERT(nBss==1);


	int nsta_sld = nsta_sld1 + nsta_sld2;
	int nsta= nsta_mld +nsta_sld;

	max_len = max_len/10;

	SeedManager::SetRun(iter);
 
	Time EndSimulationTime = Seconds( 5+sim_time );

	NodeContainer wifiApNode;
	wifiApNode.Create (nBss);
	
	NodeContainer wifiStaNodesLink1[nBss];
	NodeContainer wifiStaNodesLink2[nBss];
	NodeContainer wifiStaNodesLink3[nBss];

	NodeContainer wifiStaNodes[nBss];

	for (int i = 0 ; i < nBss ; i ++){
		wifiStaNodesLink1[i].Create (nsta_mld);
		wifiStaNodesLink2[i].Create (nsta_sld1);
		wifiStaNodesLink3[i].Create (nsta_sld2);

		wifiStaNodes[i].Add(wifiStaNodesLink1[i]);
		wifiStaNodes[i].Add(wifiStaNodesLink2[i]);
		wifiStaNodes[i].Add(wifiStaNodesLink3[i]);
	}


	double dopplerFreq = dopplerVel * 50 / 3;
	YansWifiChannelHelper channel;
	channel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel"); 
	channel.AddPropagationLoss("ns3::JakesPropagationLossModel");
	Config::SetDefault ("ns3::JakesProcess::DopplerFrequencyHz", DoubleValue(dopplerFreq));

	channel.AddPropagationLoss("ns3::TgaxPropagationLossModel");
	
	Config::SetDefault ("ns3::YansWifiPhy::RxDropType", UintegerValue(rxType));
	Config::SetDefault ("ns3::YansWifiPhy::OppTx", BooleanValue(oppTx));
	Config::SetDefault ("ns3::YansWifiPhy::AlwaysMLTx", BooleanValue(mlTx));

	YansWifiPhyHelper phy = YansWifiPhyHelper::Default ();
	phy.SetPcapDataLinkType (YansWifiPhyHelper::DLT_IEEE802_11_RADIO);
	phy.SetErrorRateModel ("ns3::YansErrorRateModel");
	phy.SetChannel (channel.Create ());

	YansWifiPhyHelper phy2 = YansWifiPhyHelper::Default ();
	phy2.SetPcapDataLinkType (YansWifiPhyHelper::DLT_IEEE802_11_RADIO);
	phy2.SetErrorRateModel ("ns3::YansErrorRateModel");
	phy2.SetChannel (channel.Create());

  	Config::SetDefault ("ns3::YansWifiPhy::ChannelWidth", UintegerValue(bandwidth));
  	Config::SetDefault ("ns3::YansWifiPhy::ChannelNumber", UintegerValue(40));

	Config::SetDefault ("ns3::YansWifiPhy::MediumSyncLossTx", BooleanValue(mslTx));





	phy.Set("ChannelNumber", UintegerValue(153));
	phy2.Set("ChannelNumber", UintegerValue(40));

	VhtWifiMacHelper mac = VhtWifiMacHelper::Default ();


	Ssid ssid[1];
	ssid[0] = Ssid("ssid0");


	NetDeviceContainer apDevices;// = wifi.Install (phy, phy2, mac, wifiApNode);

	NetDeviceContainer staDevices;// 

	WifiHelper wifi = WifiHelper::Default ();

	wifi.SetStandard (WIFI_PHY_STANDARD_80211ac);
	// MLD
	uint8_t num_link = 2;
	wifi.SetMLD (num_link);
	//
	std::string dataMode (IEEE80211acMode(mcs, bandwidth));
	std::string basicMode (IEEE80211nAckMode(mcs));

	for (int i = 0 ; i < num_link; i++){
		wifi.SetMLDindx(i);
		if(ra==1)
		{
			wifi.SetRemoteStationManager ("ns3::GenieWifiManager", "RtsCtsThreshold", UintegerValue (thre), "MaxSlrc", UintegerValue(7) );
		}
		else if(ra==2)
		{
			wifi.SetRemoteStationManager ("ns3::MinstrelWifiManager", "RtsCtsThreshold", UintegerValue (thre), "MaxSlrc", UintegerValue(7) );
		}
		else
		{
			wifi.SetRemoteStationManager ("ns3::ConstantRateWifiManager", "DataMode", StringValue (dataMode), "ControlMode", StringValue (basicMode),"MaxSlrc",UintegerValue(7),"RtsCtsThreshold", UintegerValue (thre));
		}
	}
	phy.Set("Transmitters", UintegerValue(nss));
  	phy.Set("Receivers", UintegerValue(nss));

	phy2.Set("Transmitters", UintegerValue(nss));
	phy2.Set("Receivers", UintegerValue(nss));

	phy.Set("LinkIndex", UintegerValue(0));
	phy2.Set("LinkIndex", UintegerValue(1));

	if (ampdu){
		mac.SetMpduAggregatorForAc (AC_BE, "ns3::MpduStandardAggregator", "MaxAmpduSize", UintegerValue (1048575));
		mac.SetImplicitBlockAckRequestForAc (AC_BE,true);
		mac.SetBlockAckThresholdForAc (AC_BE, 1);
		mac.SetMaxPpduTime (AC_BE, Seconds (max_len/1000));
	}
	

	for ( int i = 0 ; i < nBss; i++){
		if (emlsrLike){
			phy.Set("Transmitters", UintegerValue(2));
			phy.Set("Receivers", UintegerValue(2));

			phy2.Set("Transmitters", UintegerValue(2));
			phy2.Set("Receivers", UintegerValue(2));

		}else{
			phy.Set("Transmitters", UintegerValue(nss));
			phy.Set("Receivers", UintegerValue(nss));

			phy2.Set("Transmitters", UintegerValue(nss));
			phy2.Set("Receivers", UintegerValue(nss));
		}

		mac.SetType ("ns3::MultiLinkApWifiMac",
				"Ssid", SsidValue (ssid[i]), "BssColor", UintegerValue(i+1),
				"Weight", DoubleValue(wei),
				"Approxi", UintegerValue(Approxi),
				"AdditionalCwReward", UintegerValue(addReward),
				"EnableBeaconJitter", BooleanValue(true));

		apDevices.Add (wifi.Install (phy, phy2, mac, wifiApNode.Get(i)));

		if (emlsrLike){
			phy.Set("Transmitters", UintegerValue(2));
			phy.Set("Receivers", UintegerValue(2));

			phy2.Set("Transmitters", UintegerValue(2));
			phy2.Set("Receivers", UintegerValue(2));
		}else{
			phy.Set("Transmitters", UintegerValue(1));
			phy.Set("Receivers", UintegerValue(1));

			phy2.Set("Transmitters", UintegerValue(1));
			phy2.Set("Receivers", UintegerValue(1));
		}
		

		mac.SetType ("ns3::MultiLinkStaWifiMac",
				"Ssid", SsidValue (ssid[i]),
				"ActiveProbing", BooleanValue (false),
				"non-STR", BooleanValue(nonStr),
				"MsdTimer", DoubleValue(msdTimer),
				"EnhancedEndTimeAlignment", BooleanValue(eeta),
				"Emlsr", BooleanValue(emlsrLike),

				"EmlsrSwitchingDelay", DoubleValue (emlsrDelay),
				"EmlsrPropStart", BooleanValue(emlsrPropStart),
				"EmlsrPropEnd", BooleanValue(emlsrPropEnd)
				);

		NetDeviceContainer staDevices1 = wifi.Install (phy,phy2, mac, wifiStaNodesLink1[i]);

		phy.Set("Transmitters", UintegerValue(nss));
		phy.Set("Receivers", UintegerValue(nss));

		phy2.Set("Transmitters", UintegerValue(nss));
		phy2.Set("Receivers", UintegerValue(nss));


		mac.SetType ("ns3::StaWifiMac",
				"Ssid", SsidValue (ssid[i]),
				"ActiveProbing", BooleanValue (false));
		NetDeviceContainer staDevices2 = wifi.Install (phy, mac, wifiStaNodesLink2[i]);
		NetDeviceContainer staDevices3 = wifi.Install (phy2, mac, wifiStaNodesLink3[i]);
		NetDeviceContainer staDevicesSLD (staDevices2, staDevices3);
		staDevices.Add (staDevices1);
		staDevices.Add (staDevicesSLD);
	}
	
	MobilityHelper Stamobility;
	MobilityHelper Apmobility;
	Stamobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");

	Ptr<UniformRandomVariable> rand = CreateObject<UniformRandomVariable>();
	Ptr<ListPositionAllocator> positionAllocSta[nBss][nsta] ;
	Ptr<ListPositionAllocator> positionAlloc [nBss];

	const double PI = 3.14159265358979323846;;

	Apmobility.SetMobilityModel ("ns3::ConstantPositionMobilityModel");
	positionAlloc[0] = CreateObject<ListPositionAllocator> ();
	positionAlloc[0]->Add(Vector(0.0, 0.0, 0.0));
	Apmobility.SetPositionAllocator (positionAlloc[0]);
	Apmobility.Install (wifiApNode.Get(0));

	for (int k = 0 ; k <nsta; k++){
		Vector p_sta ;
		if (randomPos){
		 p_sta = GetHexagonalPosition(dist);
		}else{
		 p_sta = GetHexagonalPositionFix(dist);

		}
		
		positionAllocSta[0][k] = CreateObject<ListPositionAllocator> ();
		positionAllocSta[0][k] -> Add(p_sta);
		Stamobility.SetPositionAllocator (positionAllocSta[0][k]);
		Stamobility.Install (wifiStaNodes[0].Get(k));
	}
	int firstround = std::min((int)(nBss-1), 6);

	for (int i = 0; i < firstround; i++){
		Vector p_ap = Vector (spacing *std::cos(i*PI/3), spacing*std::sin(i*PI/3), 0.0);
		positionAlloc[i+1] = CreateObject<ListPositionAllocator> ();
		positionAlloc[i+1]->Add (p_ap);
		Apmobility.SetPositionAllocator (positionAlloc[i+1]);
		Apmobility.Install (wifiApNode.Get(i+1));
	
		for (int k=0;k<nsta;k++){
			positionAllocSta[i+1][k] = CreateObject<ListPositionAllocator> ();

			Vector p_sta;
			if (randomPos){

				p_sta = GetHexagonalPosition(dist);
			}else{
				p_sta = Vector(dist,0,0);
			}
			p_sta.x += p_ap.x;
			p_sta.y += p_ap.y;
			positionAllocSta[i+1][k]->Add (p_sta);
			Stamobility.SetPositionAllocator (positionAllocSta[i+1][k]);
			Stamobility.Install (wifiStaNodes[i+1].Get(k));
		}

	}

	
	InternetStackHelper stack;
	stack.Install (wifiApNode);
	for (int i = 0 ; i < nBss ; i++){
		stack.Install (wifiStaNodes[i]);
	}

	Ipv4AddressHelper address;
	address.SetBase ("10.1.1.0", "255.255.255.0");
	Ipv4InterfaceContainer wifiApInterfaces;// = address.Assign (apDevices);
	Ipv4InterfaceContainer wifiStaInterfaces;// = address.Assign (staDevices);

	for (int bss = 0 ; bss < nBss ; bss ++){
		wifiApInterfaces.Add(address.Assign(apDevices.Get(bss)));
		for (int j = 0 ; j < nsta ; j++){
			wifiStaInterfaces.Add(address.Assign(staDevices.Get(bss*nsta + j)));
		}
		address.NewNetwork();
	}
	

	
	uint16_t port = 8080;


	ApplicationContainer app, sinkapp;
	ApplicationContainer dl_app, dl_sinkapp;
	ApplicationContainer pingApps;

	UdpEchoClientHelper pingHelper(Ipv4Address(), 9);


	UniformVariable x(0,1);

	std::string appTraffic = "onoff";

	for ( int i = 0 ; i < nBss ; i ++) {
		pingHelper.SetAttribute("MaxPackets", UintegerValue(1));
		pingHelper.SetAttribute("Interval", TimeValue(Seconds(0.1)));
		pingHelper.SetAttribute("PacketSize", UintegerValue(10));
		pingHelper.SetAttribute("RemoteAddress", AddressValue(wifiApInterfaces.GetAddress(i)));
		pingHelper.SetAttribute("StartTime", TimeValue(Seconds(0.3 * x.GetValue())));

		InetSocketAddress destAddr ( wifiApInterfaces.GetAddress(i), port);

		OnOffHelper onoff ("ns3::UdpSocketFactory", Address (InetSocketAddress (destAddr)));


		Config::SetDefault("ns3::UdpSocket::RcvBufSize", UintegerValue(64000));
		if (appTraffic=="onoff"){
			onoff.SetAttribute ("OnTime",StringValue ("ns3::ConstantRandomVariable[Constant=1]") );
			onoff.SetAttribute ("OffTime",StringValue ("ns3::ConstantRandomVariable[Constant=0]") );
			onoff.SetAttribute ("DataRate", StringValue ("200Mbps"));
		}else{
			NS_ASSERT(false);
		}
		onoff.SetAttribute("MaxBytes", UintegerValue(0));
		onoff.SetAttribute ("PacketSize", UintegerValue(pktSize));
		onoff.SetAttribute("Remote", AddressValue(InetSocketAddress(wifiApInterfaces.GetAddress(i), port)));


		PacketSinkHelper udpsink ("ns3::UdpSocketFactory", Address (InetSocketAddress (Ipv4Address::GetAny (), port)));
		udpsink.SetAttribute("StartMeasureTime", TimeValue(Seconds(5.0)));

		sinkapp.Add(udpsink.Install(wifiApNode.Get(i)));



		onoff.SetAttribute ("DataRate", StringValue ("200Mbps")); // Set MLD Application data rate
		for (int k = 0 ; k < nsta_mld ; k ++){
			if ( appTraffic == "onoff")
				app.Add (onoff.Install(wifiStaNodes[i].Get(k)));
			pingApps.Add(pingHelper.Install(wifiStaNodes[i].Get(k)));
		}
		onoff.SetAttribute ("DataRate", StringValue ("200Mbps")); // Set SLD link1 Application data rate
		for (int k = nsta_mld ; k < nsta_mld+nsta_sld1 ; k ++){
			if ( appTraffic == "onoff")
				app.Add (onoff.Install(wifiStaNodes[i].Get(k)));
			pingApps.Add(pingHelper.Install(wifiStaNodes[i].Get(k)));
		}
		onoff.SetAttribute ("DataRate", StringValue ("200Mbps")); // Set SLD link2 Application data rate
		for (int k=nsta_mld+nsta_sld1 ; k<nsta ; k++){
			if ( appTraffic == "onoff")
				app.Add (onoff.Install(wifiStaNodes[i].Get(k)));
			pingApps.Add(pingHelper.Install(wifiStaNodes[i].Get(k)));
		}

	}
	Time txstart[nBss*nsta*2];


	for (uint32_t i=0; i < pingApps.GetN(); i++){
		pingApps.Get(i)->SetStartTime(Time(Seconds(UniformVariable(1,3).GetValue())));
	}
	for (uint32_t i=0; i < app.GetN(); i++)
	{	

		txstart[i] = Time(Seconds(4));
		app.Get(i)->SetStartTime(txstart[i]);
	}
	for (int i = app.GetN() ; i < nsta*2 ; i++){
		txstart[i] = Time(Seconds(4));
	}
	
	pingApps.Stop(Seconds(4));
	app.Stop(EndSimulationTime);
	
		

	sinkapp.Start (Seconds (1.0));
  sinkapp.Stop(EndSimulationTime);
	
	if(pcap==true)
	{
			std::ostringstream oss2;
			oss2 << "pcap/multicelludp-cell"<< 0;
			phy.EnablePcap (oss2.str(), apDevices.Get(0), false);
			phy2.EnablePcap (oss2.str(), apDevices.Get(0), false);
		
	}

	
	Simulator::Stop (EndSimulationTime);

	Simulator::Run ();


	NS_LOG_UNCOND("Num. MLD: "<< nsta_mld);
	NS_LOG_UNCOND("Link1 SLD: "<< nsta_sld1);
	NS_LOG_UNCOND("Link2 SLD: "<<nsta_sld2);


	for (int bss = 0 ; bss < nBss ; bss++){
		for (int i = 0 ; i < nsta_mld ; i++){
			for (int k = 0 ; k < 2 ; k++){
				Ptr<RegularWifiMac> reg = DynamicCast<RegularWifiMac>(DynamicCast<WifiNetDevice>(staDevices.Get(bss*nsta+i))->GetMac());
				Ptr<MacLow> low = reg->GetMacLow()->GetMLow(k);
				Ptr<YansWifiPhy> phy = low->GetPhy()->GetObject<YansWifiPhy>();
				NS_ASSERT(low != NULL);
				double mac_thput = static_cast<double>(low->m_afterThpt)*8.0/(EndSimulationTime.GetSeconds()-5)/1000000;


				std::cout << "LOG\tTHPT\tMLD\tLINK" << +(k+1)<<"\t" ;
				std::cout<< static_cast<int>(i)<<"-th dev. "<< static_cast<int>(k)<<"-th mac thput: " << mac_thput
					<< "\t TXOP(ML/SL/MISS): " << low->m_nChannelAccessM <<"/" <<low->m_nChannelAccessS 
					<< "/" << low->m_missTxopDueToLinkSwitchingDelay << std::endl;

			}
		}
	}
	for (int bss = 0 ; bss < nBss ; bss++){
		uint8_t link_idx = 1;
		for (int i = nsta_mld ; i < nsta ; i ++){
			if (i == nsta_mld + nsta_sld1)
			{
				link_idx=2;
			}
			Ptr<RegularWifiMac> reg = DynamicCast<RegularWifiMac>(DynamicCast<WifiNetDevice>(staDevices.Get(bss*nsta+i))->GetMac());
			Ptr<MacLow> low = reg->GetMacLow();


			double thput = static_cast<double>(low->m_afterThpt)*8.0/(EndSimulationTime.GetSeconds()-5)/1000000;

			std::cout << "LOG\tTHPT\tSLD\tLINK" << +link_idx <<"\t" ;
			std::cout<<static_cast<int>(i)<<"-th dev. mac thput:  " << thput <<" " 
			<< "\t TXOP: " <<low->m_nChannelAccessS << std::endl;
		}
	}

	Simulator::Destroy ();
}
