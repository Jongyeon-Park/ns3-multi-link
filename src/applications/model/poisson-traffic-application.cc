#include "poisson-traffic-application.h"
#include "ns3/log.h"
#include "ns3/double.h"

#include "ns3/inet-socket-address.h"
#include "ns3/inet6-socket-address.h"
#include "ns3/packet-socket-address.h"
#include "ns3/node.h"
#include "ns3/nstime.h"
#include "ns3/data-rate.h"
#include "ns3/random-variable-stream.h"
#include "ns3/socket.h"
#include "ns3/simulator.h"
#include "ns3/socket-factory.h"
#include "ns3/packet.h"
#include "ns3/uinteger.h"
#include "ns3/trace-source-accessor.h"
#include "ns3/udp-socket-factory.h"
#include "ns3/string.h"
#include "ns3/pointer.h"

#include "ns3/data-rate.h"
#include "seq-ts-header.h"
#include "jyp-tag.h"


namespace ns3 {

NS_LOG_COMPONENT_DEFINE("PoissonTrafficApplication");

NS_OBJECT_ENSURE_REGISTERED (PoissonTrafficApplication);
TypeId
PoissonTrafficApplication::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3::PoissonTrafficApplication")
    .SetParent<Application> ()
    .AddConstructor<PoissonTrafficApplication> ()
    .AddAttribute ("DataRate", "The data rate in on state.",
                   DataRateValue (DataRate ("500kb/s")),
                   MakeDataRateAccessor (&PoissonTrafficApplication::m_cbrRate),
                   MakeDataRateChecker ())
    .AddAttribute ("PacketSize", "The size of packets sent in on state",
                   UintegerValue (1500),
                   MakeUintegerAccessor (&PoissonTrafficApplication::m_packetSize),
                   MakeUintegerChecker<uint32_t> (1))
    .AddAttribute ("Remote", "The address of the destination",
                   AddressValue (),
                   MakeAddressAccessor (&PoissonTrafficApplication::m_peer),
                   MakeAddressChecker ())
   .AddAttribute ("MaxBytes", 
                   "The total number of bytes to send. Once these bytes are sent, "
                   "no packet is sent again, even in on state. The value zero means "
                   "that there is no limit.",
                   UintegerValue (0),
                   MakeUintegerAccessor (&PoissonTrafficApplication::m_maxBytes),
                   MakeUintegerChecker<uint32_t> ())
	 	.AddAttribute ("lambda", "",
									DoubleValue(1),
									MakeDoubleAccessor (&PoissonTrafficApplication::m_lambda),
									MakeDoubleChecker<double> ())
    .AddAttribute ("Protocol", "The type of protocol to use.",
                   TypeIdValue (UdpSocketFactory::GetTypeId ()),
                   MakeTypeIdAccessor (&PoissonTrafficApplication::m_tid),
                   MakeTypeIdChecker ())
    .AddTraceSource ("Tx", "A new packet is created and is sent",
                     MakeTraceSourceAccessor (&PoissonTrafficApplication::m_txTrace))
  ;
  return tid;
}


PoissonTrafficApplication::PoissonTrafficApplication()
	: m_socket(0),
	m_peer(),
	m_packetSize(0),
	m_lambda(1.0),
	m_sendEvent(),
	m_running(false)
{
	m_interArrivalTime = CreateObject<ExponentialRandomVariable>();
}

PoissonTrafficApplication::~PoissonTrafficApplication()
{
	m_socket = 0;
}

void PoissonTrafficApplication::Setup(Ptr<Socket> socket, Address address, uint32_t packetSize, double lambda)
{
	m_socket = socket;
	m_peer = address;
	m_packetSize = packetSize;
	m_lambda = lambda;

	m_interArrivalTime->SetAttribute("Mean", DoubleValue(1.0 / m_lambda));
}

void PoissonTrafficApplication::StartApplication()
{
  if (!m_socket)
    {
      m_socket = Socket::CreateSocket (GetNode (), m_tid);
      if (Inet6SocketAddress::IsMatchingType (m_peer))
        {
          m_socket->Bind6 ();
        }
      else if (InetSocketAddress::IsMatchingType (m_peer) ||
               PacketSocketAddress::IsMatchingType (m_peer))
        {
          m_socket->Bind ();
        }
      m_socket->Connect (m_peer);
      m_socket->SetAllowBroadcast (true);
      m_socket->ShutdownRecv ();

      m_socket->SetConnectCallback (
        MakeCallback (&PoissonTrafficApplication::ConnectionSucceeded, this),
        MakeCallback (&PoissonTrafficApplication::ConnectionFailed, this));
    }
  // Insure no pending event

	m_running = true;
	bool burst = true;
	burst = false; //jypark
	if (burst){
		m_interArrivalTime->SetAttribute("Mean", DoubleValue(1.0 / m_lambda));
		m_numPacket = (uint64_t) ((m_cbrRate.GetBitRate()/m_lambda) / (m_packetSize*8.0));
	}else{
		//m_lambda = m_cbrRate.GetBitRate() / (m_packetSize*8.0);
		m_interArrivalTime->SetAttribute("Mean", DoubleValue(1.0 / m_lambda));
		m_numPacket=1;
	}

	NS_LOG_DEBUG(+m_cbrRate.GetBitRate() <<"\t"<< +m_numPacket);
	NS_LOG_DEBUG(m_cbrRate.GetBitRate()/m_lambda <<"\t" <<m_packetSize);

	m_socket->Connect(m_peer);
	ScheduleNextPacket();
}

void PoissonTrafficApplication::StopApplication()
{
	m_running = false;

	if (m_sendEvent.IsRunning())
	{
		Simulator::Cancel(m_sendEvent);
	}

	if (m_socket)
	{
		m_socket->Close();
	}
}

void PoissonTrafficApplication::ScheduleNextPacket()
{
	if (m_running)
	{
		Time nextTime = Seconds(m_interArrivalTime->GetValue());
		m_sendEvent = Simulator::Schedule(nextTime, &PoissonTrafficApplication::SendPacket, this);
	}
}

void PoissonTrafficApplication::SendPacket()
{
	SeqTsHeader hdrTmp;
	for (uint64_t i = 0 ; i < m_numPacket ; i ++){
		Ptr<Packet> packet = Create<Packet>(m_packetSize);
		packet->AddHeader(hdrTmp);

		JypTag tag;
		if (i == m_numPacket-1){
			tag.Set(true);
		}
		packet->AddPacketTag(tag);

		m_socket->Send(packet);
		
	}
	ScheduleNextPacket();

}

void PoissonTrafficApplication::ConnectionSucceeded (Ptr<Socket> socket)
{
  NS_LOG_FUNCTION (this << socket);
  m_connected = true;
}

void PoissonTrafficApplication::ConnectionFailed (Ptr<Socket> socket)
{
  NS_LOG_FUNCTION (this << socket);
}



} // namespace ns3
