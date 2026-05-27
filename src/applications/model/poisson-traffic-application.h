#ifndef POISSON_TRAFFIC_APPLICATION_H
#define POISSON_TRAFFIC_APPLICATION_H

#include "ns3/application.h"
#include "ns3/address.h"
#include "ns3/random-variable-stream.h"
#include "ns3/socket.h"

#include "ns3/data-rate.h"
#include "ns3/traced-callback.h"
namespace ns3 {

class PoissonTrafficApplication : public Application
{
public:

	static TypeId GetTypeId (void);
	PoissonTrafficApplication();
	virtual ~PoissonTrafficApplication();

	void Setup(Ptr<Socket> socket, Address address, uint32_t packetSize, double lambda);

protected:
	virtual void StartApplication();
	virtual void StopApplication();

private:
	void ScheduleNextPacket();
	void SendPacket();

	Ptr<Socket> m_socket;
	Address m_peer;
	uint32_t m_packetSize;
	double m_lambda; // 평균 도착률 (lambda)
	EventId m_sendEvent;
	bool m_running;
	Ptr<ExponentialRandomVariable> m_interArrivalTime; // 푸아송 분포 간격
	uint64_t m_numPacket;

	bool m_connected; 
	TypeId m_tid;          //!< Type of the socket used

	DataRate        m_cbrRate;      //!< Rate that data is generated
  uint32_t        m_maxBytes;     //!< Limit total number of bytes sent

	TracedCallback<Ptr<const Packet> > m_txTrace;


  void ConnectionSucceeded (Ptr<Socket> socket);
  void ConnectionFailed (Ptr<Socket> socket);
};

} // namespace ns3

#endif // POISSON_TRAFFIC_APPLICATION_H
