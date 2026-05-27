#ifndef POISSON_TRAFFIC_HELPER_H
#define POISSON_TRAFFIC_HELPER_H

#include "ns3/application-container.h"
#include "ns3/poisson-traffic-application.h"
#include "ns3/address.h"
#include "ns3/node-container.h"

#include <stdint.h>
#include <string>
#include "ns3/object-factory.h"
#include "ns3/attribute.h"

namespace ns3 {

class PoissonTrafficHelper{
public:
	PoissonTrafficHelper (std::string protocol, Address address);	
	void SetAttribute (std::string name, const AttributeValue &value);

	ApplicationContainer Install (NodeContainer c) const;
	ApplicationContainer Install (Ptr<Node> node) const;
	ApplicationContainer Install (std::string nodeName) const;

	//int64_t AssignStream (NodeContainer c, int64_t stream);
private:
	Ptr<Application> InstallPriv (Ptr<Node> node) const;
	ObjectFactory m_factory;
};
}
#endif
