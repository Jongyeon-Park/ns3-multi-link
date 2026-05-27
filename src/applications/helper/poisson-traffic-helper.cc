#include "poisson-traffic-helper.h"
#include "ns3/string.h"
#include "ns3/data-rate.h"
#include "ns3/names.h"
#include "ns3/random-variable-stream.h"
#include "ns3/poisson-traffic-application.h"

namespace ns3{

PoissonTrafficHelper::PoissonTrafficHelper ( std::string protocol, Address address){
	m_factory.SetTypeId ("ns3::PoissonTrafficApplication");
	m_factory.Set ("Protocol", StringValue (protocol));
	m_factory.Set ("Remote", AddressValue (address));
}

void
PoissonTrafficHelper::SetAttribute (std::string name, const AttributeValue &value){
	m_factory.Set(name, value);
}

ApplicationContainer
PoissonTrafficHelper::Install (Ptr<Node> node) const
{
	return ApplicationContainer (InstallPriv (node));
}

ApplicationContainer
PoissonTrafficHelper::Install (std::string nodeName) const
{
	Ptr<Node> node = Names::Find<Node> (nodeName);
	return ApplicationContainer (InstallPriv (node));
}

ApplicationContainer
PoissonTrafficHelper::Install (NodeContainer c) const
{
	ApplicationContainer apps;
	for (NodeContainer::Iterator i = c.Begin (); i != c.End (); ++i)
	{   
		apps.Add (InstallPriv (*i));
	}   

	return apps;
}

Ptr<Application>
PoissonTrafficHelper::InstallPriv (Ptr<Node> node) const
{
	Ptr<Application> app = m_factory.Create<Application> (); 
	node->AddApplication (app);

	return app;
}

/*
int64_t
PoissonTrafficHelper::AssignStreams (NodeContainer c, int64_t stream)
{
	int64_t currentStream = stream;
	Ptr<Node> node;
	for (NodeContainer::Iterator i = c.Begin (); i != c.End (); ++i)
	{   
		node = (*i);
		for (uint32_t j = 0; j < node->GetNApplications (); j++)
		{   
			Ptr<PoissonTrafficApplication> onoff = DynamicCast<PoissonApplication> (node->GetApplication (j));
			if (onoff)
			{   
				currentStream += onoff->AssignStreams (currentStream);
			}   
		}
	}
	return (currentStream - stream);
}*/

}
