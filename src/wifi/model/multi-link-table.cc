#include "multi-link-table.h"
#include "ns3/packet.h"
#include "ns3/simulator.h"
#include "ns3/object.h"
#include "ns3/log.h"

NS_LOG_COMPONENT_DEFINE ("MultiLinkTable");

namespace ns3 {


/*TypeId
MultiLinkTable::GetTypeId (void)
{
	static TypeId tid = TypeId ("ns3::MultiLinkTable")
		.SetParent<Object> ()
		.AddConstructor<MultiLinkTable> ()
		;
	return tid;
}*/
MultiLinkTable::MultiLinkTable(){
}
MultiLinkTable::~MultiLinkTable(){
}

/**
 * \Parm LowAddress1, LowAddress2, ... ,LowAddress_MaxLink, HighAddress
 * If dev doesn't use link i, then LowAddress i is 0. 
 */

const Mac48Address *
MultiLinkTable::GetInfo () const{
	NS_LOG_FUNCTION(this);
	return &m_addr[0];
}

void
MultiLinkTable::ElementInsert (const Mac48Address * addr){
	NS_LOG_FUNCTION(this);
	/*InfoI it;
	for ( it = DevTable.begin() ; it < DevTable.end () ; ++it){
		if(it->HighAddress == high)
			break;
	}*/
	uint8_t temp [6] = {0,0,0,0,0,0};//, '0', '0', '0', '0', '0', '0'};
	Mac48Address zero;
	zero.CopyFrom(temp);
	MLDInfo NewInfo;
		uint8_t i;
	for (i = 0 ; i < MAX_LINK ; i++){
		NewInfo.LowAddress[i] = addr[i];
		if (addr[i]==zero) continue;
		NS_LOG_DEBUG("Element insert " << static_cast<int>(i) << " " << addr[i] << " " << addr[MAX_LINK]);
		m_lAddr.insert(std::make_pair(addr[i],addr[MAX_LINK]));
	}
	NewInfo.HighAddress = addr[i];
	m_hAddr.push_front(addr[i]);
	DevTable.push_front(NewInfo);
}

/**
 * When dequeue, we change the mac high address to low address
 * This method include CHeckLink, so we will remove this function
 */

Mac48Address
MultiLinkTable::GetLowAddr ( Mac48Address addr, uint8_t indx){
	Mac48Address testHighAddress = LowToHigh (addr);
	InfoI it;
	for (it = DevTable.begin() ; it != DevTable.end() ; ++it){
		if (it->HighAddress == testHighAddress){
			break;
		}
	}
	if (it==DevTable.end()){
		NS_ASSERT(false);
	}
	return it->LowAddress[indx];
		
}


void
MultiLinkTable::HighToLowHeader (WifiMacHeader &hdr, uint8_t indx){	
	NS_LOG_FUNCTION(this);
	
	Mac48Address testHighAddress = LowToHigh (hdr.GetAddr1());
	hdr.SetAddr2(m_addr[indx]);
	InfoI it;
	for (it = DevTable.begin() ; it != DevTable.end() ; ++it)
		if (it->HighAddress == testHighAddress)
			break;
	NS_ASSERT(it != DevTable.end());
	hdr.SetAddr1(it->LowAddress[indx]);
}

bool
MultiLinkTable::CheckLink (WifiMacHeader &hdr, uint8_t indx){		
	NS_LOG_FUNCTION(this << hdr.GetAddr1()<< static_cast<int>(indx));
	
	if ( hdr.GetAddr1() == Mac48Address::GetBroadcast() ){
		NS_LOG_DEBUG(hdr.GetAddr2()<<"  "<< m_addr[indx] );
		if( m_addr[indx] == hdr.GetAddr2() )
			return true;
		else
			return false;
	}
	if (hdr.GetAddr1() == m_addr[indx]){
		return true;
	}
	Mac48Address testHighAddress = LowToHigh (hdr.GetAddr1());
	Mac48Address zero = "00:00:00:00:00:00";
	InfoI it;
	for (it = DevTable.begin() ; it != DevTable.end() ; ++it){
		if (it->HighAddress == testHighAddress){
			break;
		}
	}
	if (it==DevTable.end() && hdr.GetAddr2()==m_addr[indx]){
		hdr.SetAddr2(m_addr[indx]);
		NS_LOG_DEBUG(hdr.GetAddr1()<<" - " << hdr.GetAddr2());


		return true;
	}
	if(it==DevTable.end()){
		return false;
	}
	if (it->LowAddress[indx] != zero){
		hdr.SetAddr2(m_addr[indx]);
		hdr.SetAddr1(it->LowAddress[indx]);
		NS_LOG_DEBUG(hdr.GetAddr1() << hdr.GetAddr2());


		return true;
	}
	return false;
}
void
MultiLinkTable::CheckLinkWithoutChange (const WifiMacHeader &hdr, Mac48Address * arr){		
	NS_LOG_FUNCTION(this << hdr.GetAddr1());
	
	Mac48Address testHighAddress = LowToHigh (hdr.GetAddr1());
	NS_LOG_DEBUG(testHighAddress);
	InfoI it;
	for (it = DevTable.begin() ; it != DevTable.end() ; ++it){
		if (it->HighAddress == testHighAddress){
			break;
		}
	}
	if (it==DevTable.end()){
		NS_LOG_DEBUG(hdr.GetAddr1() << hdr.GetAddr2());
		return;
	}else{
		for (uint8_t i = 0 ; i < MAX_LINK ; i++){
			arr[i] = it->LowAddress[i];
		}
		return;
	}
	return;
}
uint8_t
MultiLinkTable::IsMLD (const Mac48Address addr){		
/*	
	Mac48Address testHighAddress = LowToHigh (addr);
	NS_LOG_UNCOND(addr << testHighAddress);
	InfoI it;
	for (it = DevTable.begin() ; it != DevTable.end() ; ++it){
		if (it->HighAddress == testHighAddress){
			break;
		}
	}
	if (it==DevTable.end()){
		return false;
	}else{
		
		return true;
	}
	return false;
	*/
	Mac48Address testHighAddress = LowToHigh (addr);
	LowI iter = m_lAddr.find(addr);
	if (iter != m_lAddr.end())
		if (iter->second == addr)
			return 0;
		else {
			uint8_t buf[6];
			testHighAddress.CopyTo(buf);
			return buf[5];
		}
	else
		return 0;

}

Mac48Address
MultiLinkTable::LowToHigh (Mac48Address addr){
	 LowI iter = m_lAddr.find(addr);
	 if (iter != m_lAddr.end())
		return iter->second;
	 else
	 	return addr;
}


} // namespace ns3
