#ifndef MULTI_LINK_TABLE_H
#define MULTI_LINK_TABLE_H

#include "qos-utils.h"
#include "regular-wifi-mac.h"
#include "ns3/ptr.h"
#include "ns3/object.h"

namespace ns3{

class MultiLinkTable: public Object {

public:
	//TypeId GetTypeId (void);
	MultiLinkTable();
	~MultiLinkTable();

private:
	struct MLDInfo;
public:
	void ElementInsert (const Mac48Address * addr);

	//Mac48Address HighToLow (Mac48Address addr);

	Mac48Address GetLowAddr (Mac48Address addr, uint8_t indx);
	void HighToLowHeader (WifiMacHeader &hdr,uint8_t indx);
	Mac48Address LowToHigh (Mac48Address addr);
	bool CheckLink (WifiMacHeader &hdr, uint8_t link);
	void CheckLinkWithoutChange (const WifiMacHeader &hdr, Mac48Address * addr);
	uint8_t IsMLD(Mac48Address addr);

	const Mac48Address * GetInfo()const;

	Mac48Address m_addr[MAX_LINK+1];

	bool is_AP;
private:
	Mac48Address FindLevel (Mac48Address addr);
	typedef std::list<struct MLDInfo> DeviceTable;
	typedef std::list<Mac48Address> HighAddress;
	typedef std::map<Mac48Address, Mac48Address> LowAddress;

	typedef std::list<struct MLDInfo>::iterator InfoI;
	typedef LowAddress::iterator LowI;
	typedef HighAddress::iterator HighI;

	HighAddress m_hAddr;
	LowAddress m_lAddr;
	DeviceTable DevTable;
	

	struct MLDInfo{
		//MLDInfo(Mac48Address addr[MAX_LINK+1]);
		bool m_link[MAX_LINK];
		Mac48Address HighAddress;
		Mac48Address LowAddress[MAX_LINK];
	};
};

} // namespace ns3

#endif
