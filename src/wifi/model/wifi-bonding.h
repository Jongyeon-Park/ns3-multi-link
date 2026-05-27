#ifndef WIFI_BONDING_H
#define WIFI_BONDING_H


namespace ns3 {

enum ChannelBonding
{
  DIFF_CHANNEL,
  RECV_OCC_20,
  RECV_OCC_40,
  NO_RECV_OCC_20_40,
  NO_RECV_OCC_40,
  NOCC_SECONDARY_20,
  CTRL_FRAME,
};

enum TxDuplicate
{
  NO_DUPLICATE,
  DUPLICATE_40,
};

enum DynamicAccessFlag
{
  PRIMARY_20,
  SECONDARY_20_IDLE,
};


} // namespace ns3

#endif
