#ifndef TCP_WESTWOOD_AGILE_H
#define TCP_WESTWOOD_AGILE_H

#include "ns3/tcp-westwood-plus.h"
#include "ns3/nstime.h"

namespace ns3 {


class TcpWestwoodAgile : public TcpWestwoodPlus
{
public:
  static TypeId GetTypeId (void);

  TcpWestwoodAgile ();
  TcpWestwoodAgile (const TcpWestwoodAgile& sock);
  virtual ~TcpWestwoodAgile ();

  virtual std::string           GetName    () const override;
  virtual Ptr<TcpCongestionOps> Fork       () override;

  virtual void     IncreaseWindow (Ptr<TcpSocketState> tcb,
                                   uint32_t segmentsAcked) override;

  virtual void     PktsAcked     (Ptr<TcpSocketState> tcb,
                                   uint32_t segmentsAcked,
                                   const Time& rtt) override;

  virtual uint32_t GetSsThresh   (Ptr<const TcpSocketState> tcb,
                                   uint32_t bytesInFlight) override;

protected:
  double ComputeERE           () const;
  void   AgileProbeSlowStart  (Ptr<TcpSocketState> tcb);
  virtual void   UpdateLoadGauge      (Ptr<TcpSocketState> tcb);
  void   TriggerAgileProbing  (Ptr<TcpSocketState> tcb);



  bool     m_agileProbing;
  uint32_t m_noCongestionCounter;
  double   m_ssThreshAtCAEntry;
  Time     m_minRttLocal;           
  uint32_t m_rttCountSinceCAEntry;
  Time     m_lastRttTimestamp;
  uint32_t m_lgK;                   
  bool     m_lossInSlowStart;       


  uint32_t m_lastLgRttCount;        



  double   m_beta;   
  double   m_gamma;   
  double   m_rttMinDecay; 
};

} 
#endif 