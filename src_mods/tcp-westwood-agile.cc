#include "tcp-westwood-agile.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/tcp-socket-state.h"
#include <algorithm>
#include <cmath>

namespace ns3 {

NS_LOG_COMPONENT_DEFINE ("TcpWestwoodAgile");
NS_OBJECT_ENSURE_REGISTERED (TcpWestwoodAgile);


TypeId
TcpWestwoodAgile::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3::TcpWestwoodAgile")
    .SetParent<TcpWestwoodPlus> ()
    .SetGroupName ("Internet")
    .AddConstructor<TcpWestwoodAgile> ()
    .AddAttribute (
        "Beta",
        "Congestion Boundary blend factor β (paper eq.2). "
        "Default 0.5 matches paper Fig.3. "
        "Higher values make Load Gauge more conservative.",
        DoubleValue (0.5),
        MakeDoubleAccessor (&TcpWestwoodAgile::m_beta),
        MakeDoubleChecker<double> (0.01, 0.99))
    .AddAttribute (
        "Gamma",
        "Sudden bandwidth-jump multiplier γ (paper Section II-B). "
        "If ERE > gamma × cwnd_pkts during CA, Agile Probing is triggered "
        "immediately without waiting for the Load Gauge counter. "
        "Default 1.5 matches paper recommendation.",
        DoubleValue (1.5),
        MakeDoubleAccessor (&TcpWestwoodAgile::m_gamma),
        MakeDoubleChecker<double> (1.01, 10.0))
    .AddAttribute (
        "RttMinDecay",
        "Per-ACK multiplicative decay applied to m_minRttLocal (FIX 5). "
        "Allows RTTmin to slowly forget stale path minima after route changes. "
        "Default 0.9998 forgets a 50% stale minimum after ~3500 ACKs. "
        "Set to 1.0 to disable decay (original behaviour).",
        DoubleValue (0.9998),
        MakeDoubleAccessor (&TcpWestwoodAgile::m_rttMinDecay),
        MakeDoubleChecker<double> (0.99, 1.0));
  return tid;
}

// ─────────────────────────────────────────────────────────────────────────────
// Constructors / Destructor
// ─────────────────────────────────────────────────────────────────────────────

TcpWestwoodAgile::TcpWestwoodAgile ()
  : TcpWestwoodPlus (),
    m_agileProbing         (true),   
    m_noCongestionCounter  (0),
    m_ssThreshAtCAEntry    (0.0),
    m_minRttLocal          (Time::Max ()),
    m_rttCountSinceCAEntry (0),
    m_lastRttTimestamp     (Time::Min ()),
    m_lgK                  (0),      
    m_lossInSlowStart      (false),  
    m_lastLgRttCount       (0),      
    m_beta                 (0.5),
    m_gamma                (1.5),    
    m_rttMinDecay          (0.9998)  
{
}

TcpWestwoodAgile::TcpWestwoodAgile (const TcpWestwoodAgile& sock)
  : TcpWestwoodPlus (sock),
    m_agileProbing         (sock.m_agileProbing),
    m_noCongestionCounter  (sock.m_noCongestionCounter),
    m_ssThreshAtCAEntry    (sock.m_ssThreshAtCAEntry),
    m_minRttLocal          (sock.m_minRttLocal),
    m_rttCountSinceCAEntry (sock.m_rttCountSinceCAEntry),
    m_lastRttTimestamp     (sock.m_lastRttTimestamp),
    m_lgK                  (sock.m_lgK),
    m_lossInSlowStart      (sock.m_lossInSlowStart),
    m_lastLgRttCount       (sock.m_lastLgRttCount),
    m_beta                 (sock.m_beta),
    m_gamma                (sock.m_gamma),
    m_rttMinDecay          (sock.m_rttMinDecay)
{
}

TcpWestwoodAgile::~TcpWestwoodAgile () {}

std::string
TcpWestwoodAgile::GetName () const
{
  return "TcpWestwoodAgile";
}

Ptr<TcpCongestionOps>
TcpWestwoodAgile::Fork ()
{
  return CopyObject<TcpWestwoodAgile> (this);
}

//   ERE = BWE × RTTmin
//   BWE       = smoothed bandwidth estimate 
//   RTTmin    = minimum  RTT 

double
TcpWestwoodAgile::ComputeERE () const
{
  if (m_minRttLocal == Time::Max () || m_minRttLocal.IsZero ())
    return 0.0;

  double bwBytesPerSec = static_cast<double> (
      m_currentBW.Get ().GetBitRate ()) / 8.0;

  if (bwBytesPerSec <= 0.0)
    return 0.0;

  return bwBytesPerSec * m_minRttLocal.GetSeconds ();
}



void
TcpWestwoodAgile::PktsAcked (Ptr<TcpSocketState> tcb,
                              uint32_t             segmentsAcked,
                              const Time&          rtt)
{

  TcpWestwoodPlus::PktsAcked (tcb, segmentsAcked, rtt);

  if (!rtt.IsStrictlyPositive ())
    return;

  if (m_minRttLocal != Time::Max () && m_rttMinDecay < 1.0)
    {

      double decayedNs = static_cast<double> (m_minRttLocal.GetNanoSeconds ())
                         / m_rttMinDecay;
      m_minRttLocal = NanoSeconds (static_cast<uint64_t> (decayedNs));
    }


  if (m_minRttLocal == Time::Max () || rtt < m_minRttLocal)
    {
      m_minRttLocal = rtt;
      NS_LOG_DEBUG ("RTTmin updated: " << m_minRttLocal.GetMilliSeconds () << " ms");
    }


  if (m_lastRttTimestamp != Time::Min () && !m_minRttLocal.IsZero ())
    {
      Time now = Simulator::Now ();
      if ((now - m_lastRttTimestamp) >= m_minRttLocal)
        {
          m_rttCountSinceCAEntry++;
          m_lastRttTimestamp += m_minRttLocal;
          NS_LOG_DEBUG ("RTT boundary: count=" << m_rttCountSinceCAEntry);
        }
    }
}

// GetSsThresh

//   ssThresh = ERE = BWE × RTTmin
// After loss: re-arm Agile Probing for recovery.


uint32_t
TcpWestwoodAgile::GetSsThresh (Ptr<const TcpSocketState> tcb,
                               uint32_t                   bytesInFlight)
{
  double   ere       = ComputeERE ();
  bool     isTimeout = (tcb->m_congState == TcpSocketState::CA_LOSS);


  m_lossInSlowStart = (tcb->m_cWnd.Get () < tcb->m_ssThresh.Get ());

  uint32_t newSsThresh;
  if (ere > 0.0)
    {
      newSsThresh = static_cast<uint32_t> (
          std::max (ere, static_cast<double> (2 * tcb->m_segmentSize)));
    }
  else
    {
      newSsThresh = std::max (bytesInFlight / 2,
                              static_cast<uint32_t> (2 * tcb->m_segmentSize));
    }

  m_agileProbing        = true;
  m_noCongestionCounter = 0;


  m_rttCountSinceCAEntry = 0;
  m_lastRttTimestamp     = Time::Min ();
  m_lastLgRttCount       = 0;   

  NS_LOG_INFO ("GetSsThresh: " << (isTimeout ? "TIMEOUT" : "3DUPACK")
               << "  ERE="         << ere
               << "  lossInSS="    << m_lossInSlowStart
               << "  newSsThresh=" << newSsThresh);

  return newSsThresh;
}


//
// Slow Start  : exponential growth + AgileProbeSlowStart() 

void
TcpWestwoodAgile::IncreaseWindow (Ptr<TcpSocketState> tcb,
                                  uint32_t             segmentsAcked)
{
  if (tcb->m_cWnd < tcb->m_ssThresh)
    {
      tcb->m_cWnd += tcb->m_segmentSize * segmentsAcked;

      if (tcb->m_cWnd >= tcb->m_ssThresh)AgileProbeSlowStart (tcb);
      return;
    }


  if (m_agileProbing)
    {

      if (m_lossInSlowStart)
        {
          NS_LOG_INFO ("Premature SS exit detected — re-invoking AgileProbing"
                       "  t=" << Simulator::Now ().GetSeconds ());
          AgileProbeSlowStart (tcb);
          m_lossInSlowStart = false;

          if (tcb->m_cWnd < tcb->m_ssThresh)
            return;
        }

      m_ssThreshAtCAEntry = static_cast<double> (tcb->m_ssThresh.Get ());

      m_lgK = static_cast<uint32_t> (
          static_cast<double> (tcb->m_cWnd.Get ()) /
          static_cast<double> (tcb->m_segmentSize));

      m_rttCountSinceCAEntry = 0;
      m_lastRttTimestamp     = Simulator::Now ();
      m_lastLgRttCount       = 0;   
      m_lossInSlowStart      = false;

      NS_LOG_INFO ("CA entered:"
                   "  ssThreshAtCAEntry=" << m_ssThreshAtCAEntry
                   << "  lgK=" << m_lgK
                   << "  t="   << Simulator::Now ().GetSeconds ());
    }

  m_agileProbing = false;

  double adder = static_cast<double> (tcb->m_segmentSize * tcb->m_segmentSize)
               / static_cast<double> (tcb->m_cWnd.Get ());
  adder = std::max (adder, 1.0);
  tcb->m_cWnd += static_cast<uint32_t> (adder);

  UpdateLoadGauge (tcb);
}



void
TcpWestwoodAgile::AgileProbeSlowStart (Ptr<TcpSocketState> tcb)
{
  double ere = ComputeERE ();
  if (ere <= 0.0)
    return;

  uint32_t ereBytes = static_cast<uint32_t> (ere);


  bool ssthreshNotSet = (tcb->m_ssThresh.Get () == 0);

  if (ereBytes > tcb->m_ssThresh.Get () || ssthreshNotSet)
    {
      NS_LOG_INFO ("AgileProbing SS: ssThresh "
                   << tcb->m_ssThresh << " → " << ereBytes
                   << "  ERE=" << ere
                   << "  t=" << Simulator::Now ().GetSeconds ());

      tcb->m_ssThresh = ereBytes;
      m_agileProbing  = true;
    }
}


//   ExpectedRate     = (cwnd_pkts - 1.5) / RTTmin      
//   InitialExpRate   = ssThreshAtCAEntry_pkts / RTTmin
//   CongBoundary     = β·ExpectedRate + (1-β)·InitialExpRate   [eq.2]
//   RE               = current achieved rate = BWE / segSize    [pkts/s]
//

//   RE > CongBoundary  → counter++
//   RE ≤ CongBoundary  → counter-- (floor 0)
//
// Trigger:
//   counter > K        → TriggerAgileProbing()   
//   ERE > gamma×cwnd   → TriggerAgileProbing()   

void
TcpWestwoodAgile::UpdateLoadGauge (Ptr<TcpSocketState> tcb)
{
  if (m_rttCountSinceCAEntry < 2)
    return;

  if (m_minRttLocal == Time::Max () || m_minRttLocal.IsZero ())
    return;
  if (m_ssThreshAtCAEntry <= 0.0)
    return;
  if (m_lgK == 0)
    return;

  double rttMin    = m_minRttLocal.GetSeconds ();
  double segSize   = static_cast<double> (tcb->m_segmentSize);
  double cwndPkts  = static_cast<double> (tcb->m_cWnd.Get ()) / segSize;

  double bwBytesPerSec = static_cast<double> (
      m_currentBW.Get ().GetBitRate ()) / 8.0;
  double re = (segSize > 0.0) ? (bwBytesPerSec / segSize) : 0.0;

  double ere = ComputeERE ();
  double ereInPkts = (segSize > 0.0) ? (ere / segSize) : 0.0;
  if (ereInPkts > m_gamma * cwndPkts)
    {
      NS_LOG_INFO ("SuddenBWJump: ERE=" << ereInPkts
                   << " pkts > gamma×cwnd=" << (m_gamma * cwndPkts)
                   << "  t=" << Simulator::Now ().GetSeconds ());
      TriggerAgileProbing (tcb);
      return;
    }

  // update the Load Gauge counter once per RTT.
 
  if (m_rttCountSinceCAEntry <= m_lastLgRttCount)
    return;   

  m_lastLgRttCount = m_rttCountSinceCAEntry;

  // ── Load Gauge counter update (paper eq.2) ────────────────────────────────
  double expectedRate = cwndPkts / rttMin;

  double initialExpRate = (m_ssThreshAtCAEntry / segSize) / rttMin;

  double congBoundary = m_beta * expectedRate
                      + (1.0 - m_beta) * initialExpRate;

  NS_LOG_DEBUG ("LG:"
                "  RE="       << re
                << "  congBnd=" << congBoundary
                << "  counter=" << m_noCongestionCounter
                << "  lgK="     << m_lgK
                << "  cwndPkts="<< cwndPkts
                << "  rttCnt="  << m_rttCountSinceCAEntry);

  if (re > congBoundary)
    {
      m_noCongestionCounter++;
    }
  else if (m_noCongestionCounter > 0)
    {
      m_noCongestionCounter--;
    }

  if (m_noCongestionCounter > m_lgK)
    {
      NS_LOG_INFO ("LoadGauge triggered AgileProbing"
                   "  t="       << Simulator::Now ().GetSeconds ()
                   << "  counter=" << m_noCongestionCounter
                   << "  lgK="     << m_lgK);
      TriggerAgileProbing (tcb);
    }
}

// TriggerAgileProbing
// Re-enters Slow Start by raising ssThresh to ERE above current cwnd

void
TcpWestwoodAgile::TriggerAgileProbing (Ptr<TcpSocketState> tcb)
{
  double ere = ComputeERE ();
  if (ere <= 0.0)
    return;

  uint32_t newSsThresh = static_cast<uint32_t> (
      std::max (ere, static_cast<double> (2 * tcb->m_segmentSize)));

  // probe if ERE is above current cwnd.
  if (newSsThresh <= tcb->m_cWnd.Get ())
    {
      NS_LOG_DEBUG ("TriggerAgileProbing: ERE not above cwnd — skipping"
                    "  ERE=" << ere
                    << "  cwnd=" << tcb->m_cWnd.Get ());
      m_noCongestionCounter = 0;
      return;
    }

  NS_LOG_INFO ("TriggerAgileProbing: ssThresh "
               << tcb->m_ssThresh << " → " << newSsThresh
               << "  ERE="  << ere
               << "  cwnd=" << tcb->m_cWnd.Get ()
               << "  t="    << Simulator::Now ().GetSeconds ());

  tcb->m_ssThresh       = newSsThresh;

  m_agileProbing = true;


  m_rttCountSinceCAEntry = 0;
  m_lastRttTimestamp     = Time::Min();
  m_lastLgRttCount       = 0;

}

} 