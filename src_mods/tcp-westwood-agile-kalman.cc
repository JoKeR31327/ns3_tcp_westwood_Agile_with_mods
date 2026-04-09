#include "tcp-westwood-agile-kalman.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/tcp-socket-state.h"
#include "ns3/data-rate.h"
#include <algorithm>
#include <cmath>

namespace ns3 {

NS_LOG_COMPONENT_DEFINE ("TcpWestwoodAgileKalman");
NS_OBJECT_ENSURE_REGISTERED (TcpWestwoodAgileKalman);

TypeId
TcpWestwoodAgileKalman::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3::TcpWestwoodAgileKalman")
    .SetParent<TcpWestwoodAgile> ()
    .SetGroupName ("Internet")
    .AddConstructor<TcpWestwoodAgileKalman> ()

    // ── Mod 1: Kalman noise floors/ceilings 
    .AddAttribute ("KalmanQMin",
        "Process noise floor Q_min (bytes/s)^2. Used on stable paths. "
        "Default 1e10 suits 100 Mbps steady-state.",
        DoubleValue (1e10),
        MakeDoubleAccessor (&TcpWestwoodAgileKalman::m_kfQMin),
        MakeDoubleChecker<double> (1.0, 1e16))
    .AddAttribute ("KalmanQMax",
        "Process noise ceiling Q_max (bytes/s)^2. Used on volatile paths. "
        "Default 1e13 allows fast adaptation after sudden BW changes.",
        DoubleValue (1e13),
        MakeDoubleAccessor (&TcpWestwoodAgileKalman::m_kfQMax),
        MakeDoubleChecker<double> (1.0, 1e16))
    .AddAttribute ("KalmanRMin",
        "Measurement noise floor R_min (bytes/s)^2. "
        "Default 1e11.",
        DoubleValue (1e11),
        MakeDoubleAccessor (&TcpWestwoodAgileKalman::m_kfRMin),
        MakeDoubleChecker<double> (1.0, 1e16))
    .AddAttribute ("KalmanRMax",
        "Measurement noise ceiling R_max (bytes/s)^2. "
        "Default 1e13.",
        DoubleValue (1e13),
        MakeDoubleAccessor (&TcpWestwoodAgileKalman::m_kfRMax),
        MakeDoubleChecker<double> (1.0, 1e16))

    // Mod A: RTT variance thresholds 
    .AddAttribute ("RttVarLo",
        "RTT variance threshold below which Q=Q_min (stable path). "
        "Units: s^2. Default 1e-6 (~1ms std-dev on 100ms RTT path).",
        DoubleValue (1e-6),
        MakeDoubleAccessor (&TcpWestwoodAgileKalman::m_rttVarLo),
        MakeDoubleChecker<double> (0.0, 1.0))
    .AddAttribute ("RttVarHi",
        "RTT variance threshold above which Q=Q_max (volatile path). "
        "Units: s^2. Default 1e-4 (~10ms std-dev on 100ms RTT path).",
        DoubleValue (1e-4),
        MakeDoubleAccessor (&TcpWestwoodAgileKalman::m_rttVarHi),
        MakeDoubleChecker<double> (0.0, 1.0))

    //  Mod B: confidence-guided Load Gauge
    .AddAttribute ("KalmanPRef",
        "Reference error covariance P_ref for confidence normalisation. "
        "Confidence = P_ref / (P_ref + P). Default 1e12 matches R_max.",
        DoubleValue (1e12),
        MakeDoubleAccessor (&TcpWestwoodAgileKalman::m_kfPRef),
        MakeDoubleChecker<double> (1.0, 1e16))
    .AddAttribute ("LgKScale",
        "Maximum K multiplier applied at zero confidence (Mod B). "
        "K_eff = m_lgK × (1 + (1-confidence) × LgKScale). "
        "Default 2.0 means at zero confidence K_eff = 3×m_lgK.",
        DoubleValue (2.0),
        MakeDoubleAccessor (&TcpWestwoodAgileKalman::m_lgKScale),
        MakeDoubleChecker<double> (0.0, 10.0));

  return tid;
}



TcpWestwoodAgileKalman::TcpWestwoodAgileKalman ()
  : TcpWestwoodAgile (),
    m_kfBwe         (0.0),
    m_kfP           (0.0),
    m_kfInitialised (false),
    m_ackedBytes    (0),
    m_rttWinStart   (Time::Min ()),
    m_rttMean       (0.0),
    m_rttM2         (0.0),
    m_rttVarCount   (0),
    m_rttVariance   (0.0),
    m_kfQ           (1e10),  
    m_kfR           (1e12),   
    m_kfQMin        (1e10),
    m_kfQMax        (1e13),
    m_kfRMin        (1e11),
    m_kfRMax        (1e13),
    m_rttVarLo      (1e-6),
    m_rttVarHi      (1e-4),
    m_kfPRef        (1e13),
    m_lgKScale      (0.5)
{
}

TcpWestwoodAgileKalman::TcpWestwoodAgileKalman (const TcpWestwoodAgileKalman& sock)
  : TcpWestwoodAgile (sock),
    m_kfBwe         (sock.m_kfBwe),
    m_kfP           (sock.m_kfP),
    m_kfInitialised (sock.m_kfInitialised),
    m_ackedBytes    (sock.m_ackedBytes),
    m_rttWinStart   (sock.m_rttWinStart),
    m_rttMean       (sock.m_rttMean),
    m_rttM2         (sock.m_rttM2),
    m_rttVarCount   (sock.m_rttVarCount),
    m_rttVariance   (sock.m_rttVariance),
    m_kfQ           (sock.m_kfQ),
    m_kfR           (sock.m_kfR),
    m_kfQMin        (sock.m_kfQMin),
    m_kfQMax        (sock.m_kfQMax),
    m_kfRMin        (sock.m_kfRMin),
    m_kfRMax        (sock.m_kfRMax),
    m_rttVarLo      (sock.m_rttVarLo),
    m_rttVarHi      (sock.m_rttVarHi),
    m_kfPRef        (sock.m_kfPRef),
    m_lgKScale      (sock.m_lgKScale)
{
}

TcpWestwoodAgileKalman::~TcpWestwoodAgileKalman () {}

std::string
TcpWestwoodAgileKalman::GetName () const
{
  return "TcpWestwoodAgileKalman";
}

Ptr<TcpCongestionOps>
TcpWestwoodAgileKalman::Fork ()
{
  return CopyObject<TcpWestwoodAgileKalman> (this);
}

// AdaptQR  (Mod A)

// Recomputes Q and R based on current RTT variance (Welford online estimate).

// Mapping:
//   variance ≤ m_rttVarLo → Q = Q_min, R = R_max  (stable: trust estimate)
//   variance ≥ m_rttVarHi → Q = Q_max, R = R_min  (volatile: adapt fast)
// Called once per RTT window after updating the Welford accumulator.

void
TcpWestwoodAgileKalman::AdaptQR ()
{
  if (m_rttVarCount < 2)
    return;  

  double var = m_rttVariance;

  double t;   
  if (var <= m_rttVarLo)
    t = 0.0;
  else if (var >= m_rttVarHi)
    t = 1.0;
  else
    t = (var - m_rttVarLo) / (m_rttVarHi - m_rttVarLo);

  m_kfQ = m_kfQMin + t * (m_kfQMax - m_kfQMin);
  m_kfR = m_kfRMax - t * (m_kfRMax - m_kfRMin);   

  NS_LOG_DEBUG ("AdaptQR: var=" << var
                << "  t=" << t
                << "  Q=" << m_kfQ
                << "  R=" << m_kfR);
}



double
TcpWestwoodAgileKalman::ConfidenceFactor () const
{
  if (!m_kfInitialised || m_kfPRef <= 0.0)
    return 0.5;  

  return m_kfPRef / (m_kfPRef + m_kfP);
}



void
TcpWestwoodAgileKalman::KalmanUpdate (double rawSampleBytesPerSec)
{
  if (!m_kfInitialised)
    {
      m_kfBwe         = rawSampleBytesPerSec;
      m_kfP           = m_kfR;  
      m_kfInitialised = true;
      NS_LOG_DEBUG ("Kalman bootstrap: BWE=" << m_kfBwe / 1e6 << " Mbps");
      return;
    }

  
  double P_pred = m_kfP + m_kfQ;

  
  double K  = P_pred / (P_pred + m_kfR);
  m_kfBwe   = m_kfBwe + K * (rawSampleBytesPerSec - m_kfBwe);
  m_kfP     = (1.0 - K) * P_pred;

  NS_LOG_DEBUG ("Kalman: sample=" << rawSampleBytesPerSec / 1e6
                << " Mbps  K=" << K
                << "  BWE=" << m_kfBwe / 1e6 << " Mbps"
                << "  P=" << m_kfP
                << "  conf=" << ConfidenceFactor ());
}

// PktsAcked  (override)
// 1. Accumulate acked bytes over one RTT window.
// 2. At each RTT boundary:
//    a. Update Welford RTT variance accumulator.
//    b. Run AdaptQR (Mod A) to adjust Q and R.
//    c. Compute per-RTT BW sample = ackedBytes / elapsed.
//    d. Run KalmanUpdate → m_kfBwe.
//    e. Write m_kfBwe into m_currentBW.
// 3. Update RTTmin with slow decay (replicated from base class).
// 4. Advance RTT boundary counter for Load Gauge.


void
TcpWestwoodAgileKalman::PktsAcked (Ptr<TcpSocketState> tcb,
                                    uint32_t             segmentsAcked,
                                    const Time&          rtt)
{
  if (!rtt.IsStrictlyPositive ())
    return;

  Time now = Simulator::Now ();

  m_ackedBytes += segmentsAcked * tcb->m_segmentSize;

  if (m_rttWinStart == Time::Min ())
    m_rttWinStart = now;

  if (m_minRttLocal != Time::Max () && m_rttMinDecay < 1.0)
    {
      double inflatedNs = static_cast<double> (m_minRttLocal.GetNanoSeconds ())
                          / m_rttMinDecay;
      m_minRttLocal = NanoSeconds (static_cast<uint64_t> (inflatedNs));
    }
  if (m_minRttLocal == Time::Max () || rtt < m_minRttLocal)
    {
      m_minRttLocal = rtt;
      NS_LOG_DEBUG ("RTTmin updated: " << m_minRttLocal.GetMilliSeconds () << " ms");
    }

  if (!m_minRttLocal.IsZero () && (now - m_rttWinStart) >= m_minRttLocal)
    {
      double elapsed = (now - m_rttWinStart).GetSeconds ();


      double rttSec = rtt.GetSeconds ();
      m_rttVarCount++;
      double delta  = rttSec - m_rttMean;
      m_rttMean    += delta / static_cast<double> (m_rttVarCount);
      double delta2 = rttSec - m_rttMean;
      m_rttM2      += delta * delta2;
      if (m_rttVarCount >= 2)
        m_rttVariance = m_rttM2 / static_cast<double> (m_rttVarCount - 1);

      AdaptQR ();

      if (elapsed > 0.0 && m_ackedBytes > 0)
        {
          double rawSample = static_cast<double> (m_ackedBytes) / elapsed;
          KalmanUpdate (rawSample);

          uint64_t bwBitsPerSec = static_cast<uint64_t> (
              std::max (m_kfBwe * 8.0, 0.0));
          m_currentBW = DataRate (bwBitsPerSec);

          NS_LOG_INFO ("KalmanBWE: sample=" << rawSample / 1e6
                       << " Mbps  filtered=" << m_kfBwe / 1e6
                       << " Mbps  conf=" << ConfidenceFactor ()
                       << "  Q=" << m_kfQ << "  R=" << m_kfR
                       << "  t=" << now.GetSeconds ());
        }

      m_ackedBytes  = 0;
      m_rttWinStart += m_minRttLocal;

      m_rttCountSinceCAEntry++;
      m_lastRttTimestamp += m_minRttLocal;
      NS_LOG_DEBUG ("RTT boundary count=" << m_rttCountSinceCAEntry);

    }


}


// Resets byte accumulator and RTT variance state on loss so pre-loss

uint32_t
TcpWestwoodAgileKalman::GetSsThresh (Ptr<const TcpSocketState> tcb,
                                      uint32_t                   bytesInFlight)
{
  m_ackedBytes  = 0;
  m_rttWinStart = Time::Min ();

  m_rttMean     = 0.0;
  m_rttM2       = 0.0;
  m_rttVarCount = 0;
  m_rttVariance = 0.0;

  return TcpWestwoodAgile::GetSsThresh (tcb, bytesInFlight);
}

// ─────────────────────────────────────────────────────────────────────────────
// UpdateLoadGauge  (override — Mod B)
//
// Confidence-guided Load Gauge threshold.
//
// Base class uses a fixed K = m_lgK 
//
//   confidence = P_ref / (P_ref + P)   ∈ (0, 1]
//   K_eff = round(m_lgK × (1 + (1 - confidence) × m_lgKScale))
//
// High confidence (low P) → K_eff ≈ m_lgK  
// Low  confidence (high P)→ K_eff >> m_lgK 
//


void
TcpWestwoodAgileKalman::UpdateLoadGauge (Ptr<TcpSocketState> tcb)
{
  if (m_rttCountSinceCAEntry < 2)
    return;

  if (m_minRttLocal == Time::Max () || m_minRttLocal.IsZero ())
    return;
  if (m_ssThreshAtCAEntry <= 0.0)
    return;
  if (m_lgK == 0)
    return;

  double rttMin   = m_minRttLocal.GetSeconds ();
  double segSize  = static_cast<double> (tcb->m_segmentSize);
  double cwndPkts = static_cast<double> (tcb->m_cWnd.Get ()) / segSize;

  double bwBytesPerSec = static_cast<double> (
      m_currentBW.Get ().GetBitRate ()) / 8.0;
  double re = (segSize > 0.0) ? (bwBytesPerSec / segSize) : 0.0;

  double ere       = ComputeERE ();
  double ereInPkts = (segSize > 0.0) ? (ere / segSize) : 0.0;
  if (ereInPkts > m_gamma * cwndPkts)
    {
      NS_LOG_INFO ("SuddenBWJump: ERE=" << ereInPkts
                   << " pkts > gamma×cwnd=" << (m_gamma * cwndPkts)
                   << "  t=" << Simulator::Now ().GetSeconds ());
      TriggerAgileProbing (tcb);
      return;
    }

  if (m_rttCountSinceCAEntry <= m_lastLgRttCount)
    return;
  m_lastLgRttCount = m_rttCountSinceCAEntry;

  double expectedRate  = cwndPkts / rttMin;
  double initialExpRate = (m_ssThreshAtCAEntry / segSize) / rttMin;
  double congBoundary  = m_beta * expectedRate
                       + (1.0 - m_beta) * initialExpRate;

  if (re > congBoundary)
    m_noCongestionCounter++;
  else if (m_noCongestionCounter > 0)
    m_noCongestionCounter--;

  // ── Mod B: confidence-scaled trigger 
  double confidence = ConfidenceFactor ();
  uint32_t kEff = static_cast<uint32_t> (
      std::round (static_cast<double> (m_lgK)
                  * (1.0 + (1.0 - confidence) * m_lgKScale)));

  NS_LOG_DEBUG ("LG-Kalman:"
                "  RE="       << re
                << "  congBnd=" << congBoundary
                << "  counter=" << m_noCongestionCounter
                << "  lgK="     << m_lgK
                << "  kEff="    << kEff
                << "  conf="    << confidence
                << "  P="       << m_kfP);

  if (m_noCongestionCounter > kEff)
    {
      NS_LOG_INFO ("LoadGauge(Kalman) triggered AgileProbing"
                   "  t="    << Simulator::Now ().GetSeconds ()
                   << "  counter=" << m_noCongestionCounter
                   << "  kEff="    << kEff
                   << "  conf="    << confidence);
      TriggerAgileProbing (tcb);
    }
}

} 