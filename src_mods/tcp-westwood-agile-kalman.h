#ifndef TCP_WESTWOOD_AGILE_KALMAN_H
#define TCP_WESTWOOD_AGILE_KALMAN_H

#include "tcp-westwood-agile.h"

namespace ns3 {

/**
 * \brief TCP Westwood Agile — Enhanced Kalman BWE with Adaptive Tuning
 *        and Confidence-Guided Load Gauge (Modifications A + B)
 *
 * Extends TcpWestwoodAgile (base paper) with three improvements:
 *
 * ── Mod 1: Kalman-filtered BWE ───────────────────────────────────────────
 *   Replaces Westwood+'s EWMA with a scalar Kalman filter.
 *   BWE samples are computed per-RTT (accumulated bytes / elapsed time)
 *   to match Westwood+'s sampling granularity and avoid per-ACK
 *   underestimation on high-BDP paths.
 *
 *   Equations:
 *     Predict:  P_pred = P + Q
 *     Gain:     K      = P_pred / (P_pred + R)
 *     Update:   bwe    = bwe + K × (sample - bwe)
 *               P      = (1 - K) × P_pred
 *
 * ── Mod A: Adaptive Q/R Tuning ───────────────────────────────────────────
 *   Fixed Q and R fail on dynamic paths — a path-stable Q is too slow to
 *   track sudden BW jumps; a responsive Q is too noisy on stable paths.
 *
 *   Solution: adjust Q each RTT window based on observed RTT variance.
 *     RTT stable   (var < lo_thresh) → Q = Q_min  (trust estimate)
 *     RTT volatile (var > hi_thresh) → Q = Q_max  (adapt fast)
 *     In between                     → Q scales linearly
 *
 *   R is adjusted inversely: low RTT variance → low R (trust samples more).
 *   This makes the Kalman filter self-tuning without manual parameter
 *   selection per scenario.
 *
 * ── Mod B: Confidence-Guided Load Gauge ──────────────────────────────────
 *   The Kalman error covariance P measures how confident the filter is in
 *   its current BWE estimate.  Low P = high confidence; high P = uncertain.
 *
 *   The base paper uses a fixed K (cwnd_pkts at CA entry) as the Load
 *   Gauge trigger threshold.  This is conservative on stable paths and
 *   too slow to react on uncertain paths.
 *
 *   Solution: scale the effective threshold K_eff by P-confidence:
 *     confidence = P_ref / (P_ref + P)   ∈ (0, 1]
 *     K_eff = round(m_lgK × (1 + (1 - confidence) × m_lgKScale))
 *
 *   High confidence (low P) → K_eff ≈ m_lgK   (trigger sooner)
 *   Low  confidence (high P) → K_eff > m_lgK   (wait for more evidence)
 *
 *   This directly couples BWE accuracy to probing aggressiveness — a novel
 *   connection not present in the base paper.
 *
 * Only PktsAcked(), GetSsThresh(), and UpdateLoadGauge() are overridden.
 * All Agile Probing, PNCD, and TriggerAgileProbing logic is inherited.
 */
class TcpWestwoodAgileKalman : public TcpWestwoodAgile
{
public:
  static TypeId GetTypeId (void);

  TcpWestwoodAgileKalman ();
  TcpWestwoodAgileKalman (const TcpWestwoodAgileKalman& sock);
  virtual ~TcpWestwoodAgileKalman ();

  virtual std::string           GetName () const override;
  virtual Ptr<TcpCongestionOps> Fork    () override;

  virtual void     PktsAcked   (Ptr<TcpSocketState> tcb,
                                 uint32_t            segmentsAcked,
                                 const Time&         rtt) override;

  virtual uint32_t GetSsThresh (Ptr<const TcpSocketState> tcb,
                                 uint32_t bytesInFlight) override;

protected:
  /**
   * Override UpdateLoadGauge to use confidence-scaled K threshold (Mod B).
   * Called from inherited IncreaseWindow during CA — no other changes needed.
   */
  virtual void UpdateLoadGauge (Ptr<TcpSocketState> tcb) override;

private:
  // ── Kalman core ───────────────────────────────────────────────────────────
  void   KalmanUpdate    (double rawSampleBytesPerSec);
  void   AdaptQR         ();           // Mod A: recompute Q and R from RTT variance
  double ConfidenceFactor () const;    // Mod B: P → confidence ∈ (0,1]

  // ── Kalman state ──────────────────────────────────────────────────────────
  double   m_kfBwe;          //!< Kalman BWE estimate (bytes/s)
  double   m_kfP;            //!< Error covariance — lower = more confident
  bool     m_kfInitialised;

  // ── RTT-window byte accumulator (per-RTT sampling) ────────────────────────
  uint32_t m_ackedBytes;
  Time     m_rttWinStart;

  // ── RTT variance tracker (Mod A) ──────────────────────────────────────────
  // Welford online algorithm: track mean and M2 (sum of squared deviations)
  // over a sliding window of the last m_rttVarWindow RTT samples.
  double   m_rttMean;        //!< Running mean of RTT samples (s)
  double   m_rttM2;          //!< Running sum of squared deviations
  uint32_t m_rttVarCount;    //!< Number of RTT samples seen
  double   m_rttVariance;    //!< Current RTT variance (s^2)

  // ── Active Q/R (updated each RTT by AdaptQR) ─────────────────────────────
  double   m_kfQ;            //!< Current process noise
  double   m_kfR;            //!< Current measurement noise

  // ── Tunable parameters (ns3 attributes) ──────────────────────────────────

  // Kalman base noise parameters
  double   m_kfQMin;         //!< Q floor — stable path (default 1e10)
  double   m_kfQMax;         //!< Q ceiling — volatile path (default 1e13)
  double   m_kfRMin;         //!< R floor (default 1e11)
  double   m_kfRMax;         //!< R ceiling (default 1e13)

  // Mod A: RTT variance thresholds for Q/R adaptation
  double   m_rttVarLo;       //!< Below this → use Q_min (default 1e-6 s^2)
  double   m_rttVarHi;       //!< Above this → use Q_max (default 1e-4 s^2)

  // Mod B: confidence-guided Load Gauge
  double   m_kfPRef;         //!< Reference P for confidence normalisation
                              //!< (set to m_kfR at bootstrap, default 1e12)
  double   m_lgKScale;       //!< Max K multiplier at zero confidence (default 2.0)
                              //!< K_eff = m_lgK × (1 + (1-conf) × m_lgKScale)
};

} // namespace ns3
#endif // TCP_WESTWOOD_AGILE_KALMAN_H