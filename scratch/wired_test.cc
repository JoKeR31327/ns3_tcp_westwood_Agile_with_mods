/*
 * Wired Simulation for TcpWestwoodAgileKalman
 *
 * Topology: Dumbbell
 *
 *   src_0 ──┐                      ┌── sink_0
 *   src_1 ──┤                      ├── sink_1
 *    ...    ├── gw_left ── gw_right ┤   ...
 *   src_N ──┘                      └── sink_N
 *
 * Access links : 1 Gbps, 0.01 ms   (sources → left gateway)
 * Bottleneck   : configurable bw / delay  (left ↔ right gateway)
 * Sink links   : 1 Gbps, 0.01 ms   (right gateway → sinks)
 *
 * Varied parameters (all exposed as CLI args for Python driver):
 *   --num_nodes       : total nodes (sources = sinks = num_nodes/2)
 *   --num_flows       : number of concurrent TCP flows
 *   --pkt_per_sec     : application-layer sending rate (pkts/s)
 *   --coverage        : coverage multiplier k  (bottleneck delay = k * base_delay)
 *                       maps to the "coverage area" axis in the paper
 *   --bandwidth       : bottleneck link bandwidth
 *   --delay           : base bottleneck one-way delay
 *   --error_p         : bottleneck packet error rate
 *   --duration        : simulation duration (s)
 *   --prefix_name     : output file prefix
 *   --run             : RNG run index
 *
 * Metrics collected:
 *   - Throughput, E2E delay, PDR, packet drop ratio  → FlowMonitor XML
 *   - cwnd, ssthresh, RTT, RTO traces (if --tracing=true)
 *
 * Energy: wired nodes have no energy model; energy column will be 0
 * in the post-processing script.
 */

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/flow-monitor-helper.h"
#include "ns3/internet-module.h"
#include "ns3/ipv4-global-routing-helper.h"
#include "ns3/network-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/traffic-control-module.h"
#include "ns3/tcp-header.h"
#include "ns3/error-model.h"

#include <fstream>
#include <string>
#include <map>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("WiredAgileKalman");

// ── Trace state ───────────────────────────────────────────────────────────────
static std::map<uint32_t, bool>                        firstCwnd;
static std::map<uint32_t, bool>                        firstSshThr;
static std::map<uint32_t, bool>                        firstRtt;
static std::map<uint32_t, Ptr<OutputStreamWrapper>>    cWndStream;
static std::map<uint32_t, Ptr<OutputStreamWrapper>>    ssThreshStream;
static std::map<uint32_t, Ptr<OutputStreamWrapper>>    rttStream;
static std::map<uint32_t, uint32_t>                    cWndValue;
static std::map<uint32_t, uint32_t>                    ssThreshValue;

static uint32_t
GetNodeId(std::string ctx)
{
    auto n1 = ctx.find_first_of('/', 1);
    auto n2 = ctx.find_first_of('/', n1 + 1);
    return std::stoul(ctx.substr(n1 + 1, n2 - n1 - 1));
}

static void CwndTracer(std::string ctx, uint32_t o, uint32_t n)
{
    uint32_t id = GetNodeId(ctx);
    if (firstCwnd[id]) { *cWndStream[id]->GetStream() << "0.0 " << o << "\n"; firstCwnd[id] = false; }
    *cWndStream[id]->GetStream() << Simulator::Now().GetSeconds() << " " << n << "\n";
    cWndValue[id] = n;
    if (!firstSshThr[id])
        *ssThreshStream[id]->GetStream() << Simulator::Now().GetSeconds() << " " << ssThreshValue[id] << "\n";
}

static void SsThreshTracer(std::string ctx, uint32_t o, uint32_t n)
{
    uint32_t id = GetNodeId(ctx);
    if (firstSshThr[id]) { *ssThreshStream[id]->GetStream() << "0.0 " << o << "\n"; firstSshThr[id] = false; }
    *ssThreshStream[id]->GetStream() << Simulator::Now().GetSeconds() << " " << n << "\n";
    ssThreshValue[id] = n;
    if (!firstCwnd[id])
        *cWndStream[id]->GetStream() << Simulator::Now().GetSeconds() << " " << cWndValue[id] << "\n";
}

static void RttTracer(std::string ctx, Time o, Time n)
{
    uint32_t id = GetNodeId(ctx);
    if (firstRtt[id]) { *rttStream[id]->GetStream() << "0.0 " << o.GetSeconds() << "\n"; firstRtt[id] = false; }
    *rttStream[id]->GetStream() << Simulator::Now().GetSeconds() << " " << n.GetSeconds() << "\n";
}

static void TraceCwnd(std::string fname, uint32_t nodeId)
{
    AsciiTraceHelper ah;
    cWndStream[nodeId] = ah.CreateFileStream(fname);
    Config::Connect("/NodeList/" + std::to_string(nodeId) +
                    "/$ns3::TcpL4Protocol/SocketList/0/CongestionWindow",
                    MakeCallback(&CwndTracer));
}
static void TraceSsThresh(std::string fname, uint32_t nodeId)
{
    AsciiTraceHelper ah;
    ssThreshStream[nodeId] = ah.CreateFileStream(fname);
    Config::Connect("/NodeList/" + std::to_string(nodeId) +
                    "/$ns3::TcpL4Protocol/SocketList/0/SlowStartThreshold",
                    MakeCallback(&SsThreshTracer));
}
static void TraceRtt(std::string fname, uint32_t nodeId)
{
    AsciiTraceHelper ah;
    rttStream[nodeId] = ah.CreateFileStream(fname);
    Config::Connect("/NodeList/" + std::to_string(nodeId) +
                    "/$ns3::TcpL4Protocol/SocketList/0/RTT",
                    MakeCallback(&RttTracer));
}

// ─────────────────────────────────────────────────────────────────────────────
int
main(int argc, char* argv[])
{
    // ── Defaults ──────────────────────────────────────────────────────────────
    uint32_t    num_nodes     = 20;
    uint32_t    num_flows     = 10;
    uint32_t    pkt_per_sec   = 100;
    uint32_t    coverage      = 1;       // bottleneck delay multiplier
    std::string bandwidth     = "100Mbps";
    std::string base_delay    = "50ms";
    double      error_p       = 0.001;
    double      duration      = 100.0;
    std::string prefix        = "wired-agile";
    uint32_t    run           = 0;
    uint32_t    mtu_bytes     = 1500;
    bool        tracing       = false;
    bool        flow_monitor  = true;
    std::string queue_disc    = "ns3::PfifoFastQueueDisc";
    std::string transport_prot = "TcpWestwoodAgileKalman";

    CommandLine cmd(__FILE__);
    cmd.AddValue("num_nodes",      "Total number of source/sink node pairs",  num_nodes);
    cmd.AddValue("num_flows",      "Number of concurrent TCP flows",           num_flows);
    cmd.AddValue("pkt_per_sec",    "Application sending rate (packets/s)",     pkt_per_sec);
    cmd.AddValue("coverage",       "Bottleneck delay multiplier (coverage axis)", coverage);
    cmd.AddValue("bandwidth",      "Bottleneck link bandwidth",                bandwidth);
    cmd.AddValue("base_delay",     "Base bottleneck one-way delay",            base_delay);
    cmd.AddValue("error_p",        "Bottleneck packet error rate",             error_p);
    cmd.AddValue("duration",       "Simulation duration (s)",                  duration);
    cmd.AddValue("prefix_name",    "Output file prefix",                       prefix);
    cmd.AddValue("run",            "RNG run index",                            run);
    cmd.AddValue("mtu",            "MTU in bytes",                             mtu_bytes);
    cmd.AddValue("tracing",        "Enable cwnd/ssthresh/rtt traces",          tracing);
    cmd.AddValue("flow_monitor",   "Enable FlowMonitor",                       flow_monitor);
    cmd.AddValue("queue_disc",     "Queue disc type",                          queue_disc);
    cmd.AddValue("transport_prot", "TCP variant",                              transport_prot);
    cmd.Parse(argc, argv);

    // Clamp flows to available nodes
    if (num_flows > num_nodes) num_flows = num_nodes;

    SeedManager::SetSeed(1);
    SeedManager::SetRun(run);

    // ── TCP configuration ─────────────────────────────────────────────────────
    std::string tcpVariant = "ns3::" + transport_prot;
    TypeId tcpTid;
    NS_ABORT_MSG_UNLESS(TypeId::LookupByNameFailSafe(tcpVariant, &tcpTid),
                        "TypeId " << tcpVariant << " not found");

    Config::SetDefault("ns3::TcpL4Protocol::SocketType",
                       TypeIdValue(TypeId::LookupByName(tcpVariant)));
    Config::SetDefault("ns3::TcpSocket::RcvBufSize",    UintegerValue(1 << 21));
    Config::SetDefault("ns3::TcpSocket::SndBufSize",    UintegerValue(1 << 21));
    Config::SetDefault("ns3::TcpSocketBase::Sack",      BooleanValue(true));

    // ── ADU size ──────────────────────────────────────────────────────────────
    uint32_t tcp_adu = mtu_bytes - 20 - 20 - 20; // IP + TCP + margin

    // ── Scale bottleneck delay by coverage multiplier ─────────────────────────
    // Parse base_delay string into ms, multiply, rebuild string
    // Accepted format: "<number>ms"
    double base_delay_ms = 50.0;
    {
        std::string tmp = base_delay;
        if (tmp.size() > 2 && tmp.substr(tmp.size()-2) == "ms")
            base_delay_ms = std::stod(tmp.substr(0, tmp.size()-2));
    }
    double scaled_delay_ms = base_delay_ms * coverage;
    std::string scaled_delay = std::to_string((int)scaled_delay_ms) + "ms";

    // ── Nodes ─────────────────────────────────────────────────────────────────
    NodeContainer gw;    gw.Create(2);       // left and right gateway
    NodeContainer srcs;  srcs.Create(num_nodes);
    NodeContainer snks;  snks.Create(num_nodes);

    // ── Error model ───────────────────────────────────────────────────────────
    Ptr<UniformRandomVariable> uv = CreateObject<UniformRandomVariable>();
    uv->SetStream(50);
    Ptr<RateErrorModel> em = CreateObject<RateErrorModel>();
    em->SetRandomVariable(uv);
    em->SetUnit(RateErrorModel::ERROR_UNIT_PACKET);
    em->SetRate(error_p);

    // ── Links ─────────────────────────────────────────────────────────────────
    PointToPointHelper accessLink;
    accessLink.SetDeviceAttribute("DataRate",   StringValue("1Gbps"));
    accessLink.SetChannelAttribute("Delay",     StringValue("0.01ms"));

    PointToPointHelper bottleneck;
    bottleneck.SetDeviceAttribute("DataRate",   StringValue(bandwidth));
    bottleneck.SetChannelAttribute("Delay",     StringValue(scaled_delay));
    bottleneck.SetDeviceAttribute("ReceiveErrorModel", PointerValue(em));

    // ── Internet stack ────────────────────────────────────────────────────────
    InternetStackHelper stack;
    stack.InstallAll();

    // ── Queue disciplines ─────────────────────────────────────────────────────
    TrafficControlHelper tchPfifo;
    tchPfifo.SetRootQueueDisc("ns3::PfifoFastQueueDisc");

    // ── Queue size based on BDP ───────────────────────────────────────────────
    DataRate   bottle_b(bandwidth);
    Time       bottle_d = MilliSeconds((uint64_t)scaled_delay_ms);
    Time       access_d = MicroSeconds(10);
    uint32_t   bdp_size = static_cast<uint32_t>(
        (bottle_b.GetBitRate() / 8) * (bottle_d + access_d).GetSeconds() * 2);
    Config::SetDefault("ns3::PfifoFastQueueDisc::MaxSize",
                       QueueSizeValue(QueueSize(QueueSizeUnit::PACKETS,
                                                std::max(bdp_size / mtu_bytes, (uint32_t)10))));

    // ── Install bottleneck link ───────────────────────────────────────────────
    Ipv4AddressHelper addr;
    addr.SetBase("10.1.0.0", "255.255.255.0");

    NetDeviceContainer bottleneckDevs = bottleneck.Install(gw.Get(0), gw.Get(1));
    tchPfifo.Install(bottleneckDevs);
    addr.NewNetwork();
    addr.Assign(bottleneckDevs);

    // ── Install access links ──────────────────────────────────────────────────
    Ipv4InterfaceContainer sinkIfaces;

    for (uint32_t i = 0; i < num_nodes; i++)
    {
        // source → left gw
        NetDeviceContainer srcDev = accessLink.Install(srcs.Get(i), gw.Get(0));
        tchPfifo.Install(srcDev);
        addr.NewNetwork();
        addr.Assign(srcDev);

        // right gw → sink
        NetDeviceContainer snkDev = accessLink.Install(gw.Get(1), snks.Get(i));
        tchPfifo.Install(snkDev);
        addr.NewNetwork();
        Ipv4InterfaceContainer ifaces = addr.Assign(snkDev);
        sinkIfaces.Add(ifaces.Get(1));
    }

    Ipv4GlobalRoutingHelper::PopulateRoutingTables();

    // ── Applications ──────────────────────────────────────────────────────────
    // Compute per-flow sending interval from pkt_per_sec
    double   pkt_interval_s = 1.0 / pkt_per_sec;
    uint16_t port           = 50000;
    double   start_time     = 0.1;
    double   stop_time      = start_time + duration;

    for (uint32_t i = 0; i < num_flows; i++)
    {
        // Sink
        Address sinkAddr(InetSocketAddress(sinkIfaces.GetAddress(i, 0), port));
        PacketSinkHelper sinkH("ns3::TcpSocketFactory",
                               InetSocketAddress(Ipv4Address::GetAny(), port));
        ApplicationContainer sinkApp = sinkH.Install(snks.Get(i));
        sinkApp.Start(Seconds(start_time));
        sinkApp.Stop(Seconds(stop_time));

        // Source — OnOff at fixed rate to honour pkt_per_sec
        OnOffHelper src("ns3::TcpSocketFactory", sinkAddr);
        src.SetAttribute("PacketSize",   UintegerValue(tcp_adu));
        src.SetAttribute("DataRate",
                         DataRateValue(DataRate((uint64_t)(tcp_adu * 8) * pkt_per_sec)));
        src.SetAttribute("OnTime",       StringValue("ns3::ConstantRandomVariable[Constant=1]"));
        src.SetAttribute("OffTime",      StringValue("ns3::ConstantRandomVariable[Constant=0]"));

        ApplicationContainer srcApp = src.Install(srcs.Get(i));
        // Stagger flow starts slightly to avoid synchronisation
        srcApp.Start(Seconds(start_time + i * 0.01));
        srcApp.Stop(Seconds(stop_time - 1.0));
    }

    // ── Tracing ───────────────────────────────────────────────────────────────
    if (tracing)
    {
        for (uint32_t i = 0; i < num_flows; i++)
        {
            uint32_t nid = srcs.Get(i)->GetId();
            firstCwnd[nid]   = true;
            firstSshThr[nid] = true;
            firstRtt[nid]    = true;

            std::string fs = (num_flows > 1) ? ("-flow" + std::to_string(i)) : "";
            Simulator::Schedule(Seconds(start_time + i * 0.01 + 1e-5),
                                &TraceCwnd,     prefix + fs + "-cwnd.data",   nid);
            Simulator::Schedule(Seconds(start_time + i * 0.01 + 1e-5),
                                &TraceSsThresh, prefix + fs + "-ssth.data",   nid);
            Simulator::Schedule(Seconds(start_time + i * 0.01 + 1e-5),
                                &TraceRtt,      prefix + fs + "-rtt.data",    nid);
        }
    }

    // ── FlowMonitor ───────────────────────────────────────────────────────────
    FlowMonitorHelper fmHelper;
    Ptr<FlowMonitor> flowMon;
    if (flow_monitor)
    {
        flowMon = fmHelper.InstallAll();
    }

    Simulator::Stop(Seconds(stop_time + 1.0));
    Simulator::Run();

    if (flow_monitor)
    {
        flowMon->CheckForLostPackets();
        flowMon->SerializeToXmlFile(prefix + ".flowmonitor", true, true);
    }

    Simulator::Destroy();
    return 0;
}