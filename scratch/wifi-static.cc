/*
 * Wireless (802.11g, Static Nodes) — TcpWestwoodAgileKalman
 * ns3-3.45 compatible
 *
 * KEY FIXES:
 *   1. FlowMonitor on STAs + sinks ONLY (never InstallAll) — prevents OOM crash
 *   2. FlowMonitor output = prefix+".flowmonitor" — Python parser expects this
 *   3. Tracing: files opened once in main, Connect callbacks scheduled separately
 *      No double-open, no missing prefix in filenames
 *   4. start_time=2.0s fixed, stagger=0.01s per flow (max 0.5s for 50 flows)
 *   5. Energy namespace: using ns3::energy:: for ns3-3.45
 */

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/energy-module.h"
#include "ns3/flow-monitor-helper.h"
#include "ns3/internet-module.h"
#include "ns3/ipv4-global-routing-helper.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/traffic-control-module.h"
#include "ns3/wifi-module.h"
#include "ns3/wifi-radio-energy-model-helper.h"

#include <cmath>
#include <fstream>
#include <map>
#include <string>

using namespace ns3;

// ns3-3.45: energy classes in ns3::energy sub-namespace
using ns3::energy::BasicEnergySource;
using ns3::BasicEnergySourceHelper;
using ns3::energy::EnergySourceContainer;
using ns3::energy::DeviceEnergyModelContainer;
using ns3::WifiRadioEnergyModelHelper;

NS_LOG_COMPONENT_DEFINE("WirelessAgileKalman");

// ── Trace state ───────────────────────────────────────────────────────────────
static std::map<uint32_t, bool>                     firstCwnd;
static std::map<uint32_t, bool>                     firstSshThr;
static std::map<uint32_t, bool>                     firstRtt;
static std::map<uint32_t, Ptr<OutputStreamWrapper>> cWndStream;
static std::map<uint32_t, Ptr<OutputStreamWrapper>> ssThreshStream;
static std::map<uint32_t, Ptr<OutputStreamWrapper>> rttStream;
static std::map<uint32_t, uint32_t>                 cWndValue;
static std::map<uint32_t, uint32_t>                 ssThreshValue;

static uint32_t GetNodeId(const std::string& ctx)
{
    auto n1 = ctx.find_first_of('/', 1);
    auto n2 = ctx.find_first_of('/', n1 + 1);
    return std::stoul(ctx.substr(n1 + 1, n2 - n1 - 1));
}

static void CwndTracer(std::string ctx, uint32_t o, uint32_t n)
{
    uint32_t id = GetNodeId(ctx);
    if (firstCwnd[id])
    {
        *cWndStream[id]->GetStream() << "0.0 " << o << "\n";
        firstCwnd[id] = false;
    }
    *cWndStream[id]->GetStream() << Simulator::Now().GetSeconds() << " " << n << "\n";
    cWndValue[id] = n;
    if (!firstSshThr[id])
        *ssThreshStream[id]->GetStream()
            << Simulator::Now().GetSeconds() << " " << ssThreshValue[id] << "\n";
}

static void SsThreshTracer(std::string ctx, uint32_t o, uint32_t n)
{
    uint32_t id = GetNodeId(ctx);
    if (firstSshThr[id])
    {
        *ssThreshStream[id]->GetStream() << "0.0 " << o << "\n";
        firstSshThr[id] = false;
    }
    *ssThreshStream[id]->GetStream() << Simulator::Now().GetSeconds() << " " << n << "\n";
    ssThreshValue[id] = n;
    if (!firstCwnd[id])
        *cWndStream[id]->GetStream()
            << Simulator::Now().GetSeconds() << " " << cWndValue[id] << "\n";
}

static void RttTracer(std::string ctx, Time o, Time n)
{
    uint32_t id = GetNodeId(ctx);
    if (firstRtt[id])
    {
        *rttStream[id]->GetStream() << "0.0 " << o.GetSeconds() << "\n";
        firstRtt[id] = false;
    }
    *rttStream[id]->GetStream() << Simulator::Now().GetSeconds() << " " << n.GetSeconds() << "\n";
}

// Called via Simulator::Schedule — files already open in global maps
static void ConnectCwnd(uint32_t nid)
{
    Config::Connect("/NodeList/" + std::to_string(nid) +
                    "/$ns3::TcpL4Protocol/SocketList/*/CongestionWindow",
                    MakeCallback(&CwndTracer));
}
static void ConnectSsThresh(uint32_t nid)
{
    Config::Connect("/NodeList/" + std::to_string(nid) +
                    "/$ns3::TcpL4Protocol/SocketList/*/SlowStartThreshold",
                    MakeCallback(&SsThreshTracer));
}
static void ConnectRtt(uint32_t nid)
{
    Config::Connect("/NodeList/" + std::to_string(nid) +
                    "/$ns3::TcpL4Protocol/SocketList/*/RTT",
                    MakeCallback(&RttTracer));
}

// ── Energy report ─────────────────────────────────────────────────────────────
static void WriteEnergyReport(const std::string&    fname,
                               NodeContainer         staSources,
                               EnergySourceContainer energySources,
                               double                initial_J)
{
    std::ofstream ofs(fname);
    ofs << "# nodeId  consumed_energy_J\n";
    for (uint32_t i = 0; i < staSources.GetN(); i++)
    {
        Ptr<BasicEnergySource> src =
            DynamicCast<BasicEnergySource>(energySources.Get(i));
        double consumed = initial_J - src->GetRemainingEnergy();
        ofs << staSources.Get(i)->GetId() << "  " << consumed << "\n";
    }
}

// ─────────────────────────────────────────────────────────────────────────────
int main(int argc, char* argv[])
{
    uint32_t    num_nodes      = 20;
    uint32_t    num_flows      = 10;
    uint32_t    pkt_per_sec    = 100;
    uint32_t    coverage_mult  = 1;
    double      tx_range       = 250.0;
    double      duration       = 30.0;
    std::string prefix         = "wireless-agile";
    uint32_t    run            = 0;
    uint32_t    mtu_bytes      = 1500;
    bool        tracing        = false;
    bool        flow_monitor   = true;
    std::string transport_prot = "TcpWestwoodAgileKalman";
    double      initial_energy = 100.0;

    CommandLine cmd(__FILE__);
    cmd.AddValue("num_nodes",      "Number of source STA nodes",               num_nodes);
    cmd.AddValue("num_flows",      "Number of active TCP flows (<=num_nodes)",  num_flows);
    cmd.AddValue("pkt_per_sec",    "Application packet rate (pkts/s)",         pkt_per_sec);
    cmd.AddValue("coverage_mult",  "Coverage multiplier k (side=k*tx_range)",  coverage_mult);
    cmd.AddValue("tx_range",       "802.11g Tx range in metres",               tx_range);
    cmd.AddValue("duration",       "Simulation duration (s)",                  duration);
    cmd.AddValue("prefix_name",    "Output file prefix",                       prefix);
    cmd.AddValue("run",            "RNG run index",                            run);
    cmd.AddValue("mtu",            "MTU in bytes",                             mtu_bytes);
    cmd.AddValue("tracing",        "Enable cwnd/ssthresh/rtt traces",          tracing);
    cmd.AddValue("flow_monitor",   "Enable FlowMonitor",                       flow_monitor);
    cmd.AddValue("transport_prot", "TCP variant",                              transport_prot);
    cmd.AddValue("initial_energy", "Initial energy per STA node (Joules)",     initial_energy);
    cmd.Parse(argc, argv);

    if (num_flows > num_nodes) num_flows = num_nodes;

    SeedManager::SetSeed(1);
    SeedManager::SetRun(run);

    // ── TCP ───────────────────────────────────────────────────────────────────
    std::string tcpVariant = "ns3::" + transport_prot;
    TypeId tcpTid;
    NS_ABORT_MSG_UNLESS(TypeId::LookupByNameFailSafe(tcpVariant, &tcpTid),
                        "TypeId " << tcpVariant << " not found");
    Config::SetDefault("ns3::TcpL4Protocol::SocketType",
                       TypeIdValue(TypeId::LookupByName(tcpVariant)));
    Config::SetDefault("ns3::TcpSocket::RcvBufSize",  UintegerValue(1 << 21));
    Config::SetDefault("ns3::TcpSocket::SndBufSize",  UintegerValue(1 << 21));
    Config::SetDefault("ns3::TcpSocketBase::Sack",    BooleanValue(true));

    uint32_t tcp_adu = mtu_bytes - 40 - 20;

    // ── Nodes ─────────────────────────────────────────────────────────────────
    NodeContainer apNode;    apNode.Create(1);
    NodeContainer gwNode;    gwNode.Create(1);
    NodeContainer staSrcs;   staSrcs.Create(num_nodes);
    NodeContainer sinkNodes; sinkNodes.Create(num_nodes);

    // ── 802.11g ───────────────────────────────────────────────────────────────
    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211g);
    wifi.SetRemoteStationManager("ns3::ConstantRateWifiManager",
                                 "DataMode",    StringValue("ErpOfdmRate54Mbps"),
                                 "ControlMode", StringValue("ErpOfdmRate6Mbps"));

    YansWifiChannelHelper wifiChannel;
    wifiChannel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel");
    wifiChannel.AddPropagationLoss("ns3::LogDistancePropagationLossModel",
                                   "Exponent",          DoubleValue(2.0),
                                   "ReferenceDistance",  DoubleValue(1.0),
                                   "ReferenceLoss",      DoubleValue(46.677));

    YansWifiPhyHelper wifiPhy;
    wifiPhy.SetChannel(wifiChannel.Create());
    wifiPhy.Set("TxPowerStart", DoubleValue(20.0));
    wifiPhy.Set("TxPowerEnd",   DoubleValue(20.0));

    WifiMacHelper wifiMac;
    Ssid ssid = Ssid("AgileKalmanNet");

    wifiMac.SetType("ns3::ApWifiMac", "Ssid", SsidValue(ssid));
    NetDeviceContainer apDev = wifi.Install(wifiPhy, wifiMac, apNode);

    wifiMac.SetType("ns3::StaWifiMac",
                    "Ssid",          SsidValue(ssid),
                    "ActiveProbing", BooleanValue(false));
    NetDeviceContainer staDev = wifi.Install(wifiPhy, wifiMac, staSrcs);

    // ── Mobility ──────────────────────────────────────────────────────────────
    double   side    = (double)coverage_mult * tx_range;
    uint32_t cols    = static_cast<uint32_t>(std::ceil(std::sqrt((double)num_nodes)));
    double   spacing = (cols > 1) ? (side / (double)(cols - 1)) : 1.0;

    MobilityHelper mobility;

    Ptr<ListPositionAllocator> apPos = CreateObject<ListPositionAllocator>();
    apPos->Add(Vector(side / 2.0, side / 2.0, 0.0));
    mobility.SetPositionAllocator(apPos);
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(apNode);

    Ptr<GridPositionAllocator> gridAlloc = CreateObject<GridPositionAllocator>();
    gridAlloc->SetMinX(0.0);
    gridAlloc->SetMinY(0.0);
    gridAlloc->SetDeltaX(spacing);
    gridAlloc->SetDeltaY(spacing);
    gridAlloc->SetN(cols);
    gridAlloc->SetLayoutType(GridPositionAllocator::ROW_FIRST);
    mobility.SetPositionAllocator(gridAlloc);
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(staSrcs);

    Ptr<ListPositionAllocator> wirePos = CreateObject<ListPositionAllocator>();
    wirePos->Add(Vector(0.0, 0.0, 0.0));
    for (uint32_t i = 0; i < num_nodes; i++)
        wirePos->Add(Vector(0.0, (double)(i + 1) * 10.0, 0.0));
    mobility.SetPositionAllocator(wirePos);
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    NodeContainer wireNodes;
    wireNodes.Add(gwNode);
    wireNodes.Add(sinkNodes);
    mobility.Install(wireNodes);

    // ── Internet stack ────────────────────────────────────────────────────────
    InternetStackHelper stack;
    stack.Install(apNode);
    stack.Install(gwNode);
    stack.Install(staSrcs);
    stack.Install(sinkNodes);

    // ── Wired backbone ────────────────────────────────────────────────────────
    PointToPointHelper p2p;
    p2p.SetDeviceAttribute("DataRate",  StringValue("1Gbps"));
    p2p.SetChannelAttribute("Delay",    StringValue("1ms"));

    NetDeviceContainer apGwDevs = p2p.Install(apNode.Get(0), gwNode.Get(0));

    std::vector<NetDeviceContainer> sinkDevs(num_nodes);
    for (uint32_t i = 0; i < num_nodes; i++)
        sinkDevs[i] = p2p.Install(gwNode.Get(0), sinkNodes.Get(i));

    // ── Addressing ────────────────────────────────────────────────────────────
    Ipv4AddressHelper addr;

    addr.SetBase("192.168.1.0", "255.255.255.0");
    addr.Assign(staDev);
    addr.Assign(apDev);

    addr.SetBase("10.0.0.0", "255.255.255.252");
    addr.Assign(apGwDevs);

    addr.SetBase("10.1.0.0", "255.255.255.252");
    Ipv4InterfaceContainer sinkIfaces;
    for (uint32_t i = 0; i < num_nodes; i++)
    {
        addr.NewNetwork();
        sinkIfaces.Add(addr.Assign(sinkDevs[i]).Get(1));
    }

    Ipv4GlobalRoutingHelper::PopulateRoutingTables();

    // ── Energy model ──────────────────────────────────────────────────────────
    BasicEnergySourceHelper energySrcHelper;
    energySrcHelper.Set("BasicEnergySourceInitialEnergyJ", DoubleValue(initial_energy));
    EnergySourceContainer energySources = energySrcHelper.Install(staSrcs);

    WifiRadioEnergyModelHelper radioEnergyHelper;
    radioEnergyHelper.Set("TxCurrentA",    DoubleValue(0.280));
    radioEnergyHelper.Set("RxCurrentA",    DoubleValue(0.120));
    radioEnergyHelper.Set("IdleCurrentA",  DoubleValue(0.012));
    radioEnergyHelper.Set("SleepCurrentA", DoubleValue(0.000033));
    DeviceEnergyModelContainer deviceModels =
        radioEnergyHelper.Install(staDev, energySources);

    // ── Applications ──────────────────────────────────────────────────────────
    const double   start_time = 2.0;
    const double   stop_time  = start_time + duration;
    const uint16_t port       = 50000;

    for (uint32_t i = 0; i < num_flows; i++)
    {
        double flow_start = start_time + i * 0.01;

        PacketSinkHelper sinkH("ns3::TcpSocketFactory",
                               InetSocketAddress(Ipv4Address::GetAny(), port + i));
        ApplicationContainer sinkApp = sinkH.Install(sinkNodes.Get(i));
        sinkApp.Start(Seconds(start_time));
        sinkApp.Stop(Seconds(stop_time + 1.0));

        Address sinkAddr(InetSocketAddress(sinkIfaces.GetAddress(i, 0), port + i));
        OnOffHelper src("ns3::TcpSocketFactory", sinkAddr);
        src.SetAttribute("PacketSize", UintegerValue(tcp_adu));
        src.SetAttribute("DataRate",
            DataRateValue(DataRate((uint64_t)(tcp_adu * 8) * (uint64_t)pkt_per_sec)));
        src.SetAttribute("OnTime",  StringValue("ns3::ConstantRandomVariable[Constant=1]"));
        src.SetAttribute("OffTime", StringValue("ns3::ConstantRandomVariable[Constant=0]"));

        ApplicationContainer srcApp = src.Install(staSrcs.Get(i));
        srcApp.Start(Seconds(flow_start));
        srcApp.Stop(Seconds(stop_time));
    }

    // ── Tracing ───────────────────────────────────────────────────────────────
    if (tracing)
    {
        AsciiTraceHelper ash;
        for (uint32_t i = 0; i < num_flows; i++)
        {
            uint32_t nid = staSrcs.Get(i)->GetId();

            firstCwnd[nid]   = true;
            firstSshThr[nid] = true;
            firstRtt[nid]    = true;

            std::string fs = "-flow" + std::to_string(i);

            // Open files here — callbacks just write into them
            cWndStream[nid]    = ash.CreateFileStream(prefix + fs + "-cwnd.data");
            ssThreshStream[nid]= ash.CreateFileStream(prefix + fs + "-ssth.data");
            rttStream[nid]     = ash.CreateFileStream(prefix + fs + "-rtt.data");

            // Connect after socket opens (0.05s after flow start)
            double t0 = start_time + i * 0.01 + 0.05;
            Simulator::Schedule(Seconds(t0), &ConnectCwnd,     nid);
            Simulator::Schedule(Seconds(t0), &ConnectSsThresh, nid);
            Simulator::Schedule(Seconds(t0), &ConnectRtt,      nid);
        }
    }

    // ── FlowMonitor — STAs and sinks ONLY ────────────────────────────────────
    // NEVER use InstallAll() — AP/GW forward all packets so monitoring them
    // multiplies FlowMonitor state by hop count → OOM with many nodes.
    FlowMonitorHelper fmHelper;
    Ptr<FlowMonitor> flowMon;
    if (flow_monitor)
    {
        NodeContainer monitored;
        monitored.Add(staSrcs);
        monitored.Add(sinkNodes);
        flowMon = fmHelper.Install(monitored);
    }

    Simulator::Stop(Seconds(stop_time + 2.0));
    Simulator::Run();

    WriteEnergyReport(prefix + "-energy.data", staSrcs, energySources, initial_energy);

    if (flow_monitor)
    {
        flowMon->CheckForLostPackets();
        // Extension must stay ".flowmonitor" — Python sweep parser expects this
        flowMon->SerializeToXmlFile(prefix + ".flowmonitor", true, true);
    }

    Simulator::Destroy();
    return 0;
}