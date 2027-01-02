/* fpv_mesh2.cpp - drone mesh, phase 2 (docs/MESH.md sections 5 and 12).
 *
 * Phase 1 (fpv_mesh) plus sync without a fixed master: stratum, relayed
 * beacons, master takeover and cluster merge. Up to 7 nodes (node 0 =
 * ground, 1..6 = drones), each with two adapters (2.4 + 5 GHz); every node
 * takes its turn in every slot, every frame goes out on both bands.
 *
 *   fpv_mesh2 ground [options]          node 0, 2 adapters
 *   fpv_mesh2 air --node 1 [options]    drone 1, 2 adapters
 *   fpv_mesh2 air --node 2 [options]    ...
 *
 *   node k    TUN fpv0 10.5.0.(1+k)/24     (ground 10.5.0.1, drone 1 10.5.0.2, ...)
 *   drone     video udp :5600 in -> sent to the sink (--sink, default node 0)
 *             /dev/ttyS4 115200 (PPRZLINK) -> every node in direct range
 *   ground    video of node k -> udp 5600+k
 *             telemetry of every drone -> udp 4242, uplink <- udp :4243 (to all)
 *
 * Time grid (as phase 1): every slot (--slot-ms 20) has one turn per node,
 *
 *      | guard | node 0 | gap | node 1 | gap | ... | node N-1 | gap | guard |
 *
 * Sync (phase 2)
 *  - Every beacon carries the sender's master id and stratum: 0 = master,
 *    1 = hears the master, 2 = hears a stratum-1 node, 3 = hears a stratum-2
 *    node (max: a stratum-3 node follows but is nobody's parent), 7 =
 *    holdover (lost its parent, hops on its last fit). Nodes of stratum 0..2
 *    add their sync marker to every frame.
 *  - Each node picks as parent the usable neighbour (stratum 0..2, beacon in
 *    the last 5 slots) with the lowest master id, then the lowest stratum;
 *    it fits its clock to that parent's markers only and becomes stratum + 1.
 *    A drone out of the master's range therefore locks through a neighbour.
 *  - Lowest id leads. A node that follows a master with a higher id than its
 *    own takes over after 10 + 5 x id slots, keeping the slot count and
 *    epoch, so nobody re-syncs (e.g. the ground coming back, node 0).
 *  - Lost parent: no usable neighbour for 10 slots -> holdover (stratum 7,
 *    keeps hopping and sending); after 5 x id more slots without one it
 *    declares itself master, again keeping the clock.
 *  - Cold start: a node listens for (channels x 2 rounds x slot) + 5 x id
 *    slots; if it hears no mesh it starts one (new epoch).
 *  - Two clusters: a node that hears a beacon whose master id is lower than
 *    its own master's switches to it (one clock snap); its cluster follows.
 *  - Still phase 1 for traffic: frames to everyone or to one node in direct
 *    range, no relaying (via 0xff, ttl 0) yet: phase 3/4.
 *
 * All nodes must agree on --nodes --channels0 --channels1 --seed(0/1)
 * --slot-ms --guard-us --gap-us (the defaults do).
 *
 * Frame (v2): radiotap | 802.11 (SA = mesh SA of the band) |
 *   'F' type len16 sess16 seq32 src dst via ttl flags | payload |
 *   [HopSyncMarker on every frame from a node of stratum 0..2]
 *   type: 'B' beacon, 'H' video, 'T' IP, 'M' telemetry (PPRZ)
 *   flags: bit 0 = band of this copy, bits 1-3 = sender stratum
 *   beacon payload: master id, stratum. Same air format as fpv_mesh, but
 *   do not mix fpv_mesh and fpv_mesh2 nodes. */
#include <arpa/inet.h>
#include <netinet/in.h>
#include <fcntl.h>
#include <linux/if.h>
#include <linux/if_tun.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <libusb.h>

#include "DeviceSession.h"
#include "HopSchedule.h"
#include "IRadio.h"
#include "RadiotapBuilder.h"
#include "RxPacket.h"
#include "SignalStop.h"
#include "SweepSpec.h"
#include "UsbOpen.h"
#include "WiFiDriver.h"
#include "env_config.h"
#include "logger.h"

/* ======================================================================== */
/* shared                                                                   */
/* ======================================================================== */
namespace fhss {

static constexpr int kLinks = 2;
static constexpr size_t kHdr80211 = 24;
static constexpr size_t kLinkHdr = 15; /* 'F' type len16 sess16 seq32 src dst via ttl flags */
static constexpr int kMaxNodes = 8;
static constexpr uint8_t kAll = 0xff;
static constexpr size_t kMaxPayload = 3800;
static const char *const kDefaultChannels[kLinks] = {"1,6,11", "149,153,157,161"};
static const char *const kBandName[kLinks] = {"2.4 GHz", "5 GHz"};

/* One SA per band for the whole mesh (..d6:4k): every node hears every
 * node. Distinct from the earlier programs, whose frame format differs. */
inline void mesh_sa(int link, uint8_t sa[6]) {
  static constexpr uint8_t base[5] = {0x57, 0x42, 0x75, 0x05, 0xd6};
  std::memcpy(sa, base, 5);
  sa[5] = static_cast<uint8_t>(0x40 + link);
}

inline long long steady_us() {
  /* Monotonic us, offset by ~31 years. The follower's clock fit is
   * "local now - peer's elapsed time" and 0 means "no fit yet"; with the raw
   * monotonic clock (= time since boot) that goes negative when the peer has
   * been running longer than this host has been up (e.g. ground started, then
   * the drone powered on), and the follower never hopped. */
  constexpr long long kOffsetUs = 1000000000000000LL;
  return std::chrono::duration_cast<std::chrono::microseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
             .count() +
         kOffsetUs;
}

/* The first FastRetune to each channel is cold (~45 ms on Jaguar1). Visit
 * every channel once before the slot clock starts. Ends on `park`. */
inline void prewarm(IRadio *radio, const std::vector<int> &channels, int park) {
  for (int ch : channels)
    radio->FastRetune(static_cast<uint8_t>(ch), true);
  radio->FastRetune(static_cast<uint8_t>(park), true);
}

inline FILE *open_trace(const std::string &path, const char *header) {
  if (path.empty())
    return nullptr;
  FILE *f = std::fopen(path.c_str(), "w");
  if (!f)
    throw std::runtime_error("cannot open --trace file " + path);
  std::setvbuf(f, nullptr, _IOFBF, 1 << 16);
  std::fprintf(f, "%s\n", header);
  return f;
}

/* --trace run12 -> run12_link0.csv / run12_link1.csv / run12_pkts.csv */
inline std::string trace_name(const std::string &base, const std::string &suffix) {
  if (base.empty())
    return base;
  std::string stem = base;
  if (stem.size() > 4 && stem.compare(stem.size() - 4, 4, ".csv") == 0)
    stem.resize(stem.size() - 4);
  return stem + "_" + suffix + ".csv";
}

struct Options {
  bool ground = false;        /* role: only changes defaults */
  std::vector<int> channels[kLinks];
  std::string seed[kLinks];   /* hex; empty = sequential (public) order */
  std::string usb[kLinks];    /* "BUS:PORT" (lsusb -t), empty = auto */
  int nodes = 7;              /* nodes in the mesh, ids 0..nodes-1 */
  int node = -1;              /* this node's id */
  int sink = 0;               /* video goes to this node */
  long slot_ms = 20;
  std::string rate = "MCS3";
  long guard_us = 2500;       /* nobody transmits this close to a slot edge */
  long gap_us = 1000;         /* between turns */
  long lead_us = 1000;        /* followers: run the fitted clock this far ahead */
  int video_in = -1;          /* udp port to read video from, 0 = off */
  std::string video_host = "127.0.0.1";
  int video_out = 5600;       /* video of node k -> video_host:(video_out+k), 0 = off */
  std::string telem_host = "127.0.0.1";
  int telem_out = -1;         /* other nodes' telemetry -> udp, 0 = off */
  int telem_in = -1;          /* udp port; its datagrams are sent to every node, 0 = off */
  std::string vid, pid;
  bool verbose = false;
  bool stbc = true;
  bool sgi = true;
  std::string trace;
  std::string tun = "fpv0";
  std::string tun_addr;
  int tun_mtu = 1400;
  std::string serial;                /* default: drone /dev/ttyS4, ground off */
  int baud = 115200;
  bool pprz = true;                  /* cut serial telemetry on PPRZ frames */
};

/* Turn of node `id` inside a slot: phase [start, end). */
struct Window {
  long start, end;
};
inline long turn_us(const Options &o) {
  return (o.slot_ms * 1000 - 2 * o.guard_us - o.nodes * o.gap_us) / o.nodes;
}
inline Window window(const Options &o, int id) {
  const long w = turn_us(o);
  const long s = o.guard_us + id * (w + o.gap_us);
  return {s, s + w};
}

inline void usage(bool ground) {
  fprintf(stderr,
          "usage: fpv_mesh2 %s [options]\n"
          "  --node K          this node's id, 0..nodes-1 (ground default 0, air required)\n"
          "  --nodes N         nodes in the mesh, 2..8 (default 7: ground + 6 drones)\n"
          "  --sink K          node that receives the video (default 0)\n"
          "  --channels0 LIST  link 0 hopset (default 1,6,11, 2.4 GHz)\n"
          "  --channels1 LIST  link 1 hopset (default 149,153,157,161, 5 GHz)\n"
          "  --seed HEX        shared secret for both links (default: sequential hop)\n"
          "  --seed0/--seed1   per-link secret, overrides --seed\n"
          "  --usb0 BUS:PORT   link 0 adapter, as lsusb -t (default: first found)\n"
          "  --usb1 BUS:PORT   link 1 adapter (default: second found)\n"
          "  --slot-ms N       dwell per channel in ms (default 20)\n"
          "  --guard-us N      no TX within N us of a slot edge (default 2500)\n"
          "  --gap-us N        gap between turns (default 1000)\n"
          "  --lead-us N       followers run the fitted clock N us early (default 1000)\n"
          "  --video-in PORT   udp port to read video from (air default 5600, ground 0 = off)\n"
          "  --video-out H:P   video of node k to H:(P+k) (default 127.0.0.1:5600)\n"
          "  --telem-out H:P   telemetry of the other nodes to H:P (ground default\n"
          "                    127.0.0.1:4242, air default off)\n"
          "  --telem-in PORT   udp port; each datagram goes to every node (ground\n"
          "                    default 4243, air default off)\n"
          "  --serial DEV      telemetry serial port (air default /dev/ttyS4, ground off)\n"
          "  --baud N          its speed (default 115200)\n"
          "  --telem-raw       send serial bytes as they come (default: whole\n"
          "                    PPRZLINK frames, STX 0x99, per radio packet)\n"
          "  --tun NAME        TUN interface for the IP link (default fpv0; off = none)\n"
          "  --tun-addr CIDR   its address (default 10.5.0.(1+node)/24)\n"
          "  --tun-mtu N       its MTU (default 1400)\n"
          "  --rate SPEC       on-air rate, both links (default MCS3)\n"
          "  --no-stbc         send without STBC (default: STBC on MCS0-7)\n"
          "  --no-sgi          send with the long guard interval (default: short GI)\n"
          "  --vid/--pid 0xNNNN  only adapters with this id (default: 0b05:17d2, 0bda:8812)\n"
          "  --trace FILE      FILE_link0.csv, FILE_link1.csv (per slot), FILE_pkts.csv\n"
          "                    (per packet), FILE_nbr.csv (per neighbour, per second)\n"
          "  -v                per-second stats on stderr\n",
          ground ? "ground" : "air");
}

inline Options parse_args(int argc, char **argv, bool ground) {
  Options o;
  o.ground = ground;
  std::string seed_both;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc)
        throw std::invalid_argument(a + " needs a value");
      return argv[++i];
    };
    auto host_port = [&](std::string &h, int &p) {
      const std::string s = next();
      const auto c = s.rfind(':');
      if (c == std::string::npos)
        throw std::invalid_argument(a + " wants host:port");
      h = s.substr(0, c);
      p = std::atoi(s.c_str() + c + 1);
    };
    if (a == "--channels0" || a == "--channels1") {
      const std::string s = next();
      o.channels[a.back() - '0'] = devourer::parse_sweep_spec(s.c_str());
    } else if (a == "--seed") {
      seed_both = next();
    } else if (a == "--seed0" || a == "--seed1") {
      o.seed[a.back() - '0'] = next();
    } else if (a == "--usb0" || a == "--usb1") {
      const std::string s = next();
      if (s.find(':') == std::string::npos)
        throw std::invalid_argument(a + " wants BUS:PORT, e.g. 1:2.1 (lsusb -t)");
      o.usb[a.back() - '0'] = s;
    } else if (a == "--node") {
      o.node = std::atoi(next().c_str());
    } else if (a == "--nodes") {
      o.nodes = std::atoi(next().c_str());
    } else if (a == "--sink") {
      o.sink = std::atoi(next().c_str());
    } else if (a == "--slot-ms") {
      o.slot_ms = std::strtol(next().c_str(), nullptr, 0);
    } else if (a == "--rate") {
      o.rate = next();
    } else if (a == "--guard-us") {
      o.guard_us = std::strtol(next().c_str(), nullptr, 0);
    } else if (a == "--gap-us") {
      o.gap_us = std::strtol(next().c_str(), nullptr, 0);
    } else if (a == "--lead-us") {
      o.lead_us = std::strtol(next().c_str(), nullptr, 0);
    } else if (a == "--video-in") {
      o.video_in = std::atoi(next().c_str());
    } else if (a == "--video-out") {
      host_port(o.video_host, o.video_out);
    } else if (a == "--telem-out") {
      host_port(o.telem_host, o.telem_out);
    } else if (a == "--telem-in") {
      o.telem_in = std::atoi(next().c_str());
    } else if (a == "--serial") {
      o.serial = next();
    } else if (a == "--baud") {
      o.baud = std::atoi(next().c_str());
    } else if (a == "--telem-raw") {
      o.pprz = false;
    } else if (a == "--vid") {
      o.vid = next();
    } else if (a == "--pid") {
      o.pid = next();
    } else if (a == "--no-stbc") {
      o.stbc = false;
    } else if (a == "--no-sgi") {
      o.sgi = false;
    } else if (a == "-v") {
      o.verbose = true;
    } else if (a == "--trace") {
      o.trace = next();
    } else if (a == "--tun") {
      o.tun = next();
    } else if (a == "--tun-addr") {
      o.tun_addr = next();
    } else if (a == "--tun-mtu") {
      o.tun_mtu = std::atoi(next().c_str());
    } else if (a == "-h" || a == "--help") {
      usage(ground);
      std::exit(0);
    } else {
      usage(ground);
      throw std::invalid_argument("unknown option " + a);
    }
  }
  for (int k = 0; k < kLinks; ++k) {
    if (o.channels[k].empty())
      o.channels[k] = devourer::parse_sweep_spec(kDefaultChannels[k]);
    if (o.channels[k].empty())
      throw std::invalid_argument("empty --channels" + std::to_string(k));
    if (o.seed[k].empty())
      o.seed[k] = seed_both;
  }
  /* role defaults */
  if (o.node < 0) {
    if (!ground)
      throw std::invalid_argument("air needs --node K (1..nodes-1)");
    o.node = 0;
  }
  if (o.video_in < 0)
    o.video_in = ground ? 0 : 5600;
  if (o.telem_out < 0)
    o.telem_out = ground ? 4242 : 0;
  if (o.telem_in < 0)
    o.telem_in = ground ? 4243 : 0;
  if (o.serial.empty())
    o.serial = ground ? "off" : "/dev/ttyS4";

  if (o.nodes < 2 || o.nodes > kMaxNodes)
    throw std::invalid_argument("--nodes must be 2..8");
  if (o.node < 0 || o.node >= o.nodes)
    throw std::invalid_argument("--node must be 0..nodes-1");
  if (o.sink < 0 || o.sink >= o.nodes)
    throw std::invalid_argument("--sink must be 0..nodes-1");
  if (o.usb[0] == o.usb[1] && !o.usb[0].empty())
    throw std::invalid_argument("--usb0 and --usb1 name the same adapter");
  if (o.tun_addr.empty())
    o.tun_addr = "10.5.0." + std::to_string(1 + o.node) + "/24";
  if (o.tun_mtu < 576 || o.tun_mtu > static_cast<int>(kMaxPayload))
    throw std::invalid_argument("--tun-mtu must be 576..3800");
  {
    static const int kBauds[] = {9600, 19200, 38400, 57600, 115200, 230400,
                                 460800, 500000, 921600, 1000000, 1500000};
    bool ok = false;
    for (int b : kBauds)
      ok = ok || b == o.baud;
    if (!ok)
      throw std::invalid_argument("--baud must be one of 9600..1500000 (standard rates)");
  }
  if (o.slot_ms < 2)
    throw std::invalid_argument("--slot-ms must be >= 2");
  const long slot_us = o.slot_ms * 1000;
  if (o.lead_us < 0 || o.lead_us * 2 >= slot_us)
    throw std::invalid_argument("--lead-us must be >= 0 and < half a slot");
  if (o.guard_us < 0 || o.gap_us < 0)
    throw std::invalid_argument("--guard-us/--gap-us must be >= 0");
  if (turn_us(o) < 1000)
    throw std::invalid_argument(
        "turns under 1 ms: raise --slot-ms or lower --nodes/--guard-us/--gap-us");
  return o;
}

/* Frame v2 header fields. */
struct Hdr {
  char type = 0;
  uint16_t sess = 0;
  uint32_t seq = 0;
  uint8_t src = 0, dst = kAll, via = kAll, ttl = 0, flags = 0;
};

/* prefix + v2 header + payload; the caller may append a marker. */
inline void build_frame(std::vector<uint8_t> &f, const std::vector<uint8_t> &prefix,
                        const Hdr &h, const uint8_t *p, size_t n) {
  f.assign(prefix.begin(), prefix.end());
  const uint8_t b[kLinkHdr] = {'F',
                               static_cast<uint8_t>(h.type),
                               static_cast<uint8_t>(n & 0xff),
                               static_cast<uint8_t>(n >> 8),
                               static_cast<uint8_t>(h.sess & 0xff),
                               static_cast<uint8_t>(h.sess >> 8),
                               static_cast<uint8_t>(h.seq & 0xff),
                               static_cast<uint8_t>(h.seq >> 8),
                               static_cast<uint8_t>(h.seq >> 16),
                               static_cast<uint8_t>(h.seq >> 24),
                               h.src,
                               h.dst,
                               h.via,
                               h.ttl,
                               h.flags};
  f.insert(f.end(), b, b + kLinkHdr);
  if (n)
    f.insert(f.end(), p, p + n);
}

/* One of our frames, parsed. */
struct Parsed {
  Hdr h;
  const uint8_t *p = nullptr;
  size_t n = 0;
  const uint8_t *frame = nullptr; /* whole 802.11 frame, FCS stripped */
  size_t frame_len = 0;
};

/* 1 = ours and intact, 0 = not from `sa`, -1 = from `sa` but CRC-damaged or
 * truncated. */
inline int parse_frame(const Packet &pkt, const uint8_t sa[6], Parsed &out) {
  if (pkt.RxAtrib.pkt_rpt_type == RX_PACKET_TYPE::C2H_PACKET)
    return 0;
  const uint8_t *d = pkt.Data.data();
  size_t len = pkt.Data.size();
  if (len < kHdr80211 + kLinkHdr || std::memcmp(d + 10, sa, 6) != 0)
    return 0;
  if (pkt.RxAtrib.crc_err || pkt.RxAtrib.icv_err)
    return -1;
  if (pkt.RxAtrib.fcs_present && len >= 4)
    len -= 4;
  const uint8_t *lh = d + kHdr80211;
  if (lh[0] != 'F')
    return -1;
  out.h.type = static_cast<char>(lh[1]);
  out.n = lh[2] | (static_cast<size_t>(lh[3]) << 8);
  out.h.sess = static_cast<uint16_t>(lh[4] | (lh[5] << 8));
  out.h.seq = static_cast<uint32_t>(lh[6]) | (static_cast<uint32_t>(lh[7]) << 8) |
              (static_cast<uint32_t>(lh[8]) << 16) | (static_cast<uint32_t>(lh[9]) << 24);
  out.h.src = lh[10];
  out.h.dst = lh[11];
  out.h.via = lh[12];
  out.h.ttl = lh[13];
  out.h.flags = lh[14];
  if (kHdr80211 + kLinkHdr + out.n > len)
    return -1;
  out.p = lh + kLinkHdr;
  out.frame = d;
  out.frame_len = len;
  return 1;
}

/* --rate plus STBC / short GI defaults . */
inline devourer::TxMode tx_mode(const Options &o) {
  devourer::TxMode m = devourer::parse_tx_mode_str(o.rate);
  const bool one_ss = (m.mode == devourer::TxMode::Mode::HT && m.ht_mcs < 8) ||
                      (m.mode == devourer::TxMode::Mode::VHT && m.vht_nss == 1);
  if (o.stbc && one_ss)
    m.stbc = true;
  if (o.sgi && (m.mode == devourer::TxMode::Mode::HT ||
                m.mode == devourer::TxMode::Mode::VHT))
    m.sgi = true;
  return m;
}

/* Logger for the driver (WiFiDriver and the radio it creates). Jaguar1
 * logs some lines at info level for EVERY transmitted frame (e.g. "short gi
 * enabled,set sgi"), which floods the console and the journal, so the driver
 * only reports warnings and errors unless DEVOURER_LOG_LEVEL asks for more.
 * The program's own messages keep using the normal logger. */
inline std::shared_ptr<Logger> driver_logger() {
  auto l = std::make_shared<Logger>();
  l->set_level(Logger::Level::Warn);
  /* the JSON event lines ({"ev":"init.timing",...}) too, unless DEVOURER_EVENTS */
  if (!std::getenv("DEVOURER_EVENTS"))
    l->events().disable();
  if (std::getenv("DEVOURER_LOG_LEVEL") || std::getenv("DEVOURER_EVENTS"))
    apply_logging_env(*l);
  return l;
}

inline devourer::HopSchedule make_schedule(const std::string &seed) {
  return seed.empty() ? devourer::HopSchedule::sequential()
                      : devourer::HopSchedule(devourer::HopSchedule::parse_seed(seed.c_str()));
}

inline int open_tun(const Options &o) {
  if (o.tun == "off")
    return -1;
  const int fd = ::open("/dev/net/tun", O_RDWR | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0)
    throw std::runtime_error("open /dev/net/tun failed (run as root / CAP_NET_ADMIN)");
  ifreq ifr{};
  ifr.ifr_flags = IFF_TUN | IFF_NO_PI;
  std::strncpy(ifr.ifr_name, o.tun.c_str(), IFNAMSIZ - 1);
  if (ioctl(fd, TUNSETIFF, &ifr) < 0) {
    ::close(fd);
    throw std::runtime_error("TUNSETIFF " + o.tun + " failed (run as root)");
  }
  const std::string cmd = "ip addr flush dev " + o.tun + " && ip addr add " +
                          o.tun_addr + " dev " + o.tun + " && ip link set " +
                          o.tun + " mtu " + std::to_string(o.tun_mtu) + " up";
  if (std::system(cmd.c_str()) != 0) {
    ::close(fd);
    throw std::runtime_error("configuring " + o.tun + " failed: " + cmd);
  }
  std::fprintf(stderr, "fpv_mesh2: %s up, %s, mtu %d\n", o.tun.c_str(),
               o.tun_addr.c_str(), o.tun_mtu);
  return fd;
}

inline int open_serial(const Options &o) {
  if (o.serial == "off")
    return -1;
  speed_t sp;
  switch (o.baud) {
  case 9600: sp = B9600; break;
  case 19200: sp = B19200; break;
  case 38400: sp = B38400; break;
  case 57600: sp = B57600; break;
  case 115200: sp = B115200; break;
  case 230400: sp = B230400; break;
  case 460800: sp = B460800; break;
  case 500000: sp = B500000; break;
  case 921600: sp = B921600; break;
  case 1000000: sp = B1000000; break;
  default: sp = B1500000; break;
  }
  const int fd = ::open(o.serial.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0)
    throw std::runtime_error("open " + o.serial + " failed: " + std::strerror(errno));
  termios t{};
  if (tcgetattr(fd, &t) != 0) {
    ::close(fd);
    throw std::runtime_error(o.serial + " is not a tty");
  }
  cfmakeraw(&t);
  t.c_cflag |= CLOCAL | CREAD;
  t.c_cflag &= ~(CRTSCTS | CSTOPB);
  t.c_cc[VMIN] = 0;
  t.c_cc[VTIME] = 0;
  cfsetispeed(&t, sp);
  cfsetospeed(&t, sp);
  if (tcsetattr(fd, TCSANOW, &t) != 0) {
    ::close(fd);
    throw std::runtime_error("configuring " + o.serial + " failed");
  }
  tcflush(fd, TCIOFLUSH);
  std::fprintf(stderr, "fpv_mesh2: telemetry on %s %d 8N1\n",
               o.serial.c_str(), o.baud);
  return fd;
}

inline std::vector<uint8_t> make_prefix(const devourer::TxMode &mode,
                                        const uint8_t sa[6]) {
  std::vector<uint8_t> prefix = devourer::build_stream_radiotap(mode, true);
  uint8_t h[kHdr80211] = {0x40, 0x00, 0x00, 0x00, 0xff, 0xff,
                          0xff, 0xff, 0xff, 0xff};
  std::memcpy(h + 10, sa, 6);
  std::memcpy(h + 16, sa, 6);
  prefix.insert(prefix.end(), h, h + sizeof(h));
  return prefix;
}


/* Per-packet trace records, one single-producer ring per link (the link's RX
 * thread) drained by the main loop. Lock-free: RX callbacks must not lock. */
struct PktRec {
  long long t_us;
  uint32_t seq;
  char stream;
  uint8_t mask;
  uint8_t src;
};
class PktRing {
public:
  bool push(const PktRec &r) {
    const size_t h = head_.load(std::memory_order_relaxed);
    const size_t next = (h + 1) % kN;
    if (next == tail_.load(std::memory_order_acquire))
      return false;
    buf_[h] = r;
    head_.store(next, std::memory_order_release);
    return true;
  }
  bool pop(PktRec &r) {
    const size_t t = tail_.load(std::memory_order_relaxed);
    if (t == head_.load(std::memory_order_acquire))
      return false;
    r = buf_[t];
    tail_.store((t + 1) % kN, std::memory_order_release);
    return true;
  }

private:
  static constexpr size_t kN = 16384;
  PktRec buf_[kN];
  std::atomic<size_t> head_{0}, tail_{0};
};

/* First-copy-wins de-duplication for one stream, shared by both links' RX
 * threads, lock-free. Slot seq % 1024 holds (session, seq, mask of links that
 * delivered it). A copy whose seq is already there is a duplicate; one older
 * than what its slot holds is stale (fell out of the window) and dropped.
 * When a slot is reused, the old packet "retires": its mask says whether
 * link 0, link 1 or both delivered it, and goes to the stats and trace. */
class Dedup {
public:
  explicit Dedup(char stream = 'H', uint8_t src = 0) : stream_(stream), src_(src) {
    for (auto &e : tab_)
      e.store(0, std::memory_order_relaxed);
  }

  /* true = first copy, deliver it. */
  bool accept(uint16_t sess, uint32_t seq, int link, PktRing *ring) {
    const size_t idx = seq % kN;
    const uint64_t bit = 1ull << link;
    const uint64_t key = kUsed | (static_cast<uint64_t>(sess) << 34) |
                         (static_cast<uint64_t>(seq) << 2);
    uint64_t v = tab_[idx].load(std::memory_order_acquire);
    for (;;) {
      if (v && (v & ~3ull) == key) {
        if (v & bit)
          return false; /* same copy twice */
        if (tab_[idx].compare_exchange_weak(v, v | bit)) {
          dup_.fetch_add(1, std::memory_order_relaxed);
          return false;
        }
        continue;
      }
      if (v) {
        const uint16_t vs = static_cast<uint16_t>(v >> 34);
        const uint32_t vq = static_cast<uint32_t>(v >> 2);
        if (vs == sess && static_cast<int32_t>(seq - vq) < 0) {
          stale_.fetch_add(1, std::memory_order_relaxed);
          return false;
        }
      }
      if (tab_[idx].compare_exchange_weak(v, key | bit)) {
        if (v)
          retire(v, ring);
        first_[link].fetch_add(1, std::memory_order_relaxed);
        return true;
      }
    }
  }

  void init(char stream, uint8_t src) {
    stream_ = stream;
    src_ = src;
  }
  unsigned long delivered() const { return first_[0].load() + first_[1].load(); }
  void stats(char *buf, size_t n) const {
    std::snprintf(buf, n, "%c first0=%lu first1=%lu dup=%lu | only0=%lu only1=%lu both=%lu",
                  stream_, first_[0].load(), first_[1].load(), dup_.load(),
                  only_[0].load(), only_[1].load(), both_.load());
  }

private:
  void retire(uint64_t v, PktRing *ring) {
    const uint8_t mask = static_cast<uint8_t>(v & 3);
    if (mask == 3)
      both_.fetch_add(1, std::memory_order_relaxed);
    else if (mask)
      only_[mask - 1].fetch_add(1, std::memory_order_relaxed);
    if (ring)
      ring->push({steady_us(), static_cast<uint32_t>(v >> 2), stream_, mask, src_});
  }

  static constexpr size_t kN = 1024;
  static constexpr uint64_t kUsed = 1ull << 63;
  char stream_;
  uint8_t src_;
  std::atomic<uint64_t> tab_[kN];
  std::atomic<unsigned long> first_[kLinks]{}, only_[kLinks]{}, both_{0}, dup_{0},
      stale_{0};
};

/* Known RTL8812AU (Jaguar1) adapters. */
struct UsbId {
  uint16_t vid, pid;
  const char *name;
};
static constexpr UsbId kKnownAdapters[] = {
    {0x0b05, 0x17d2, "ASUS USB-AC56"},
    {0x0bda, 0x8812, "Realtek RTL8812AU"},
};

struct FoundAdapter {
  uint16_t vid, pid;
  uint8_t bus;
  std::string port;
  std::string name;
};

inline std::string port_path(libusb_device *dev) {
  uint8_t ports[8];
  const int pc = libusb_get_port_numbers(dev, ports, sizeof(ports));
  std::string path;
  for (int p = 0; p < pc; ++p)
    path += (path.empty() ? "" : ".") + std::to_string(ports[p]);
  return path;
}

inline std::vector<FoundAdapter> find_adapters(libusb_context *ctx, const Options &o) {
  std::vector<FoundAdapter> out;
  libusb_device **list = nullptr;
  const ssize_t n = libusb_get_device_list(ctx, &list);
  for (ssize_t i = 0; i < n; ++i) {
    libusb_device_descriptor dd{};
    if (libusb_get_device_descriptor(list[i], &dd) != 0)
      continue;
    const char *name = nullptr;
    if (!o.vid.empty() || !o.pid.empty()) {
      if ((o.vid.empty() || dd.idVendor == std::strtoul(o.vid.c_str(), nullptr, 0)) &&
          (o.pid.empty() || dd.idProduct == std::strtoul(o.pid.c_str(), nullptr, 0)))
        name = "--vid/--pid match";
    } else {
      for (const auto &k : kKnownAdapters)
        if (dd.idVendor == k.vid && dd.idProduct == k.pid)
          name = k.name;
    }
    if (name)
      out.push_back({dd.idVendor, dd.idProduct, libusb_get_bus_number(list[i]),
                     port_path(list[i]), name});
  }
  if (list)
    libusb_free_device_list(list, 1);
  std::sort(out.begin(), out.end(), [](const FoundAdapter &a, const FoundAdapter &b) {
    return a.bus != b.bus ? a.bus < b.bus : a.port < b.port;
  });
  return out;
}

/* Which adapter serves which link: --usb0/--usb1, else the first two found
 * in bus/port order. Empty result (after an error message) on failure. */
inline std::vector<std::pair<uint8_t, std::string>> pick_adapters(const Options &o) {
  std::vector<std::pair<uint8_t, std::string>> where(kLinks);
  libusb_context *ctx = nullptr;
  if (libusb_init(&ctx) < 0)
    return {};
  const auto found = find_adapters(ctx, o);
  libusb_exit(ctx);
  for (const auto &f : found)
    fprintf(stderr, "fpv_mesh2: found %s %04x:%04x bus %u port %s\n",
            f.name.c_str(), f.vid, f.pid, f.bus, f.port.c_str());
  size_t next = 0;
  for (int k = 0; k < kLinks; ++k) {
    if (!o.usb[k].empty()) {
      const auto c = o.usb[k].find(':');
      where[k] = {static_cast<uint8_t>(std::atoi(o.usb[k].c_str())), o.usb[k].substr(c + 1)};
      continue;
    }
    while (next < found.size()) {
      const std::string id = std::to_string(found[next].bus) + ":" + found[next].port;
      bool taken = false;
      for (int j = 0; j < kLinks; ++j)
        taken = taken || (j != k && o.usb[j] == id);
      if (!taken)
        break;
      ++next;
    }
    if (next >= found.size()) {
      fprintf(stderr, "fpv_mesh2: need %d adapters, found %zu "
                      "(see --usb0/--usb1, --vid/--pid)\n",
              kLinks, found.size());
      return {};
    }
    where[k] = {found[next].bus, found[next].port};
    ++next;
  }
  return where;
}

inline libusb_device_handle *open_at(libusb_context *ctx, uint8_t bus,
                                     const std::string &port) {
  libusb_device_handle *h = nullptr;
  libusb_device **list = nullptr;
  const ssize_t n = libusb_get_device_list(ctx, &list);
  for (ssize_t i = 0; i < n && !h; ++i)
    if (libusb_get_bus_number(list[i]) == bus && port_path(list[i]) == port &&
        libusb_open(list[i], &h) != 0)
      h = nullptr;
  if (list)
    libusb_free_device_list(list, 1);
  return h;
}

/* One adapter: its own libusb context, session and driver. */
struct Adapter {
  explicit Adapter(std::shared_ptr<Logger> l) : logger(l), session(l), driver(driver_logger()) {}
  std::shared_ptr<Logger> logger;
  devourer::DeviceSession session;
  WiFiDriver driver;
  libusb_context *ctx = nullptr;
  IRadio *radio = nullptr;

  /* drone: pass_ctx=false (a separate libusb event thread pumps it);
   * ground: pass_ctx=true (Init's RX loop pumps it). */
  bool open(int link, uint8_t bus, const std::string &port, bool pass_ctx) {
    if (libusb_init(&ctx) < 0)
      return false;
    session.adopt_context(ctx);
    libusb_device_handle *handle = open_at(ctx, bus, port);
    if (!handle) {
      logger->error("link {}: cannot open adapter on bus {} port {}", link, bus, port);
      return false;
    }
    std::shared_ptr<devourer::UsbDeviceLock> usb_lock;
    if (devourer::claim_interface_reset_reopen(ctx, handle, logger, true, usb_lock) != 0) {
      session.adopt_handle(handle);
      return false;
    }
    session.adopt_handle(handle);
    session.adopt_lock(usb_lock);
    auto owned = driver.CreateRadio(handle, pass_ctx ? ctx : nullptr, usb_lock,
                                    devourer_config_from_env());
    if (!owned) {
      logger->error("no driver for this chip in this libdevourer build");
      return false;
    }
    session.adopt_device(std::move(owned));
    radio = session.device();
    logger->info("link {} ({}): adapter bus {} port {}", link, kBandName[link], bus, port);
    return true;
  }
};

} // namespace fhss

static void usb_event_loop(libusb_context *ctx) {
  while (!g_devourer_should_stop) {
    timeval tv{0, 100000};
    libusb_handle_events_timeout_completed(ctx, &tv, nullptr);
  }
}

static uint16_t random_session() {
  std::random_device rd;
  return static_cast<uint16_t>(rd() & 0xffff);
}

/* ======================================================================== */
/* node: two adapters on one slot clock, one turn per slot                  */
/* ======================================================================== */

using Clock = std::chrono::steady_clock;
constexpr int L = fhss::kLinks;
constexpr int N = fhss::kMaxNodes;
enum Stream { kVideo = 0, kIp = 1, kTelem = 2, kStreams = 3 };
static const char kStreamType[kStreams] = {'H', 'T', 'M'};

/* Shared with the RX callbacks (plain lambdas on the adapters' RX threads;
 * no locks in there, only atomics and fds). */
static uint8_t n_me = 0;
static constexpr int kMaxParentStratum = 2; /* a parent's stratum; ours is at most 3 */
static constexpr uint8_t kHoldover = 7;
static std::atomic<int> n_parent{-1};      /* node whose markers we fit, -1 = none */
static int n_nodes = 0;
static uint8_t n_sa[L][6];
static uint32_t n_fp[L];
static uint64_t n_slot_us = 0;
static int n_tun_fd = -1, n_ser_fd = -1, n_vid_sock = -1, n_tm_sock = -1;
static bool n_vid_out = false, n_tm_out = false;
static sockaddr_in n_vid_addr[N], n_tm_addr;
static fhss::Dedup n_dd[N][kStreams];
static fhss::PktRing n_ring[L];
static std::atomic<bool> n_tracing{false};
/* clock: local time of the mesh's slot 0 (followers: minus --lead-us) */
static std::atomic<long long> n_anchor{0}, n_last_marker{0};
static std::atomic<uint32_t> n_epoch{0};
static std::atomic<int> n_far_run{0};
/* per link */
static std::atomic<unsigned long> n_rx_frames[L], n_rx_crc[L], n_markers[L];
static std::atomic<unsigned long> n_d_frames[L], n_d_markers[L];
static std::atomic<long> n_d_rssi[L];
/* per neighbour and link; the d_ counters are taken once a second */
static std::atomic<long long> n_heard[N];
static std::atomic<unsigned long> n_bcn[N][L], n_d_bcn[N][L], n_d_nfr[N][L];
static std::atomic<long> n_d_nrssi[N][L];
static std::atomic<unsigned long> n_got[N][kStreams], n_got_bytes[N][kStreams];
/* last beacon per neighbour: when, its master id, its stratum */
static std::atomic<long long> n_b_time[N];
static std::atomic<int> n_b_master[N], n_b_stratum[N];

/* One clock fit fed by both bands (the master hops both adapters on one
 * clock). Slewed 1/4, max 2 ms per marker; snap after 3 markers in a row
 * more than 2 ms off, or on a new epoch. */
static void node_fit(const devourer::HopSyncMarker &m) {
  const long long now = fhss::steady_us();
  const long long observed = now - static_cast<long long>(m.phase_us) -
                             static_cast<long long>(m.slot * n_slot_us);
  long long anchor = n_anchor.load();
  const long long err = anchor ? observed - anchor : 0;
  int far = 0;
  if (err > 2000 || err < -2000)
    far = n_far_run.fetch_add(1) + 1;
  else
    n_far_run.store(0);
  if (!anchor || n_epoch.load() != m.epoch || far >= 3) {
    anchor = observed;
    n_far_run.store(0);
  } else {
    anchor += std::max(-2000LL, std::min(2000LL, err)) / 4;
  }
  n_anchor.store(anchor);
  n_epoch.store(m.epoch);
  n_last_marker.store(now);
}

static void node_on_packet(int link, const Packet &pkt) {
  fhss::Parsed f;
  const int r = fhss::parse_frame(pkt, n_sa[link], f);
  if (r == 0)
    return;
  if (r < 0) {
    n_rx_crc[link].fetch_add(1, std::memory_order_relaxed);
    return;
  }
  const uint8_t src = f.h.src;
  if (src >= n_nodes || src == n_me)
    return;
  n_rx_frames[link].fetch_add(1, std::memory_order_relaxed);
  n_d_frames[link].fetch_add(1, std::memory_order_relaxed);
  n_d_rssi[link].fetch_add(pkt.RxAtrib.rssi[0], std::memory_order_relaxed);
  n_heard[src].store(fhss::steady_us(), std::memory_order_relaxed);
  n_d_nfr[src][link].fetch_add(1, std::memory_order_relaxed);
  n_d_nrssi[src][link].fetch_add(pkt.RxAtrib.rssi[0], std::memory_order_relaxed);

  /* our parent's clock (only while it is a usable parent) */
  if (src == n_parent.load(std::memory_order_relaxed) &&
      ((f.h.flags >> 1) & 7) <= kMaxParentStratum) {
    devourer::HopSyncMarker m;
    const size_t tail = fhss::kHdr80211 + fhss::kLinkHdr + f.n;
    if (devourer::HopSyncMarker::decode(f.frame + tail, f.frame_len - tail, m) &&
        m.fingerprint == n_fp[link] && m.phase_us < n_slot_us) {
      node_fit(m);
      n_markers[link].fetch_add(1, std::memory_order_relaxed);
      n_d_markers[link].fetch_add(1, std::memory_order_relaxed);
    }
  }
  if (f.h.type == 'B') {
    if (f.n >= 2) {
      n_b_master[src].store(f.p[0], std::memory_order_relaxed);
      n_b_stratum[src].store(f.p[1], std::memory_order_relaxed);
      n_b_time[src].store(fhss::steady_us(), std::memory_order_relaxed);
    }
    n_bcn[src][link].fetch_add(1, std::memory_order_relaxed);
    n_d_bcn[src][link].fetch_add(1, std::memory_order_relaxed);
    return;
  }
  if (f.n == 0 || (f.h.dst != n_me && f.h.dst != fhss::kAll))
    return;
  fhss::PktRing *ring = n_tracing ? &n_ring[link] : nullptr;
  int s;
  switch (f.h.type) {
  case 'H': s = kVideo; break;
  case 'T': s = kIp; break;
  case 'M': s = kTelem; break;
  default: return;
  }
  if (!n_dd[src][s].accept(f.h.sess, f.h.seq, link, ring))
    return;
  bool out = false;
  if (s == kVideo && n_vid_out) {
    out = sendto(n_vid_sock, f.p, f.n, 0, reinterpret_cast<sockaddr *>(&n_vid_addr[src]),
                 sizeof(n_vid_addr[src])) > 0;
  } else if (s == kIp && n_tun_fd >= 0) {
    out = ::write(n_tun_fd, f.p, f.n) > 0;
  } else if (s == kTelem) {
    /* uplink from the ground -> our autopilot; other nodes' downlink -> udp */
    if (src == 0 && n_ser_fd >= 0)
      out = ::write(n_ser_fd, f.p, f.n) > 0;
    else if (n_tm_out)
      out = sendto(n_tm_sock, f.p, f.n, 0, reinterpret_cast<sockaddr *>(&n_tm_addr),
                   sizeof(n_tm_addr)) > 0;
  }
  if (out) {
    n_got[src][s].fetch_add(1, std::memory_order_relaxed);
    n_got_bytes[src][s].fetch_add(f.n, std::memory_order_relaxed);
  }
}

static int run_node(int argc, char **argv, bool ground) {
  const char *role = ground ? "ground" : "air";
  fhss::Options opt;
  try {
    opt = fhss::parse_args(argc, argv, ground);
  } catch (const std::exception &e) {
    fprintf(stderr, "fpv_mesh2 %s: %s\n", role, e.what());
    return 2;
  }
  std::vector<devourer::HopSchedule> sched;
  for (int k = 0; k < L; ++k) {
    sched.push_back(fhss::make_schedule(opt.seed[k]));
    n_fp[k] = sched[k].fingerprint();
    fhss::mesh_sa(k, n_sa[k]);
  }
  n_me = static_cast<uint8_t>(opt.node);
  n_nodes = opt.nodes;
  n_slot_us = static_cast<uint64_t>(opt.slot_ms) * 1000;
  const long long slot_us = static_cast<long long>(n_slot_us);
  const fhss::Window win = fhss::window(opt, opt.node);
  for (int d = 0; d < opt.nodes; ++d)
    for (int s = 0; s < kStreams; ++s)
      n_dd[d][s].init(kStreamType[s], static_cast<uint8_t>(d));

  auto logger = std::make_shared<Logger>();
  apply_logging_env(*logger);
  install_devourer_signal_handlers();

  /* ---- sockets ------------------------------------------------------------- */
  int vid_in = -1, tm_in = -1;
  auto bind_udp = [&](int port, int rcvbuf) -> int {
    const int s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0)
      return -1;
    setsockopt(s, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons(static_cast<uint16_t>(port));
    if (bind(s, reinterpret_cast<sockaddr *>(&a), sizeof(a)) < 0) {
      ::close(s);
      return -1;
    }
    return s;
  };
  if (opt.video_in > 0 && (vid_in = bind_udp(opt.video_in, 4 << 20)) < 0) {
    fprintf(stderr, "fpv_mesh2 %s: bind --video-in %d: %s\n", role, opt.video_in,
            std::strerror(errno));
    return 1;
  }
  if (opt.telem_in > 0 && (tm_in = bind_udp(opt.telem_in, 1 << 20)) < 0) {
    fprintf(stderr, "fpv_mesh2 %s: bind --telem-in %d: %s\n", role, opt.telem_in,
            std::strerror(errno));
    return 1;
  }
  n_vid_sock = socket(AF_INET, SOCK_DGRAM, 0);
  n_tm_sock = socket(AF_INET, SOCK_DGRAM, 0);
  if (n_vid_sock < 0 || n_tm_sock < 0) {
    perror("socket");
    return 1;
  }
  n_vid_out = opt.video_out > 0;
  n_tm_out = opt.telem_out > 0;
  for (int d = 0; d < opt.nodes; ++d) {
    n_vid_addr[d] = {};
    n_vid_addr[d].sin_family = AF_INET;
    n_vid_addr[d].sin_port = htons(static_cast<uint16_t>(opt.video_out + d));
    if (n_vid_out && inet_pton(AF_INET, opt.video_host.c_str(), &n_vid_addr[d].sin_addr) != 1) {
      fprintf(stderr, "fpv_mesh2 %s: bad --video-out host\n", role);
      return 2;
    }
  }
  n_tm_addr = {};
  n_tm_addr.sin_family = AF_INET;
  n_tm_addr.sin_port = htons(static_cast<uint16_t>(opt.telem_out));
  if (n_tm_out && inet_pton(AF_INET, opt.telem_host.c_str(), &n_tm_addr.sin_addr) != 1) {
    fprintf(stderr, "fpv_mesh2 %s: bad --telem-out host\n", role);
    return 2;
  }
  /* node k's TUN address = net base + 1 + k */
  uint32_t ip_base = 0;
  {
    const std::string ip = opt.tun_addr.substr(0, opt.tun_addr.find('/'));
    in_addr a{};
    if (inet_pton(AF_INET, ip.c_str(), &a) != 1) {
      fprintf(stderr, "fpv_mesh2 %s: bad --tun-addr %s\n", role, opt.tun_addr.c_str());
      return 2;
    }
    ip_base = ntohl(a.s_addr) - 1 - opt.node;
  }

  /* ---- two radios ---------------------------------------------------------- */
  const auto where = fhss::pick_adapters(opt);
  if (where.empty())
    return 1;
  std::vector<std::unique_ptr<fhss::Adapter>> ad;
  std::vector<std::thread> usb_threads, rx_threads;
  std::atomic<int> rx_dead{0};
  auto shutdown = [&]() {
    for (auto &a : ad)
      if (a->radio)
        a->radio->StopRxLoop();
    for (auto &t : rx_threads)
      if (t.joinable())
        t.join();
    g_devourer_should_stop = true;
    for (auto &t : usb_threads)
      if (t.joinable())
        t.join();
    for (auto &a : ad) {
      if (a->radio)
        a->radio->Stop();
      a->session.close();
    }
  };
  for (int k = 0; k < L; ++k) {
    ad.push_back(std::make_unique<fhss::Adapter>(logger));
    if (!ad[k]->open(k, where[k].first, where[k].second, /*pass_ctx=*/false)) {
      shutdown();
      return 1;
    }
    try {
      ad[k]->radio->InitWrite(SelectedChannel{
          .Channel = static_cast<uint8_t>(opt.channels[k][0]),
          .ChannelOffset = 0,
          .ChannelWidth = CHANNEL_WIDTH_20});
    } catch (const std::exception &e) {
      logger->error("link {}: InitWrite failed: {}", k, e.what());
      shutdown();
      return 1;
    }
    usb_threads.emplace_back(usb_event_loop, ad[k]->ctx);
  }

  int tun_fd = -1, ser_fd = -1;
  devourer::TxMode mode;
  try {
    tun_fd = fhss::open_tun(opt);
    ser_fd = fhss::open_serial(opt);
    mode = fhss::tx_mode(opt);
  } catch (const std::exception &e) {
    logger->error("{}", e.what());
    shutdown();
    if (tun_fd >= 0)
      ::close(tun_fd);
    return 1;
  }
  n_tun_fd = tun_fd;
  n_ser_fd = ser_fd;
  n_tracing = !opt.trace.empty();
  std::vector<std::vector<uint8_t>> prefix(L);
  for (int k = 0; k < L; ++k) {
    prefix[k] = fhss::make_prefix(mode, n_sa[k]);
    ad[k]->radio->SetTxMode(mode);
    IRadio *radio = ad[k]->radio;
    rx_threads.emplace_back([radio, k, &rx_dead, logger]() {
      try {
        /* Callback rule (IRadio.h): no device calls and no locks in here. */
        radio->StartRxLoop([k](const Packet &p) { node_on_packet(k, p); });
      } catch (const std::exception &e) {
        logger->error("link {}: RX loop died: {}", k, e.what());
      }
      rx_dead.fetch_or(1 << k);
    });
  }
  for (int k = 0; k < L; ++k)
    fhss::prewarm(ad[k]->radio, opt.channels[k], opt.channels[k][0]);
  static uint8_t rxbuf[65536];
  if (vid_in >= 0)
    while (recv(vid_in, rxbuf, sizeof(rxbuf), MSG_DONTWAIT) >= 0) {
    }

  /* ---- traces ------------------------------------------------------------- */
  FILE *trace[L] = {nullptr, nullptr};
  FILE *ptrace = nullptr, *ntrace = nullptr;
  try {
    for (int k = 0; k < L; ++k)
      trace[k] = fhss::open_trace(fhss::trace_name(opt.trace, "link" + std::to_string(k)),
                                  "t_us,slot,channel,state,retune_us,sent,bytes,fail,"
                                  "frames,markers,rssi");
    ptrace = fhss::open_trace(fhss::trace_name(opt.trace, "pkts"),
                              "t_us,src,stream,seq,mask");
    ntrace = fhss::open_trace(fhss::trace_name(opt.trace, "nbr"),
                              "t_us,node,bcn0,bcn1,frames0,frames1,rssi0,rssi1,master,stratum");
  } catch (const std::exception &e) {
    logger->error("{}", e.what());
    g_devourer_should_stop = true;
  }
  const long long t_start = fhss::steady_us();
  struct Dwell {
    long long t_us = -1, slot = -1, retune_us = 0;
    int ch = 0;
    bool lock = false;
    unsigned long sent = 0, bytes = 0, fail = 0;
  } dw[L];
  auto retune = [&](int k, int ch, long long slot, bool lock) {
    const long long t0 = fhss::steady_us();
    const unsigned long fr = n_d_frames[k].exchange(0), mk = n_d_markers[k].exchange(0);
    const long rs = n_d_rssi[k].exchange(0);
    if (trace[k] && dw[k].t_us >= 0)
      std::fprintf(trace[k], "%lld,%lld,%d,%s,%lld,%lu,%lu,%lu,%lu,%lu,%.1f\n", dw[k].t_us,
                   dw[k].slot, dw[k].ch, dw[k].lock ? "lock" : "scan", dw[k].retune_us,
                   dw[k].sent, dw[k].bytes, dw[k].fail, fr, mk, fr ? double(rs) / fr : 0.0);
    if (ch > 0)
      ad[k]->radio->FastRetune(static_cast<uint8_t>(ch), true);
    dw[k] = {};
    dw[k].t_us = t0 - t_start;
    dw[k].slot = slot;
    dw[k].ch = ch;
    dw[k].lock = lock;
    dw[k].retune_us = fhss::steady_us() - t0;
  };

  /* ---- sync state ----------------------------------------------------------- */
  enum class St { Scan, Follow, Holdover, Master };
  static const char *const kStName[] = {"scan", "FOLLOW", "HOLDOVER", "MASTER"};
  St st = St::Scan;
  int my_master = -1;            /* master id of our cluster, -1 = none */
  uint8_t stratum = kHoldover;   /* what we advertise */
  long long lead_us = opt.lead_us; /* followers run early; a master does not */
  bool tracking = false;         /* hopping on a clock (follow, holdover, master) */

  const uint16_t sess = random_session();
  uint32_t seq[kStreams] = {0, 0, 0}, seq_b = 0;
  std::vector<uint8_t> frame;
  frame.reserve(512 + fhss::kLinkHdr + fhss::kMaxPayload + devourer::HopSyncMarker::kSize);
  unsigned long l_sent[L] = {0, 0}, l_fail[L] = {0, 0};
  /* One frame on both bands; stratum 0..2 adds its sync marker (our clock as
   * the mesh sees it: now + lead - anchor). */
  auto send_both = [&](char type, uint32_t sq, uint8_t dst, const uint8_t *p, size_t n) {
    for (int k = 0; k < L; ++k) {
      fhss::Hdr h;
      h.type = type;
      h.sess = sess;
      h.seq = sq;
      h.src = n_me;
      h.dst = dst;
      h.flags = static_cast<uint8_t>(k | ((stratum & 7) << 1));
      fhss::build_frame(frame, prefix[k], h, p, n);
      if (stratum <= kMaxParentStratum) {
        const long long e = fhss::steady_us() + lead_us - n_anchor.load();
        devourer::HopSyncMarker m{n_fp[k], n_epoch.load(), static_cast<uint32_t>(e % slot_us),
                                  static_cast<uint64_t>(e / slot_us)};
        const auto w = devourer::HopSyncMarker::encode(m);
        frame.insert(frame.end(), w.begin(), w.end());
      }
      if (ad[k]->radio->send_packet(frame.data(), frame.size())) {
        ++l_sent[k];
        ++dw[k].sent;
        dw[k].bytes += n;
      } else {
        ++l_fail[k];
        ++dw[k].fail;
      }
    }
  };

  logger->info("fpv_mesh2 {}: node {}/{}, turn {}..{} us of {} us, link0 {} ch, link1 {} ch, "
               "rate {}{}{}, video {} -> node {}",
               role, opt.node, opt.nodes, win.start, win.end, slot_us,
               opt.channels[0].size(), opt.channels[1].size(), opt.rate,
               mode.stbc ? " STBC" : "", mode.sgi ? " SGI" : "",
               opt.video_in > 0 ? "in :" + std::to_string(opt.video_in) : std::string("off"),
               opt.sink);

  struct OutPkt {
    int stream;
    uint8_t dst;
    std::vector<uint8_t> data;
  };
  std::deque<OutPkt> q[kStreams];
  const size_t kQueueMax[kStreams] = {256, 64, 64};
  unsigned long q_drop[kStreams] = {0, 0, 0};
  auto push = [&](int s, uint8_t dst, const uint8_t *p, size_t n) {
    if (q[s].size() >= kQueueMax[s]) {
      q[s].pop_front();
      ++q_drop[s];
    }
    q[s].push_back({s, dst, std::vector<uint8_t>(p, p + n)});
  };
  std::vector<uint8_t> tm_acc, tm_raw;
  long long tm_acc_us = 0;
  unsigned long tm_frames = 0, tm_junk = 0, n_big = 0, n_noroute = 0, n_lost = 0, n_hops = 0;

  /* Acquire: each adapter sits on one of its channels for 2 rounds of its
   * hopset, then moves on (both at once). */
  const long long acquire_us =
      slot_us * 2 * static_cast<long long>(std::max(opt.channels[0].size(),
                                                    opt.channels[1].size()));
  size_t scan[L] = {0, 0};
  long long next_scan = fhss::steady_us() + acquire_us;
  uint64_t tuned_slot = UINT64_MAX, beacon_slot = UINT64_MAX;
  const long long t_boot = fhss::steady_us();
  /* cold start: listen this long for a mesh before starting one */
  const long long listen_us =
      acquire_us * static_cast<long long>(std::max(opt.channels[0].size(),
                                                   opt.channels[1].size())) +
      5LL * opt.node * slot_us;
  long long st_since = t_boot, last_usable = 0;
  unsigned long n_takeover = 0, n_switch = 0;
  long long next_stat = fhss::steady_us() + 1000000;

  /* Inside our own turn of the slot we are tuned to? */
  auto in_turn = [&]() -> bool {
    const long long anchor = n_anchor.load();
    const long long t = fhss::steady_us() + lead_us;
    if (!tracking || anchor <= 0 || t < anchor)
      return false;
    const long long phase = (t - anchor) % slot_us;
    return static_cast<uint64_t>((t - anchor) / slot_us) == tuned_slot &&
           phase >= win.start && phase < win.end;
  };

  while (!g_devourer_should_stop && rx_dead == 0) {
    const long long now = fhss::steady_us();

    /* 1. sync state: pick a parent, follow it, hold over, or lead */
    {
      /* best usable neighbour: lowest master id, then stratum; keep the
       * current parent on a tie, then lowest id */
      const int cur = n_parent.load();
      int best = -1, bm = 0, bs = 0;
      for (int d = 0; d < opt.nodes; ++d) {
        if (d == opt.node)
          continue;
        const long long t = n_b_time[d].load();
        const int m = n_b_master[d].load(), k = n_b_stratum[d].load();
        if (!t || now - t > 5 * slot_us || k > kMaxParentStratum || m >= opt.nodes)
          continue;
        const bool better = best < 0 || m < bm || (m == bm && k < bs) ||
                            (m == bm && k == bs && d == cur && best != cur);
        if (better) {
          best = d;
          bm = m;
          bs = k;
        }
      }
      const long long last_mk = n_last_marker.load();
      const bool clock_ok = last_mk && now - last_mk < 10 * slot_us;
      auto become_master = [&](bool fresh) {
        if (fresh) {
          n_anchor.store(now);
          n_epoch.store(static_cast<uint32_t>(
              std::chrono::system_clock::now().time_since_epoch().count()));
          tuned_slot = UINT64_MAX;
        } else {
          n_anchor.fetch_sub(lead_us); /* same clock, now without the lead */
        }
        lead_us = 0;
        n_parent.store(-1);
        st = St::Master;
        st_since = now;
        my_master = opt.node;
        stratum = 0;
        ++n_takeover;
        logger->info("master of the mesh ({}, epoch {:08x})", fresh ? "new" : "same clock",
                     n_epoch.load());
      };
      auto to_holdover = [&]() {
        st = St::Holdover;
        st_since = now;
        stratum = kHoldover;
        n_parent.store(-1);
        ++n_lost;
        logger->warn("lost the mesh (master {}), holdover", my_master);
      };
      if (best >= 0)
        last_usable = now;
      switch (st) {
      case St::Master:
        if (best >= 0 && bm < opt.node) {
          /* a lower id leads in range: join it (merge, ground back) */
          n_anchor.fetch_add(opt.lead_us);
          lead_us = opt.lead_us;
          n_parent.store(best);
          n_last_marker.store(0);
          my_master = bm;
          stratum = kHoldover;
          st = St::Scan; /* until its markers arrive */
          st_since = now;
          logger->info("node {} is in a cluster led by {}, joining it", best, bm);
        }
        break;
      case St::Scan:
      case St::Follow:
      case St::Holdover:
        if (best >= 0) {
          if (best != cur) {
            n_parent.store(best);
            ++n_switch;
          }
          if (bm != my_master) {
            my_master = bm;
            if (st == St::Follow)
              st_since = now; /* new cluster: the takeover wait starts again */
          }
          if (clock_ok) {
            if (st != St::Follow) {
              logger->info("following node {} (master {}, stratum {})", best, bm, bs + 1);
              st = St::Follow;
              st_since = now;
            }
            stratum = static_cast<uint8_t>(bs + 1);
            /* lowest id leads: take over, same clock */
            if (bm > opt.node && now - st_since > (10LL + 5LL * opt.node) * slot_us)
              become_master(false);
            break;
          }
        }
        if (st == St::Follow && (now - last_usable > 10 * slot_us || !clock_ok)) {
          to_holdover();
        } else if (st == St::Holdover) {
          if (now - st_since >= 5LL * opt.node * slot_us)
            become_master(false);
        } else if (st == St::Scan) {
          if (n_parent.load() >= 0 && now - last_usable > 10 * slot_us) {
            n_parent.store(-1); /* the mesh we were joining went away */
            st_since = now;
          }
          if (n_parent.load() < 0 && now - st_since >= listen_us)
            become_master(true);
        }
        break;
      }
      tracking = st != St::Scan;
      if (!tracking && tuned_slot != UINT64_MAX)
        tuned_slot = UINT64_MAX;
    }
    if (tracking) {
      const long long anchor = n_anchor.load();
      const long long t = now + lead_us;
      if (anchor > 0 && t >= anchor) {
        const uint64_t slot = static_cast<uint64_t>((t - anchor) / slot_us);
        if (tuned_slot == UINT64_MAX || slot > tuned_slot) {
          for (int k = 0; k < L; ++k)
            retune(k, sched[k].channel(slot, opt.channels[k]), static_cast<long long>(slot),
                   true);
          tuned_slot = slot;
          ++n_hops;
        }
      }
    } else if (now >= next_scan) {
      for (int k = 0; k < L; ++k) {
        scan[k] = (scan[k] + 1) % opt.channels[k].size();
        retune(k, opt.channels[k][scan[k]], -1, false);
      }
      next_scan = now + acquire_us;
    }

    /* 2. inputs: video UDP, telemetry (serial, udp), TUN */
    if (vid_in >= 0) {
      for (;;) {
        const ssize_t r = recv(vid_in, rxbuf, sizeof(rxbuf), MSG_DONTWAIT);
        if (r < 0)
          break;
        if (static_cast<size_t>(r) > fhss::kMaxPayload) {
          ++n_big;
          continue;
        }
        if (opt.sink != opt.node)
          push(kVideo, static_cast<uint8_t>(opt.sink), rxbuf, static_cast<size_t>(r));
      }
      if (!tracking && !q[kVideo].empty()) { /* stale video is useless once we relock */
        q_drop[kVideo] += q[kVideo].size();
        q[kVideo].clear();
      }
    }
    if (ser_fd >= 0) {
      /* PPRZLINK mode: cut the byte stream into whole PPRZ frames (STX 0x99,
       * LENGTH = whole frame incl. STX..CK_B) and pack whole frames only (up
       * to 255 B or 10 ms) into each radio packet, so frames from several
       * drones never mix on the ground's shared port. Raw mode: bytes as
       * they come. */
      uint8_t sb[512];
      auto flush_acc = [&]() {
        if (!tm_acc.empty()) {
          push(kTelem, fhss::kAll, tm_acc.data(), tm_acc.size());
          tm_acc.clear();
        }
      };
      auto add_to_acc = [&](const uint8_t *p, size_t n) {
        if (tm_acc.size() + n > 255)
          flush_acc();
        if (tm_acc.empty())
          tm_acc_us = fhss::steady_us();
        tm_acc.insert(tm_acc.end(), p, p + n);
        if (tm_acc.size() >= 255)
          flush_acc();
      };
      for (;;) {
        const ssize_t r = ::read(ser_fd, sb, sizeof(sb));
        if (r <= 0)
          break;
        if (!opt.pprz) {
          add_to_acc(sb, static_cast<size_t>(r));
          continue;
        }
        tm_raw.insert(tm_raw.end(), sb, sb + r);
        size_t i = 0;
        while (i < tm_raw.size()) {
          if (tm_raw[i] != 0x99) { /* resync on STX */
            ++i;
            ++tm_junk;
            continue;
          }
          if (i + 1 >= tm_raw.size())
            break; /* need LENGTH */
          const size_t len = tm_raw[i + 1];
          if (len < 4) { /* not a frame: skip this STX */
            ++i;
            ++tm_junk;
            continue;
          }
          if (i + len > tm_raw.size())
            break; /* frame not complete yet */
          add_to_acc(&tm_raw[i], len);
          ++tm_frames;
          i += len;
        }
        tm_raw.erase(tm_raw.begin(), tm_raw.begin() + static_cast<long>(i));
      }
      if (!tm_acc.empty() && fhss::steady_us() - tm_acc_us >= 10000)
        flush_acc();
    }
    if (tm_in >= 0) {
      for (;;) {
        const ssize_t r = recv(tm_in, rxbuf, sizeof(rxbuf), MSG_DONTWAIT);
        if (r < 0)
          break;
        if (r > 0 && static_cast<size_t>(r) <= fhss::kMaxPayload)
          push(kTelem, fhss::kAll, rxbuf, static_cast<size_t>(r));
      }
    }
    if (tun_fd >= 0) {
      for (;;) {
        const ssize_t r = ::read(tun_fd, rxbuf, sizeof(rxbuf));
        if (r <= 0)
          break;
        if (r < 20 || (rxbuf[0] >> 4) != 4 || static_cast<size_t>(r) > fhss::kMaxPayload) {
          ++n_noroute;
          continue;
        }
        const uint32_t dst = (static_cast<uint32_t>(rxbuf[16]) << 24) |
                             (static_cast<uint32_t>(rxbuf[17]) << 16) |
                             (static_cast<uint32_t>(rxbuf[18]) << 8) | rxbuf[19];
        const long long d = static_cast<long long>(dst) - ip_base - 1;
        if (d < 0 || d >= opt.nodes || d == opt.node) {
          ++n_noroute;
          continue;
        }
        push(kIp, static_cast<uint8_t>(d), rxbuf, static_cast<size_t>(r));
      }
    }

    /* 3. our turn: one beacon, then telemetry, IP, video, each on both bands */
    bool sent_any = false;
    while (in_turn()) {
      if (beacon_slot != tuned_slot) {
        const uint8_t b[2] = {static_cast<uint8_t>(my_master < 0 ? 0xff : my_master),
                              stratum};
        send_both('B', seq_b++, fhss::kAll, b, sizeof b);
        beacon_slot = tuned_slot;
      } else {
        int s = -1;
        for (int c : {kTelem, kIp, kVideo})
          if (s < 0 && !q[c].empty())
            s = c;
        if (s < 0)
          break;
        const OutPkt &p = q[s].front();
        send_both(kStreamType[s], seq[s]++, p.dst, p.data.data(), p.data.size());
        q[s].pop_front();
      }
      sent_any = true;
    }

    /* 4. per-packet trace rows */
    if (ptrace) {
      fhss::PktRec rec;
      for (int k = 0; k < L; ++k)
        while (n_ring[k].pop(rec))
          std::fprintf(ptrace, "%lld,%u,%c,%u,%u\n", rec.t_us, rec.src, rec.stream, rec.seq,
                       rec.mask);
    }

    /* 5. once a second: neighbour table (trace, -v) */
    if (now >= next_stat) {
      next_stat = now + 1000000;
      const double per_s = 1e6 / static_cast<double>(slot_us); /* beacons/s if all heard */
      if (opt.verbose)
        fprintf(stderr,
                "node%d: %s hops=%lu lost=%lu | link0 sent=%lu fail=%lu rx=%lu crc=%lu mk=%lu "
                "| link1 sent=%lu fail=%lu rx=%lu crc=%lu mk=%lu | q tel=%zu ip=%zu vid=%zu "
                "drop %lu/%lu/%lu toobig=%lu noroute=%lu | serial %s frames=%lu junk=%lu%s%s\n",
                opt.node, kStName[static_cast<int>(st)], n_hops, n_lost,
                l_sent[0], l_fail[0], n_rx_frames[0].load(), n_rx_crc[0].load(),
                n_markers[0].load(), l_sent[1], l_fail[1], n_rx_frames[1].load(),
                n_rx_crc[1].load(), n_markers[1].load(), q[kTelem].size(), q[kIp].size(),
                q[kVideo].size(), q_drop[kTelem], q_drop[kIp], q_drop[kVideo], n_big,
                n_noroute, ser_fd >= 0 ? (opt.pprz ? "pprz" : "raw") : "off", tm_frames,
                tm_junk, (rx_dead & 1) ? " RX0-DEAD" : "", (rx_dead & 2) ? " RX1-DEAD" : "");
      if (opt.verbose)
        fprintf(stderr, "node%d: sync %s master=%d stratum=%u parent=%d takeovers=%lu "
                        "parent_switches=%lu epoch=%08x\n",
                opt.node, kStName[static_cast<int>(st)], my_master, stratum, n_parent.load(),
                n_takeover, n_switch, n_epoch.load());
      for (int d = 0; d < opt.nodes; ++d) {
        if (d == opt.node)
          continue;
        unsigned long b[L], fr[L];
        long rs[L];
        for (int k = 0; k < L; ++k) {
          b[k] = n_d_bcn[d][k].exchange(0);
          fr[k] = n_d_nfr[d][k].exchange(0);
          rs[k] = n_d_nrssi[d][k].exchange(0);
        }
        const long long h = n_heard[d].load();
        if (!h)
          continue;
        if (ntrace)
          std::fprintf(ntrace, "%lld,%d,%lu,%lu,%lu,%lu,%.1f,%.1f,%d,%d\n", now - t_start, d,
                       b[0], b[1], fr[0], fr[1], fr[0] ? double(rs[0]) / fr[0] : 0.0,
                       fr[1] ? double(rs[1]) / fr[1] : 0.0, n_b_master[d].load(),
                       n_b_stratum[d].load());
        if (opt.verbose)
          fprintf(stderr,
                  "node%d: <- node%d %s m%d s%d | 2.4 GHz %3.0f%% rssi %.0f | 5 GHz %3.0f%% rssi %.0f "
                  "| got video=%lu (%lu B) ip=%lu tel=%lu\n",
                  opt.node, d, now - h < 1000000 ? "now " : "LOST", n_b_master[d].load(),
                  n_b_stratum[d].load(), 100.0 * std::min(1.0, b[0] / per_s), fr[0] ? double(rs[0]) / fr[0] : 0.0,
                  100.0 * std::min(1.0, b[1] / per_s), fr[1] ? double(rs[1]) / fr[1] : 0.0,
                  n_got[d][kVideo].load(), n_got_bytes[d][kVideo].load(), n_got[d][kIp].load(),
                  n_got[d][kTelem].load());
      }
    }

    if (!sent_any)
      std::this_thread::sleep_for(std::chrono::microseconds(200));
  }

  for (int k = 0; k < L; ++k) {
    if (trace[k]) {
      retune(k, -1, -1, false); /* flush the last row */
      std::fclose(trace[k]);
    }
  }
  if (ptrace)
    std::fclose(ptrace);
  if (ntrace)
    std::fclose(ntrace);
  shutdown();
  for (int fd : {vid_in, tm_in, n_vid_sock, n_tm_sock, tun_fd, ser_fd})
    if (fd >= 0)
      ::close(fd);
  return 0;
}

/* ======================================================================== */
int main(int argc, char **argv) {
  const std::string role = argc >= 2 ? argv[1] : "";
  if (role == "air" || role == "ground")
    return run_node(argc - 1, argv + 1, role == "ground");
  fprintf(stderr, "usage: fpv_mesh2 air|ground [options]   (fpv_mesh2 air --help)\n");
  return 2;
}
