#pragma once

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "toros_gps_lock/geo_utils.hpp"
#include "toros_gps_lock/types.hpp"

namespace toros_gps_lock::mavlink {

// ArduPlane Custom Mode numaralari
constexpr uint32_t kPlaneModeManual = 0;
constexpr uint32_t kPlaneModeCircle = 1;
constexpr uint32_t kPlaneModeFbwa = 5;
constexpr uint32_t kPlaneModeAuto = 10;
constexpr uint32_t kPlaneModeRtl = 11;
constexpr uint32_t kPlaneModeLoiter = 12;
constexpr uint32_t kPlaneModeTakeoff = 13;
constexpr uint32_t kPlaneModeGuided = 15;

// MAVLink sabitleri
constexpr uint8_t kMavModeFlagCustomEnabled = 1;
constexpr uint8_t kMavModeFlagSafetyArmed = 128;
constexpr uint8_t kMavFrameGlobalRelativeAlt = 3;
constexpr uint8_t kMavFrameGlobalRelativeAltInt = 6;

constexpr uint16_t kMavCmdNavWaypoint = 16;
constexpr uint16_t kMavCmdDoSetMode = 176;
constexpr uint16_t kMavCmdDoChangeSpeed = 178;
constexpr uint16_t kMavCmdDoReposition = 192;
constexpr uint16_t kMavCmdComponentArmDisarm = 400;
constexpr uint16_t kMavCmdSetMessageInterval = 511;

// Yalnizca lat/lon/alt aktif (vx,vy,vz, ax,ay,az, yaw, yaw_rate ignore; FORCE_SET=0)
constexpr uint16_t kPositionTargetMaskPosOnly = 0x0DF8;

inline void crcAccumulate(uint8_t data, uint16_t& crc) {
  uint8_t tmp = data ^ static_cast<uint8_t>(crc & 0xFFU);
  tmp ^= static_cast<uint8_t>(tmp << 4U);
  crc = static_cast<uint16_t>(
      (crc >> 8U) ^
      (static_cast<uint16_t>(tmp) << 8U) ^
      (static_cast<uint16_t>(tmp) << 3U) ^
      (static_cast<uint16_t>(tmp) >> 4U));
}

inline int crcExtraForMsg(uint32_t msgid) {
  switch (msgid) {
    case 0:  return 50;   // HEARTBEAT
    case 11: return 89;   // SET_MODE
    case 30: return 39;   // ATTITUDE
    case 33: return 104;  // GLOBAL_POSITION_INT
    case 70: return 124;  // RC_CHANNELS_OVERRIDE
    case 73: return 38;   // MISSION_ITEM_INT
    case 74: return 20;   // VFR_HUD
    case 75: return 158;  // COMMAND_INT
    case 76: return 152;  // COMMAND_LONG
    case 86: return 5;    // SET_POSITION_TARGET_GLOBAL_INT
    default: return -1;
  }
}

template <typename T>
inline void writeLe(uint8_t* dst, T val) {
  std::memcpy(dst, &val, sizeof(T));
}

template <typename T>
inline T readLe(const uint8_t* src) {
  T val{};
  std::memcpy(&val, src, sizeof(T));
  return val;
}

struct MavFrame {
  uint8_t sysid{0};
  uint8_t compid{0};
  uint32_t msgid{0};
  uint8_t payload[255]{};
  uint8_t len{0};
};

/// Hem MAVLink v1 (0xFE) hem MAVLink v2 (0xFD) akisini cozen hafif durum makinesi
class MavStreamParser {
 public:
  std::vector<MavFrame> feed(const uint8_t* data, size_t n) {
    std::vector<MavFrame> out;
    buf_.insert(buf_.end(), data, data + n);

    size_t idx = 0;
    while (idx < buf_.size()) {
      const uint8_t stx = buf_[idx];
      if (stx != 0xFD && stx != 0xFE) {
        idx++;
        continue;
      }

      const bool is_v2 = (stx == 0xFD);
      const size_t hdr_len = is_v2 ? 10 : 6;
      if (buf_.size() - idx < hdr_len + 2) {
        break;  // Daha fazla bayt bekle
      }

      const uint8_t plen = buf_[idx + 1];
      const size_t sig_len = (is_v2 && (buf_[idx + 2] & 0x01U)) ? 13 : 0;
      const size_t total_len = hdr_len + plen + 2 + sig_len;
      if (buf_.size() - idx < total_len) {
        break;  // Paket henuz tamamlanmadi
      }

      uint32_t msgid = 0;
      uint8_t sysid = 0;
      uint8_t compid = 0;
      if (is_v2) {
        sysid = buf_[idx + 5];
        compid = buf_[idx + 6];
        msgid = static_cast<uint32_t>(buf_[idx + 7]) |
                (static_cast<uint32_t>(buf_[idx + 8]) << 8U) |
                (static_cast<uint32_t>(buf_[idx + 9]) << 16U);
      } else {
        sysid = buf_[idx + 3];
        compid = buf_[idx + 4];
        msgid = buf_[idx + 5];
      }

      const int extra = crcExtraForMsg(msgid);
      bool ok = true;
      if (extra >= 0) {
        uint16_t crc = 0xFFFFU;
        for (size_t k = 1; k < hdr_len + plen; ++k) {
          crcAccumulate(buf_[idx + k], crc);
        }
        crcAccumulate(static_cast<uint8_t>(extra), crc);
        const uint16_t rx_crc = static_cast<uint16_t>(buf_[idx + hdr_len + plen]) |
                                (static_cast<uint16_t>(buf_[idx + hdr_len + plen + 1]) << 8U);
        ok = (crc == rx_crc);
      }

      if (ok) {
        MavFrame f{};
        f.sysid = sysid;
        f.compid = compid;
        f.msgid = msgid;
        f.len = plen;
        std::memset(f.payload, 0, sizeof(f.payload));
        std::memcpy(f.payload, &buf_[idx + hdr_len], plen);
        out.push_back(f);
        idx += total_len;
      } else {
        idx += 1;  // Senkron kaybi; bir bayt ilerle
      }
    }

    if (idx > 0) {
      buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(idx));
    }
    return out;
  }

 private:
  std::vector<uint8_t> buf_;
};

/// ArduPlane SITL ile TCP (orn. tcp://127.0.0.1:5762) veya UDP (orn. udp://0.0.0.0:14550) uzerinden konusan baglanti sinifi
class MavlinkConnection {
 public:
  MavlinkConnection() = default;
  ~MavlinkConnection() { closeSocket(); }

  bool open(const std::string& uri, uint8_t gcs_sysid = 255, uint8_t gcs_compid = 190) {
    closeSocket();
    gcs_sysid_ = gcs_sysid;
    gcs_compid_ = gcs_compid;

    // URI ayristir: tcp://host:port, udp://host:port (dinle) veya udpout://host:port
    auto pos_scheme = uri.find("://");
    if (pos_scheme == std::string::npos) {
      return false;
    }
    const std::string scheme = uri.substr(0, pos_scheme);
    const std::string rest = uri.substr(pos_scheme + 3);
    auto pos_colon = rest.find(':');
    if (pos_colon == std::string::npos) {
      return false;
    }
    const std::string host = rest.substr(0, pos_colon);
    const int port = std::stoi(rest.substr(pos_colon + 1));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (inet_pton(AF_INET, host.c_str(), &addr.sin_addr) <= 0) {
      return false;
    }

    if (scheme == "tcp") {
      is_tcp_ = true;
      fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
      if (fd_ < 0) return false;
      int one = 1;
      ::setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
      if (::connect(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        closeSocket();
        return false;
      }
      setNonBlocking(fd_);
      has_peer_ = true;
      return true;
    }

    is_tcp_ = false;
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) return false;
    int reuse = 1;
    ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    if (scheme == "udp") {
      if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        closeSocket();
        return false;
      }
      has_peer_ = false;
    } else if (scheme == "udpout") {
      peer_addr_ = addr;
      has_peer_ = true;
    } else {
      closeSocket();
      return false;
    }

    setNonBlocking(fd_);
    return true;
  }

  void closeSocket() {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
    has_peer_ = false;
  }

  /// Soketten tum bekleyen paketleri okur ve arac durumunu gunceller
  void poll(double now_sec) {
    if (fd_ < 0) return;

    uint8_t rx[2048];
    while (true) {
      ssize_t n = 0;
      if (is_tcp_) {
        n = ::recv(fd_, rx, sizeof(rx), 0);
      } else {
        sockaddr_in src{};
        socklen_t slen = sizeof(src);
        n = ::recvfrom(fd_, rx, sizeof(rx), 0, reinterpret_cast<sockaddr*>(&src), &slen);
        if (n > 0) {
          peer_addr_ = src;
          has_peer_ = true;
        }
      }
      if (n <= 0) {
        break;
      }

      auto frames = parser_.feed(rx, static_cast<size_t>(n));
      for (const auto& f : frames) {
        handleFrame(f, now_sec);
      }
    }
  }

  void requestTelemetryStreams() {
    if (!heartbeat_received_) return;
    // GLOBAL_POSITION_INT (33) @ 10 Hz, ATTITUDE (30) @ 10 Hz, VFR_HUD (74) @ 10 Hz
    sendCommandLong(kMavCmdSetMessageInterval, 33.0f, 100000.0f, 0, 0, 0, 0, 0);
    sendCommandLong(kMavCmdSetMessageInterval, 30.0f, 100000.0f, 0, 0, 0, 0, 0);
    sendCommandLong(kMavCmdSetMessageInterval, 74.0f, 100000.0f, 0, 0, 0, 0, 0);
  }

  void sendHeartbeat() {
    uint8_t p[9]{};
    writeLe<uint32_t>(&p[0], 0);
    p[4] = 6;  // MAV_TYPE_GCS
    p[5] = 8;  // MAV_AUTOPILOT_INVALID
    p[6] = 0;
    p[7] = 4;  // MAV_STATE_ACTIVE
    p[8] = 3;
    sendPacketV2(0, p, sizeof(p));
  }

  void setMode(uint32_t plane_custom_mode) {
    // Modern ArduPilot (4.5+) MAV_CMD_DO_SET_MODE (176) bekler
    sendCommandLong(
        kMavCmdDoSetMode,
        static_cast<float>(kMavModeFlagCustomEnabled),
        static_cast<float>(plane_custom_mode),
        0, 0, 0, 0, 0);
  }

  void arm(bool do_arm, bool force = false) {
    sendCommandLong(
        kMavCmdComponentArmDisarm,
        do_arm ? 1.0f : 0.0f,
        force ? 2989.0f : 0.0f,
        0, 0, 0, 0, 0);
  }

  void sendRcOverride(uint16_t ch1, uint16_t ch2, uint16_t ch3, uint16_t ch4 = 0) {
    uint8_t p[18]{};
    writeLe<uint16_t>(&p[0], ch1);
    writeLe<uint16_t>(&p[2], ch2);
    writeLe<uint16_t>(&p[4], ch3);
    writeLe<uint16_t>(&p[6], ch4);
    p[16] = target_sysid_;
    p[17] = target_compid_;
    sendPacketV2(70, p, sizeof(p));
  }

  void sendGuidedPosition(double lat_deg, double lon_deg, double alt_rel_m, uint32_t boot_ms = 0) {
    uint8_t p[53]{};
    writeLe<uint32_t>(&p[0], boot_ms);
    writeLe<int32_t>(&p[4], static_cast<int32_t>(std::llround(lat_deg * 1e7)));
    writeLe<int32_t>(&p[8], static_cast<int32_t>(std::llround(lon_deg * 1e7)));
    writeLe<float>(&p[12], static_cast<float>(alt_rel_m));
    writeLe<uint16_t>(&p[48], kPositionTargetMaskPosOnly);
    p[50] = target_sysid_;
    p[51] = target_compid_;
    p[52] = kMavFrameGlobalRelativeAltInt;
    sendPacketV2(86, p, sizeof(p));

    // Ek uyumluluk: ArduPlane'de klasik Guided hedef guncellemesi (MISSION_ITEM_INT current=2)
    uint8_t m[37]{};
    writeLe<int32_t>(&m[16], static_cast<int32_t>(std::llround(lat_deg * 1e7)));
    writeLe<int32_t>(&m[20], static_cast<int32_t>(std::llround(lon_deg * 1e7)));
    writeLe<float>(&m[24], static_cast<float>(alt_rel_m));
    writeLe<uint16_t>(&m[28], 0);
    writeLe<uint16_t>(&m[30], kMavCmdNavWaypoint);
    m[32] = target_sysid_;
    m[33] = target_compid_;
    m[34] = kMavFrameGlobalRelativeAlt;
    m[35] = 2;  // current=2 -> Guided target
    m[36] = 1;  // autocontinue
    sendPacketV2(73, m, sizeof(m));
  }

  /// param1: 0 = Airspeed, 1 = Groundspeed; param2: m/s
  void sendSpeedCommand(double speed_ms, bool groundspeed = false) {
    sendCommandLong(
        kMavCmdDoChangeSpeed,
        groundspeed ? 1.0f : 0.0f,
        static_cast<float>(speed_ms),
        -1.0f, 0, 0, 0, 0);
  }

  void sendCommandLong(
      uint16_t cmd,
      float p1, float p2, float p3, float p4, float p5, float p6, float p7) {
    uint8_t p[33]{};
    writeLe<float>(&p[0], p1);
    writeLe<float>(&p[4], p2);
    writeLe<float>(&p[8], p3);
    writeLe<float>(&p[12], p4);
    writeLe<float>(&p[16], p5);
    writeLe<float>(&p[20], p6);
    writeLe<float>(&p[24], p7);
    writeLe<uint16_t>(&p[28], cmd);
    p[30] = target_sysid_;
    p[31] = target_compid_;
    p[32] = 0;
    sendPacketV2(76, p, sizeof(p));
  }

  bool hasHeartbeat() const { return heartbeat_received_; }
  bool isArmed() const { return armed_; }
  uint32_t customMode() const { return custom_mode_; }
  const OwnState& state() const { return state_; }
  const std::string& lastStatusText() const { return last_status_text_; }

 private:
  static void setNonBlocking(int fd) {
    int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags >= 0) {
      ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }
  }

  void handleFrame(const MavFrame& f, double now_sec) {
    // GCS paketlerini yoksay, sadece otopilot (compid == 1) sistemlerini takip et
    if (f.sysid == gcs_sysid_ || f.compid != 1) {
      return;
    }

    if (f.msgid == 0) {
      const uint8_t mav_type = f.payload[4];
      if (mav_type == 6) return;  // baska bir GCS
      target_sysid_ = f.sysid;
      target_compid_ = f.compid;
      custom_mode_ = readLe<uint32_t>(&f.payload[0]);
      armed_ = (f.payload[6] & kMavModeFlagSafetyArmed) != 0;
      heartbeat_received_ = true;
    } else if (f.msgid == 33) {  // GLOBAL_POSITION_INT
      const int32_t lat = readLe<int32_t>(&f.payload[4]);
      const int32_t lon = readLe<int32_t>(&f.payload[8]);
      const int32_t rel_alt_mm = readLe<int32_t>(&f.payload[16]);
      const int16_t vx_cms = readLe<int16_t>(&f.payload[20]);
      const int16_t vy_cms = readLe<int16_t>(&f.payload[22]);
      const uint16_t hdg_cdeg = readLe<uint16_t>(&f.payload[26]);

      if (lat != 0 || lon != 0) {
        state_.lat_deg = static_cast<double>(lat) * 1e-7;
        state_.lon_deg = static_cast<double>(lon) * 1e-7;
        state_.alt_rel_m = static_cast<double>(rel_alt_mm) * 1e-3;
        const double vn = static_cast<double>(vx_cms) * 0.01;
        const double ve = static_cast<double>(vy_cms) * 0.01;
        state_.groundspeed_ms = std::hypot(vn, ve);
        if (hdg_cdeg != 65535) {
          state_.heading_deg = geo::wrapDeg360(static_cast<double>(hdg_cdeg) * 0.01);
        } else if (state_.groundspeed_ms > 1.0) {
          state_.heading_deg = geo::wrapDeg360(geo::radToDeg(std::atan2(ve, vn)));
        }
        state_.timestamp_sec = now_sec;
        state_.valid = true;
      }
    } else if (f.msgid == 30) {  // ATTITUDE
      const float roll_rad = readLe<float>(&f.payload[4]);
      const float pitch_rad = readLe<float>(&f.payload[8]);
      const float yaw_rad = readLe<float>(&f.payload[12]);
      state_.roll_deg = std::clamp(geo::radToDeg(roll_rad), -90.0, 90.0);
      state_.pitch_deg = std::clamp(geo::radToDeg(pitch_rad), -90.0, 90.0);
      if (!state_.valid) {
        state_.heading_deg = geo::wrapDeg360(geo::radToDeg(yaw_rad));
      }
    } else if (f.msgid == 74) {  // VFR_HUD
      state_.airspeed_ms = std::max(0.0, static_cast<double>(readLe<float>(&f.payload[0])));
      const double gs = static_cast<double>(readLe<float>(&f.payload[4]));
      if (gs > 0.1) {
        state_.groundspeed_ms = gs;
      }
    } else if (f.msgid == 253) {  // STATUSTEXT
      char txt[51]{};
      std::memcpy(txt, &f.payload[1], 50);
      last_status_text_ = std::string(txt);
    }
  }

  void sendPacketV2(uint32_t msgid, const uint8_t* payload, uint8_t base_len) {
    if (fd_ < 0 || !has_peer_) return;
    const int extra = crcExtraForMsg(msgid);
    if (extra < 0) return;

    // MAVLink v2 sifir budama (zero-trimming)
    uint8_t trimmed_len = base_len;
    while (trimmed_len > 1 && payload[trimmed_len - 1] == 0) {
      trimmed_len--;
    }

    uint8_t pkt[280]{};
    pkt[0] = 0xFD;
    pkt[1] = trimmed_len;
    pkt[2] = 0;
    pkt[3] = 0;
    pkt[4] = tx_seq_++;
    pkt[5] = gcs_sysid_;
    pkt[6] = gcs_compid_;
    pkt[7] = static_cast<uint8_t>(msgid & 0xFFU);
    pkt[8] = static_cast<uint8_t>((msgid >> 8U) & 0xFFU);
    pkt[9] = static_cast<uint8_t>((msgid >> 16U) & 0xFFU);
    std::memcpy(&pkt[10], payload, trimmed_len);

    uint16_t crc = 0xFFFFU;
    for (size_t i = 1; i < static_cast<size_t>(10 + trimmed_len); ++i) {
      crcAccumulate(pkt[i], crc);
    }
    crcAccumulate(static_cast<uint8_t>(extra), crc);
    pkt[10 + trimmed_len] = static_cast<uint8_t>(crc & 0xFFU);
    pkt[11 + trimmed_len] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);

    const size_t total = static_cast<size_t>(12 + trimmed_len);
    if (is_tcp_) {
      (void)::send(fd_, pkt, total, MSG_NOSIGNAL);
    } else {
      (void)::sendto(
          fd_, pkt, total, 0, reinterpret_cast<const sockaddr*>(&peer_addr_), sizeof(peer_addr_));
    }
  }

  int fd_{-1};
  bool is_tcp_{false};
  bool has_peer_{false};
  sockaddr_in peer_addr_{};
  uint8_t gcs_sysid_{255};
  uint8_t gcs_compid_{190};
  uint8_t tx_seq_{0};

  uint8_t target_sysid_{1};
  uint8_t target_compid_{1};
  bool heartbeat_received_{false};
  bool armed_{false};
  uint32_t custom_mode_{0};
  OwnState state_{};
  std::string last_status_text_;
  MavStreamParser parser_;
};

}  // namespace toros_gps_lock::mavlink
