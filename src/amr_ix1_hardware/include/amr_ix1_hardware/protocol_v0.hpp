#ifndef AMR_IX1_HARDWARE__PROTOCOL_V0_HPP_
#define AMR_IX1_HARDWARE__PROTOCOL_V0_HPP_

#include <cstdint>
#include <cstring>
#include <vector>

namespace amr_ix1_hardware
{

static constexpr uint8_t SOF0 = 0xAA;
static constexpr uint8_t SOF1 = 0x55;
static constexpr uint8_t MAX_PAYLOAD = 64;

static constexpr uint8_t MSG_HELLO_REQ = 0x01;
static constexpr uint8_t MSG_ENABLE_CMD = 0x02;
static constexpr uint8_t MSG_DRIVE_CMD = 0x03;
static constexpr uint8_t MSG_ARM_CMD = 0x04;
static constexpr uint8_t MSG_HEARTBEAT = 0x05;

static constexpr uint8_t MSG_HELLO_RESP = 0x81;
static constexpr uint8_t MSG_DRIVE_FB = 0x82;
static constexpr uint8_t MSG_ARM_FB = 0x83;
static constexpr uint8_t MSG_SENSORS_FB = 0x84;
static constexpr uint8_t MSG_STATUS_FAULTS = 0x85;

struct Frame
{
  uint8_t type{0};
  uint8_t seq{0};
  std::vector<uint8_t> payload;
};

inline uint16_t crc16_ccitt_false(const uint8_t * data, std::size_t len)
{
  uint16_t crc = 0xFFFF;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int b = 0; b < 8; ++b) {
      if (crc & 0x8000) {
        crc = static_cast<uint16_t>((crc << 1) ^ 0x1021);
      } else {
        crc = static_cast<uint16_t>(crc << 1);
      }
    }
  }
  return crc;
}

inline std::vector<uint8_t> encode_frame(
  uint8_t type, uint8_t seq, const std::vector<uint8_t> & payload = {})
{
  const uint8_t len = static_cast<uint8_t>(payload.size());
  std::vector<uint8_t> buf;
  buf.reserve(7 + len);
  buf.push_back(SOF0);
  buf.push_back(SOF1);
  buf.push_back(len);
  buf.push_back(type);
  buf.push_back(seq);
  buf.insert(buf.end(), payload.begin(), payload.end());
  const uint16_t crc = crc16_ccitt_false(buf.data() + 2, 3 + len);
  buf.push_back(static_cast<uint8_t>(crc & 0xFF));
  buf.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
  return buf;
}

class FrameParser
{
public:
  uint64_t crc_errors{0};
  uint64_t len_errors{0};

  std::vector<Frame> feed(const uint8_t * data, std::size_t n)
  {
    buf_.insert(buf_.end(), data, data + n);
    std::vector<Frame> out;
    while (true) {
      std::size_t idx = 0;
      bool found = false;
      for (; idx + 1 < buf_.size(); ++idx) {
        if (buf_[idx] == SOF0 && buf_[idx + 1] == SOF1) {
          found = true;
          break;
        }
      }
      if (!found) {
        if (!buf_.empty() && buf_.back() == SOF0) {
          buf_.assign(1, SOF0);
        } else {
          buf_.clear();
        }
        break;
      }
      if (idx > 0) {
        buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(idx));
      }
      if (buf_.size() < 7) {
        break;
      }
      const uint8_t len = buf_[2];
      if (len > MAX_PAYLOAD) {
        ++len_errors;
        buf_.erase(buf_.begin(), buf_.begin() + 2);
        continue;
      }
      const std::size_t total = 2 + 3 + len + 2;
      if (buf_.size() < total) {
        break;
      }
      uint16_t recv_crc = 0;
      std::memcpy(&recv_crc, buf_.data() + 5 + len, sizeof(recv_crc));
      const uint16_t calc_crc = crc16_ccitt_false(buf_.data() + 2, 3 + len);
      Frame f;
      f.type = buf_[3];
      f.seq = buf_[4];
      f.payload.assign(buf_.begin() + 5, buf_.begin() + 5 + len);
      buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(total));
      if (recv_crc != calc_crc) {
        ++crc_errors;
        continue;
      }
      out.push_back(std::move(f));
    }
    return out;
  }

private:
  std::vector<uint8_t> buf_;
};

template<typename T>
inline T read_le(const uint8_t * p)
{
  T v;
  std::memcpy(&v, p, sizeof(T));
  return v;
}

template<typename T>
inline void append_le(std::vector<uint8_t> & out, T v)
{
  const auto * bytes = reinterpret_cast<const uint8_t *>(&v);
  out.insert(out.end(), bytes, bytes + sizeof(T));
}

}  // namespace amr_ix1_hardware

#endif  // AMR_IX1_HARDWARE__PROTOCOL_V0_HPP_
