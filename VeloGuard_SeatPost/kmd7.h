// =============================================================================
// kmd7.h - RFbeam K-MD7 serial protocol: build commands, parse messages
//
// Purpose : turn bytes from the radar into whole, checked messages, and
//           commands into bytes. No hardware access, no timing, no heap, so
//           it can be tested on a PC.
// Owns    : the parser state (one Parser object, owned by the radar task).
// Depends : nothing but <stdint.h> / <string.h>.
// Failure : a byte stream that does not form a known message is skipped one
//           byte at a time until a valid header lines up again (resync), and
//           counted. The protocol has no checksum, so a header and length that
//           both fit the message type is the only check available.
//
// Source  : K-MD7 data sheet, RFbeam, Revision B 03/2023 ("K-MD7 ds"),
//           chapter 5. Table 9: every packet is a 4-character ASCII header, a
//           UINT32 payload length (least significant byte first, always
//           sent), then the payload. Multi-byte fields are little endian.
// =============================================================================
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace kmd7 {

// ---- Messages from the radar (K-MD7 ds Table 12) -----------------------------
enum MsgType : uint8_t { MSG_NONE = 0, MSG_RESP, MSG_VERS, MSG_TDAT, MSG_PDAT, MSG_DONE, MSG_RPST };
const char *msg_name(MsgType t);

constexpr size_t   MAX_PAYLOAD      = 192;  // PDAT 24 x 8 is the largest message ever enabled here
constexpr size_t   VERS_LEN         = 19;   // zero-terminated "K-MD7_APP-RFB-YYXX"
constexpr size_t   RPST_LEN         = 31;
constexpr size_t   TDAT_TARGET_LEN  = 9;
constexpr uint8_t  TDAT_MAX_TARGETS = 8;
constexpr size_t   PDAT_TARGET_LEN  = 8;
constexpr uint8_t  PDAT_MAX_TARGETS = 24;

// RESP error codes (K-MD7 ds Table 12).
enum RespCode : uint8_t {
  RESP_OK = 0, RESP_UNKNOWN_CMD, RESP_INVALID_PARAM, RESP_INVALID_RPST_VERSION, RESP_UART_ERROR,
  RESP_NO_CALIBRATION, RESP_TIMEOUT, RESP_APP_CORRUPT
};
const char *resp_name(uint8_t code);

// One tracked target (TDAT, K-MD7 ds 5d / Table 13).
struct Target {
  uint16_t distance_cm;
  int16_t  speed_kmh_x100;  // NEGATIVE = approaching (K-MD7 ds 3.3)
  int16_t  angle_deg_x100;  // +/-30 deg valid; which sign is which side: see config.h
  uint16_t magnitude_db_x100;
  uint8_t  id;              // tracking channel
};

// RPST field offsets. VERIFY: the K-MD7 ds lists the fields in Table 10 in
// this order without byte offsets; 19 + 12 one-byte fields = 31 matches the
// RPST length, so the order is assumed. Check against a GRPS read-back.
namespace rpst {
constexpr uint8_t VERSION = 0;   // 19-byte string
constexpr uint8_t FREQ    = 19;  // frequency channel
constexpr uint8_t SPEED   = 20;  // RSPI
constexpr uint8_t RANGE   = 21;  // RRAI
constexpr uint8_t THOF    = 22;
constexpr uint8_t TRFT    = 23;
constexpr uint8_t MIRA    = 24;
constexpr uint8_t MARA    = 25;
constexpr uint8_t MIAN    = 26;  // INT8
constexpr uint8_t MAAN    = 27;  // INT8
constexpr uint8_t MISP    = 28;
constexpr uint8_t MASP    = 29;
constexpr uint8_t DEDI    = 30;
}  // namespace rpst

// GNFD / RDOT bit field (K-MD7 ds, Table 11).
constexpr uint8_t OUT_RADC = 1u << 0;
constexpr uint8_t OUT_RFFT = 1u << 1;
constexpr uint8_t OUT_PDAT = 1u << 2;
constexpr uint8_t OUT_TDAT = 1u << 3;
constexpr uint8_t OUT_DONE = 1u << 5;

struct Message {
  MsgType type;
  uint32_t len;
  uint8_t payload[MAX_PAYLOAD];
};

// ---- Parser ---------------------------------------------------------------------
class Parser {
 public:
  void reset();
  // Feed one byte. Returns true when *out holds a complete message (valid
  // until the next call).
  bool feed(uint8_t b, Message *out);
  uint32_t resyncs() const { return resyncs_; }

 private:
  enum Phase : uint8_t { HEADER, LENGTH, PAYLOAD };
  Phase phase_ = HEADER;
  uint8_t hdr_[4] = {};
  uint8_t hdr_fill_ = 0;
  uint8_t len_bytes_[4] = {};
  uint8_t len_fill_ = 0;
  Message msg_ = {};
  uint32_t got_ = 0;
  uint32_t resyncs_ = 0;
};

// ---- Decoders -------------------------------------------------------------------
// TDAT payload -> targets. Returns the number decoded (<= max).
uint8_t decode_tdat(const Message &m, Target *out, uint8_t max);
bool decode_done(const Message &m, uint32_t *frame);
// VERS payload -> printable, zero-terminated string (out_len >= 2).
void decode_vers(const Message &m, char *out, size_t out_len);

// ---- Command builder --------------------------------------------------------------
// header: 4 ASCII characters, e.g. "INIT". Returns the packet length, or 0 if
// it does not fit in out_max.
size_t build(const char *header, const uint8_t *payload, uint32_t len, uint8_t *out, size_t out_max);
constexpr size_t CMD_MAX = 8 + 1;  // every command sent here has at most 1 payload byte

}  // namespace kmd7
