// =============================================================================
// kmd7.cpp - see kmd7.h for the module header
// =============================================================================
#include "kmd7.h"
#include <string.h>

namespace kmd7 {

struct TypeInfo {
  char header[5];
  MsgType type;
  uint32_t min_len, max_len, unit;  // valid length: min..max and a multiple of unit
};

// K-MD7 ds Table 12. RADC and RFFT are never enabled, so they are not known
// here: if one ever arrived it would be skipped by resync.
static const TypeInfo TYPES[] = {
  {"RESP", MSG_RESP, 1, 1, 1},
  {"VERS", MSG_VERS, VERS_LEN, VERS_LEN, 1},
  {"TDAT", MSG_TDAT, 0, TDAT_MAX_TARGETS * TDAT_TARGET_LEN, TDAT_TARGET_LEN},
  {"PDAT", MSG_PDAT, 0, PDAT_MAX_TARGETS * PDAT_TARGET_LEN, PDAT_TARGET_LEN},
  {"DONE", MSG_DONE, 4, 4, 1},
  {"RPST", MSG_RPST, RPST_LEN, RPST_LEN, 1},
};

static const TypeInfo *find(const uint8_t hdr[4]) {
  for (const TypeInfo &t : TYPES) {
    if (memcmp(hdr, t.header, 4) == 0) {
      return &t;
    }
  }
  return nullptr;
}

const char *msg_name(MsgType t) {
  for (const TypeInfo &i : TYPES) {
    if (i.type == t) {
      return i.header;
    }
  }
  return "none";
}

const char *resp_name(uint8_t code) {
  static const char *const N[] = {"OK", "unknown command", "invalid parameter", "invalid RPST version",
                                  "UART error", "no calibration values", "timeout", "application corrupt"};
  return (code <= RESP_APP_CORRUPT) ? N[code] : "?";
}

static uint16_t u16(const uint8_t *p) {
  return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t u32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

void Parser::reset() {
  phase_ = HEADER;
  hdr_fill_ = 0;
  len_fill_ = 0;
  got_ = 0;
}

bool Parser::feed(uint8_t b, Message *out) {
  switch (phase_) {
    case HEADER: {
      // Sliding 4-byte window: on a mismatch drop the oldest byte, not all four,
      // so a header that starts inside garbage is still found.
      if (hdr_fill_ < 4) {
        hdr_[hdr_fill_++] = b;
      } else {
        memmove(hdr_, hdr_ + 1, 3);
        hdr_[3] = b;
      }
      if (hdr_fill_ < 4) {
        return false;
      }
      const TypeInfo *t = find(hdr_);
      if (t == nullptr) {
        resyncs_++;  // counts skipped bytes while out of step
        return false;
      }
      msg_.type = t->type;
      len_fill_ = 0;
      phase_ = LENGTH;
      return false;
    }
    case LENGTH: {
      len_bytes_[len_fill_++] = b;
      if (len_fill_ < 4) {
        return false;
      }
      const uint32_t len = u32(len_bytes_);
      const TypeInfo *t = find(hdr_);
      const bool ok = t != nullptr && len >= t->min_len && len <= t->max_len && (len % t->unit) == 0
                      && len <= MAX_PAYLOAD;
      if (!ok) {
        // Not a real header after all (or a corrupt length). Look for the next
        // header starting one byte after the false one: the window keeps the
        // last three header bytes plus the four length bytes are re-scanned.
        resyncs_++;
        uint8_t replay[7];
        memcpy(replay, hdr_ + 1, 3);
        memcpy(replay + 3, len_bytes_, 4);
        phase_ = HEADER;
        hdr_fill_ = 0;
        // Seven bytes can never complete a header plus a length, so this
        // replay cannot produce a message or recurse a second time.
        for (uint8_t c : replay) {
          (void)feed(c, out);
        }
        return false;
      }
      msg_.len = len;
      got_ = 0;
      if (len == 0) {  // e.g. TDAT with no targets
        phase_ = HEADER;
        hdr_fill_ = 0;
        *out = msg_;
        return true;
      }
      phase_ = PAYLOAD;
      return false;
    }
    case PAYLOAD:
      msg_.payload[got_++] = b;
      if (got_ < msg_.len) {
        return false;
      }
      phase_ = HEADER;
      hdr_fill_ = 0;
      *out = msg_;
      return true;
  }
  return false;
}

uint8_t decode_tdat(const Message &m, Target *out, uint8_t max) {
  if (m.type != MSG_TDAT) {
    return 0;
  }
  uint8_t n = 0;
  for (uint32_t off = 0; off + TDAT_TARGET_LEN <= m.len && n < max; off += TDAT_TARGET_LEN) {
    const uint8_t *p = m.payload + off;
    Target &t = out[n++];
    t.distance_cm = u16(p);
    t.speed_kmh_x100 = (int16_t)u16(p + 2);
    t.angle_deg_x100 = (int16_t)u16(p + 4);
    t.magnitude_db_x100 = u16(p + 6);
    t.id = p[8];
  }
  return n;
}

bool decode_done(const Message &m, uint32_t *frame) {
  if (m.type != MSG_DONE || m.len != 4) {
    return false;
  }
  *frame = u32(m.payload);
  return true;
}

void decode_vers(const Message &m, char *out, size_t out_len) {
  size_t n = 0;
  for (uint32_t i = 0; m.type == MSG_VERS && i < m.len && n + 1 < out_len; i++) {
    const uint8_t c = m.payload[i];
    if (c == 0) {
      break;
    }
    out[n++] = (c >= 0x20 && c < 0x7F) ? (char)c : '?';
  }
  out[n] = '\0';
}

size_t build(const char *header, const uint8_t *payload, uint32_t len, uint8_t *out, size_t out_max) {
  if (header == nullptr || strlen(header) != 4 || out == nullptr || 8 + len > out_max || (len > 0 && payload == nullptr)) {
    return 0;
  }
  memcpy(out, header, 4);
  out[4] = (uint8_t)(len & 0xFF);
  out[5] = (uint8_t)((len >> 8) & 0xFF);
  out[6] = (uint8_t)((len >> 16) & 0xFF);
  out[7] = (uint8_t)((len >> 24) & 0xFF);
  if (len > 0) {
    memcpy(out + 8, payload, len);
  }
  return 8 + len;
}

}  // namespace kmd7
