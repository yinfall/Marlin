// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdint.h>
#include <string.h>
#include "../../libs/crc16.h"

namespace VirtualStorage {
  struct LinkDiagnostics {
    uint8_t fault_reason = 0, fault_sent = 0, fault_length = 0, fault_letter = 0;
    uint16_t fault_code = 0, gap_g28 = 0, gap_g29 = 0, gap_eeprom = 0;
    uint32_t fault_ms = 0, fault_pos = 0;
  };

  struct Telemetry {
    uint8_t state = 0;
    uint8_t percent = 0;
    int8_t delta = 0;
    uint8_t buttons = 0;       // bit0: click, bit1: long_press
    int16_t nozzle_temp = 0;   // 0.1 C
    int16_t nozzle_target = 0; // 1 C
    int16_t bed_temp = 0;      // 0.1 C
    int16_t bed_target = 0;    // 1 C
    int32_t pos_x = 0;         // 0.01 mm
    int32_t pos_y = 0;         // 0.01 mm
    int32_t pos_z = 0;         // 0.01 mm
    int16_t z_offset = 0;      // 0.01 mm
    uint16_t feedrate = 100;   // %
    uint16_t flowrate = 100;   // %
    uint8_t fan_speed = 0;     // 0..255
    uint8_t flags = 0;         // bit0..2:XYZ homed, 3:ABL on, 4:ABL valid, 5:wait_user, 6:can_extrude, 7:busy
    uint32_t elapsed_s = 0;    // print job seconds
    // v3 extensions (offsets 36..55 + optional trailing sd_name up to 39 bytes)
    uint32_t cmd_sdpos = 0;    // committed byte offset for PLR & reconnect
    int32_t pos_e = 0;         // 0.01 mm extruder position
    uint8_t flags2 = 0;        // bit0:sd_mounted, 1:local_sd_job, 2:link_paused, 3:rel_e, 4:rel_xyz
    uint8_t sd_entry_idx = 0xFF; // 0..127 list item, 0xFD active local name, 0xFE list end, 0xFF none
    uint16_t sd_entry_count = 0;
    uint32_t sd_entry_size = 0;
    uint32_t job_filesize = 0;
    uint32_t max_service_gap_ms = 0, link_pauses = 0;
    uint8_t pause_reason = 0;
    LinkDiagnostics diag;
    char sd_name[40] = {};
  };

  enum Action : uint8_t {
    ActNone = 0,
    ActStart = 1,
    ActPause = 2,
    ActResume = 3,
    ActCancel = 4,
    ActGcode = 5,
    ActSetHotend = 6,
    ActSetBed = 7,
    ActSetFan = 8,
    ActSetFeedrate = 9,
    ActSetFlow = 10,
    ActBabystepZ = 11,
    ActSetLeveling = 12,
    ActCooldown = 13,
    ActUserConfirm = 14,
    ActQuickStop = 15,
    ActEStop = 16,
    ActSdList = 17,      // + uint16_t start index (0 = refresh)
    ActStartLocal = 18,  // + DOS/path filename (1..63 bytes)
    ActStartAt = 19,     // + uint32_t byte offset + virtual filename (5..96 bytes)
    ActFlashMcu = 20     // + virtual firmware path "fw/<name>.bin" (8..96 bytes)
  };

  // One outstanding transaction. The caller pumps RX, tick(), and TX from idle.
  // No UART, display, filesystem, or Arduino dependencies.
  class Client {
  public:
    enum State : uint8_t { Offline, Discovering, Online, Listing, Opening, Active, Closing, Fault };
    enum Failure : uint8_t { NoFailure, SessionChanged, Rejected, TxStalled, NoResponse };
    Failure failure = NoFailure;
    uint8_t failure_sent = 0, failure_length = 0;
    enum Result : int16_t { Wait = -1, End = -2, Failed = -3 };
    static constexpr uint16_t capacity = 4096, block = 512, telemetry_size = 56;

  private:
    enum Op : uint8_t { None, Ready, Hello, Ping, List = 0x41, Open, Read, Close, Control = 0x81, Event = 0xC1, FaultMsg = 0xE1 };
    enum : uint16_t { Header = 14, Flag = 0x7E, Escape = 0x7D };
    State phase = Offline;
    Op pending = None;
    uint32_t rx_errors = 0, retries = 0;
    uint32_t session = 0, seq = 0, offset = 0, position = 0, length = 0, stamp = 0, arg32 = 0;
    uint16_t head = 0, used = 0, received = 0, sent = 0, txlen = 0;
    uint8_t tries = 0, cache[capacity], rx[Header + block + 2], tx[Header + 96 + 2];
    bool timing_tx = false, escaped = false, discard = true, tx_escape = false;
    uint8_t action = 0;
    int16_t arg = 0;
    char entry[97] = {}, device[33] = {}, volume[33] = {};

    static uint16_t load16(const uint8_t *p) {
      return p[0] | uint16_t(p[1]) << 8;
    }

    static void store16(uint8_t *p, uint16_t x) {
      p[0] = uint8_t(x);
      p[1] = uint8_t(x >> 8);
    }

    static uint32_t load(const uint8_t *p) {
      return p[0] | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
    }

    static void store(uint8_t *p, uint32_t x) {
      for (uint8_t i = 0; i < 4; ++i) p[i] = uint8_t(x >> (8 * i));
    }

    static uint16_t checksum(const uint8_t *p, uint16_t n) {
      uint16_t crc = 0xFFFF;
      crc16(&crc, p, n);
      return crc;
    }

    void stop(const State next) {
      phase = next;
      pending = None;
      txlen = used = head = 0;
      action = 0;
      arg = 0;
      arg32 = 0;
      entry[0] = 0;
    }

    void request(const Op op, const uint32_t at = 0, const char *name = nullptr, const uint16_t bytes = 0) {
      pending = op;
      offset = at;
      tx[0] = 1;
      tx[1] = op;
      store(tx + 2, session);
      store(tx + 6, ++seq);
      store(tx + 10, at);
      const uint16_t n = bytes ? bytes : name ? strlen(name) : 0;
      if (n) memcpy(tx + Header, name, n);
      const uint16_t crc = checksum(tx, Header + n);
      tx[Header + n] = uint8_t(crc);
      tx[Header + n + 1] = uint8_t(crc >> 8);
      txlen = Header + n + 2;
      sent = tries = 0;
      timing_tx = false;
      tx_escape = false;
    }

    void fail(const Failure why) {
      failure = why;
      // Count unescaped frame bytes, excluding the two delimiters.
      failure_length = txlen;
      failure_sent = !sent ? 0 : sent > txlen ? txlen : sent - 1;
      stop(Fault);
    }

    void accept(const uint32_t now) {
      if (received < Header + 2 || rx[0] != 1
          || checksum(rx, received - 2) != (rx[received - 2] | uint16_t(rx[received - 1]) << 8)) {
        if (received) ++rx_errors;
        return;
      }
      const uint32_t id = load(rx + 2);
      const uint16_t n = received - Header - 2;
      const uint8_t *data = rx + Header;
      if (rx[1] == Ready && id && !n && !load(rx + 6)) {
        if (phase == Fault || id == session) return;
        if (phase == Active || phase == Opening) { fail(SessionChanged); return; }
        stop(Discovering);
        session = id;
        seq = 0;
        request(Hello);
        return;
      }
      if (!pending || id != session || load(rx + 6) != seq || load(rx + 10) != offset) return;
      if (rx[1] == 0x7F) { fail(Rejected); return; }
      if (pending == Event && rx[1] == Control) {
        if (!n || n > 101) return;
        const uint8_t act = data[0];
        const uint16_t pay = n - 1;
        if (act == ActStart || act == ActFlashMcu) {
          if (!pay || pay > 96 || memchr(data + 1, 0, pay)) return;
          memcpy(entry, data + 1, pay);
          entry[pay] = 0;
        }
        else if (act == ActStartAt) {
          if (pay < 5 || pay > 100 || memchr(data + 5, 0, pay - 4)) return;
          arg32 = load(data + 1);
          memcpy(entry, data + 5, pay - 4);
          entry[pay - 4] = 0;
        }
        else if (act == ActGcode || act == ActStartLocal) {
          if (!pay || pay > 63 || memchr(data + 1, 0, pay)) return;
          memcpy(entry, data + 1, pay);
          entry[pay] = 0;
        }
        else if (act == ActPause || act == ActResume || act == ActCancel || act == ActCooldown
                 || act == ActUserConfirm || act == ActQuickStop || act == ActEStop) {
          if (pay != 0) return;
        }
        else if (act == ActSetHotend || act == ActSetBed || act == ActSetFeedrate
                 || act == ActSetFlow || act == ActBabystepZ || act == ActSdList) {
          if (pay != 2) return;
          arg = int16_t(load16(data + 1));
        }
        else if (act == ActSetFan || act == ActSetLeveling) {
          if (pay != 1) return;
          arg = data[1];
        }
        else return;
        action = act;
      }
      else if (rx[1] != pending) return;
      switch (pending) {
        case Hello: {
          const size_t d = strnlen((const char*)data, n);
          if (!d || d > 32 || n < d + 4 || data[d + 1] != 1) return;
          const char *label = (const char*)data + d + 2;
          const size_t v = strnlen(label, n - d - 2);
          if (!v || v > 32 || v >= n - d - 2) return;
          memcpy(device, data, d + 1);
          memcpy(volume, label, v + 1);
          phase = Online;
        } break;
        case List:
          if (n > 96 || memchr(data, 0, n)) return;
          memcpy(entry, data, n);
          entry[n] = 0;
          phase = Online;
          break;
        case Open:
          if (n != 4) return;
          length = load(data);
          position = 0;
          head = used = 0;
          phase = Active;
          break;
        case Read:
          if (offset != position + used || n != (length - offset < block ? length - offset : block)) return;
          for (uint16_t i = 0; i < n; ++i) cache[(head + used++) % capacity] = data[i];
          break;
        case Event: break;
        case Close: phase = Online; break;
        default: if (n) return;
      }
      pending = None;
      txlen = 0;
      stamp = now;
    }

  public:
    State state() const { return phase; }
    const char* filename() const { return entry; }
    const char* action_text() const { return entry; }
    int16_t action_arg() const { return arg; }
    uint32_t action_offset() const { return arg32; }
    const char* device_name() const { return device; }
    const char* volume_name() const { return volume; }
    uint32_t index() const { return position; }
    uint32_t size() const { return length; }
    uint16_t available() const { return used; }

    void receive(const uint8_t c, const uint32_t now) {
      if (c == Flag) {
        if (!discard && !escaped) accept(now);
        received = 0;
        discard = escaped = false;
      }
      else if (!discard) {
        if (received == sizeof(rx)) { discard = true; ++rx_errors; }
        else if (!escaped && c == Escape) escaped = true;
        else {
          rx[received++] = escaped ? c ^ 0x20 : c;
          escaped = false;
        }
      }
    }

    // Only call when the transport can accept a byte. Negative means idle.
    int16_t transmit(const uint32_t now) {
      if (!txlen || sent > txlen + 1) return -1;
      if (!sent) { ++sent; return Flag; }
      if (sent == txlen + 1) { ++sent; stamp = now; return Flag; }
      const uint8_t c = tx[sent - 1];
      if (!tx_escape && (c == Escape || c == Flag)) { tx_escape = true; return Escape; }
      ++sent;
      if (tx_escape) { tx_escape = false; return c ^ 0x20; }
      return c;
    }

    void tick(const uint32_t now, const bool writable=false) {
      if (pending) {
        if (sent <= txlen + 1) {
          // A delayed producer is not a stalled UART. If space is available
          // the caller will continue this exact frame (including any escape).
          if (writable || !timing_tx) { stamp = now; timing_tx = true; }
          else if (now - stamp >= 800) fail(TxStalled);
        }
        else if (now - stamp >= 200) {
          if (++tries > 3) fail(NoResponse);
          else { ++retries; sent = 0; timing_tx = false; }
        }
        return;
      }
      if (phase == Active && capacity - used >= block && position + used < length)
        request(Read, position + used);
      else if ((phase == Active || phase == Online) && now - stamp >= 750)
        request(Ping);
    }

    bool can_event() const { return !action && !pending && (phase == Online || phase == Active); }

    bool event(const Telemetry &t) {
      if (!can_event()) return false;
      uint8_t buf[96];
      buf[0] = t.state;
      buf[1] = t.percent;
      buf[2] = uint8_t(t.delta);
      buf[3] = t.buttons;
      store16(buf + 4, uint16_t(t.nozzle_temp));
      store16(buf + 6, uint16_t(t.nozzle_target));
      store16(buf + 8, uint16_t(t.bed_temp));
      store16(buf + 10, uint16_t(t.bed_target));
      store(buf + 12, uint32_t(t.pos_x));
      store(buf + 16, uint32_t(t.pos_y));
      store(buf + 20, uint32_t(t.pos_z));
      store16(buf + 24, uint16_t(t.z_offset));
      store16(buf + 26, t.feedrate);
      store16(buf + 28, t.flowrate);
      buf[30] = t.fan_speed;
      buf[31] = t.flags;
      store(buf + 32, t.elapsed_s);
      store(buf + 36, t.cmd_sdpos);
      store(buf + 40, uint32_t(t.pos_e));
      buf[44] = t.flags2;
      buf[45] = t.sd_entry_idx;
      store16(buf + 46, t.sd_entry_count);
      store(buf + 48, t.sd_entry_size);
      store(buf + 52, t.job_filesize);
      uint16_t len = telemetry_size;
      if (t.sd_name[0]) {
        const size_t nlen = strnlen(t.sd_name, 39);
        memcpy(buf + len, t.sd_name, nlen);
        len += uint16_t(nlen);
      }
      // v4 diagnostics share the optional filename space. Legacy UIs ignore index FF.
      else if (t.sd_entry_idx == 0xFF) {
        buf[56] = 0xD4;
        store(buf + 57, t.max_service_gap_ms);
        store(buf + 61, rx_errors);
        store(buf + 65, retries);
        store(buf + 69, t.link_pauses);
        buf[73] = t.pause_reason;
        buf[74] = 0xD5;
        buf[75] = t.diag.fault_reason;
        buf[76] = t.diag.fault_sent;
        buf[77] = t.diag.fault_length;
        buf[78] = t.diag.fault_letter;
        store16(buf + 79, t.diag.fault_code);
        store(buf + 81, t.diag.fault_ms);
        store(buf + 85, t.diag.fault_pos);
        store16(buf + 89, t.diag.gap_g28);
        store16(buf + 91, t.diag.gap_g29);
        store16(buf + 93, t.diag.gap_eeprom);
        len = 95;
      }
      request(Event, 0, reinterpret_cast<const char*>(buf), len);
      return true;
    }

    bool event(const uint8_t state, const uint8_t percent, const int8_t delta, const bool pressed) {
      Telemetry t;
      t.state = state;
      t.percent = percent;
      t.delta = delta;
      t.buttons = pressed ? 1 : 0;
      return event(t);
    }

    uint8_t take_action() {
      const uint8_t result = action;
      action = 0;
      return result;
    }

    bool list(const uint32_t cursor) {
      if (phase != Online || (pending && pending != Ping)) return false;
      phase = Listing;
      request(List, cursor);
      return true;
    }

    bool open(const char *name) {
      if (phase != Online || (pending && pending != Ping && pending != Event) || !name || !*name || strlen(name) > 96) return false;
      phase = Opening;
      request(Open, 0, name);
      return true;
    }

    bool seek(const uint32_t at) {
      if (phase != Active || at > length) return false;
      stop(Active);
      position = at;
      return true;
    }

    int16_t get() {
      if (phase != Active) return phase == Fault ? Failed : Wait;
      if (position == length) return End;
      if (!used) return Wait;
      const uint8_t c = cache[head];
      head = (head + 1) % capacity;
      --used;
      ++position;
      return c;
    }

    void close() {
      if (phase == Active || phase == Opening) {
        stop(Closing);
        request(Close);
      }
    }

    // Build an escaped, CRC16-protected emergency FaultMsg (0xE1) wire frame.
    uint16_t encode_fault(uint8_t *wire, const uint16_t cap, const char *msg) const {
      uint8_t raw[Header + 96 + 2];
      raw[0] = 1;
      raw[1] = FaultMsg;
      store(raw + 2, session);
      store(raw + 6, 0);
      store(raw + 10, 0);
      uint16_t n = 0;
      if (msg) {
        while (n < 96 && msg[n]) {
          raw[Header + n] = uint8_t(msg[n]);
          ++n;
        }
      }
      const uint16_t crc = checksum(raw, Header + n);
      raw[Header + n] = uint8_t(crc);
      raw[Header + n + 1] = uint8_t(crc >> 8);
      const uint16_t raw_len = Header + n + 2;
      uint16_t out = 0;
      if (cap < 2) return 0;
      wire[out++] = Flag;
      for (uint16_t i = 0; i < raw_len; ++i) {
        uint8_t c = raw[i];
        if (c == Flag || c == Escape) {
          if (out + 2 >= cap) return 0;
          wire[out++] = Escape;
          c ^= 0x20;
        }
        else if (out + 1 >= cap) return 0;
        wire[out++] = c;
      }
      wire[out++] = Flag;
      return out;
    }

    // The owner must terminate the old job before allowing rediscovery.
    void acknowledge_fault() {
      if (phase == Fault) {
        stop(Offline);
        session = 0; // A server that missed HELLO is still advertising its original session.
      }
    }
  };
}
