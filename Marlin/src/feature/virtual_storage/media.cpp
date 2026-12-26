// SPDX-License-Identifier: GPL-3.0-or-later
#include "../../inc/MarlinConfig.h"

#if ENABLED(VIRTUAL_STORAGE)

#include "client.h"
#include "controls.h"
#include "../../MarlinCore.h"
#include "../../sd/cardreader.h"
#include "../../lcd/marlinui.h"
#include "../../module/printcounter.h"
#include "../../module/temperature.h"
#include "../../module/motion.h"
#include "../../module/planner.h"
#include "../../gcode/gcode.h"
#include "../../gcode/queue.h"
#if HAS_BED_PROBE
  #include "../../module/probe.h"
#endif
#if ENABLED(BABYSTEPPING)
  #include "../babystep.h"
#endif
#if HAS_LEVELING
  #include "../bedlevel/bedlevel.h"
#endif
#if ENABLED(ADVANCED_PAUSE_FEATURE)
  #include "../pause.h"
#endif
#if HAS_FILAMENT_SENSOR
  #include "../runout.h"
#endif

CardReader::PauseCause CardReader::virtual_queued_pause = CardReader::PauseCause::None;
CardReader::PauseCause CardReader::virtual_pause_cause = CardReader::PauseCause::None;
uint32_t CardReader::virtual_committed_pos = 0;

namespace {
  using VirtualStorage::Client;
  Client source;
  bool start_pending;
  uint32_t start_offset;
  char selected[97];
  millis_t last_event, error_time, reconnect_time;
  bool report_error;
  VirtualStorage::Encoder encoder;

  // Lazy non-blocking MCU SD directory streamer
  bool sd_scan_active;
  uint16_t sd_scan_cursor, sd_scan_total;
  uint8_t sd_scan_out_idx;

  // Non-blocking brick-proof MCU OTA staging to /STM32F4_UPDATE/FWxxxxxx.BIN
  enum FwState : uint8_t { FwIdle, FwOpening, FwWriting, FwRebooting };
  FwState fw_state = FwIdle;
  MediaFile fw_dir, fw_file;
  uint32_t fw_total, fw_written;
  uint16_t fw_crc;
  millis_t fw_reboot_at;

  void fw_abort(const char *msg) {
    if (fw_file.isOpen()) {
      fw_file.close();
      MediaFile::remove(&fw_dir, "STAGING.TMP");
    }
    if (fw_dir.isOpen()) fw_dir.close();
    if (source.state() == Client::Active || source.state() == Client::Opening) source.close();
    fw_state = FwIdle;
    fw_total = fw_written = 0;
    report_error = true;
    error_time = millis();
    SERIAL_ERROR_START();
    SERIAL_ECHOLN(msg);
  }

  bool fw_open_update_dir(MediaFile &root_dir) {
    // Try opening existing STM32F4_UPDATE (LFN or matching DOS short name)
    if (fw_dir.open(&root_dir, "STM32F4_UPDATE", O_READ)) return true;
    root_dir.rewind();
    dir_t p;
    while (root_dir.readDir(&p, card.longFilename) > 0) {
      if (!DIR_IS_SUBDIR(&p)) continue;
      char dos[13];
      MediaFile::dirName(p, dos);
      if (!strcasecmp(card.longFilename, "STM32F4_UPDATE") || !strcasecmp(dos, "STM32F~1")) {
        if (fw_dir.open(&root_dir, dos, O_READ)) return true;
      }
    }
    return fw_dir.mkdir(&root_dir, "STM32F4_UPDATE");
  }

  void fw_clean_old_bins() {
    fw_dir.rewind();
    dir_t p;
    while (fw_dir.readDir(&p, nullptr) > 0) {
      if (!DIR_IS_FILE(&p)) continue;
      char dos[13];
      MediaFile::dirName(p, dos);
      const size_t n = strlen(dos);
      if (n > 4 && !strcasecmp(dos + n - 4, ".BIN")) {
        MediaFile::remove(&fw_dir, dos);
      }
    }
  }

  // Binary RX must never pass through the host emergency G-code parser.
  #ifdef HAL_STM32
    HardwareSerial link_port(CAT(USART, VIRTUAL_STORAGE_SERIAL_PORT));
  #else
    auto &link_port = CAT(Serial, VIRTUAL_STORAGE_SERIAL_PORT);
  #endif

  VirtualStorage::Telemetry heartbeat;
  millis_t last_service, max_gap;
  uint32_t link_pauses;
  bool servicing, link_park_pending;
  VirtualStorage::LinkDiagnostics diag;

  void receive_link(const millis_t now, const bool eeprom=false) {
    if (last_service) {
      const millis_t gap = now - last_service;
      if (gap > max_gap) max_gap = gap;
      const uint16_t ms = gap > 65535 ? 65535 : gap;
      if (eeprom && ms > diag.gap_eeprom) diag.gap_eeprom = ms;
      if (ms > diag.gap_g28 && parser.is_command('G', 28)) diag.gap_g28 = ms;
      if (ms > diag.gap_g29 && parser.is_command('G', 29)) diag.gap_g29 = ms;
    }
    last_service = now;
    for (uint16_t budget = 256; budget && link_port.available(); --budget) {
      const int c = link_port.read();
      if (c >= 0) source.receive(c, now);
    }
  }

  void transmit_link(const millis_t now) {
    int room = link_port.availableForWrite();
    source.tick(now, room > 0);
    for (; room > 0; --room) {
      const int16_t c = source.transmit(now);
      if (c < 0) break;
      link_port.write(uint8_t(c));
    }
  }

  void pack_sd_name(char *dst, const size_t cap, const char *dos_name, const char *long_name) {
    if (!dos_name || !*dos_name) { dst[0] = 0; return; }
    if (!long_name || !*long_name || !strcmp(dos_name, long_name)) {
      strlcpy(dst, dos_name, cap);
      return;
    }
    const size_t dn = strlen(dos_name);
    if (dn + 2 >= cap) {
      strlcpy(dst, dos_name, cap);
      return;
    }
    memcpy(dst, dos_name, dn);
    dst[dn] = '\t';
    strlcpy(dst + dn + 1, long_name, cap - dn - 1);
  }
}

const char* CardReader::virtualFilename() { return selected; }

void CardReader::virtualInit() {
  #if ENABLED(VIRTUAL_STORAGE_ENCODER)
    SET_INPUT_PULLUP(VIRTUAL_STORAGE_EN1_PIN);
    SET_INPUT_PULLUP(VIRTUAL_STORAGE_EN2_PIN);
    SET_INPUT_PULLUP(VIRTUAL_STORAGE_ENC_PIN);
  #endif
  link_port.begin(VIRTUAL_STORAGE_BAUDRATE);
}

void CardReader::virtualNotifyKill(FSTR_P const err, FSTR_P const comp) {
  char msg[96];
  size_t pos = 0;
  const char *e = err ? FTOP(err) : nullptr;
  const char *c = comp ? FTOP(comp) : nullptr;
  if (e && *e) {
    while (pos < sizeof(msg) - 1 && e[pos]) { msg[pos] = e[pos]; ++pos; }
  }
  else {
    static const char fallback[] = "Printer Halted";
    for (size_t i = 0; fallback[i] && pos < sizeof(msg) - 1; ++i) msg[pos++] = fallback[i];
  }
  if (c && *c && pos + 3 < sizeof(msg)) {
    msg[pos++] = ':';
    msg[pos++] = ' ';
    for (size_t i = 0; c[i] && pos < sizeof(msg) - 1; ++i) msg[pos++] = c[i];
  }
  msg[pos] = 0;
  uint8_t wire[2 * (14 + 96 + 2) + 2];
  const uint16_t n = source.encode_fault(wire, sizeof(wire), msg);
  if (!n) return;
  // Send twice so even if a previous TX frame was interrupted, the second frame decodes cleanly.
  for (uint8_t rep = 0; rep < 2; ++rep) {
    link_port.write(wire, n);
    link_port.flush();
  }
}

void CardReader::selectVirtual(const char * const name) {
  if (flag.virtual_job || isPrinting() || flag.saving || flag.logging || marlin.printJobOngoing() || print_job_timer.isPaused()) {
    SERIAL_ERROR_MSG("Media busy");
    return;
  }
  if (isFileOpen()) closefile();
  if (!source.open(name)) {
    SERIAL_ERROR_MSG("Virtual storage unavailable");
    return;
  }
  strcpy(selected, name); // Bounded by Client::open
  IF_DISABLED(NO_SD_AUTOSTART, autofile_cancel());
  TERN_(HAS_MEDIA_SUBCALLS, file_subcall_ctr = 0);
  start_pending = false;
  start_offset = 0;
  sd_scan_active = false;
  flag.virtual_job = true;
  flag.virtual_open = false;
  flag.virtual_link_paused = false;
  flag.sdprintdone = false;
  sdpos = filesize = virtual_committed_pos = 0;
}

bool CardReader::deferVirtualStart(const bool start) {
  if (!flag.virtual_job || flag.virtual_open || flag.virtual_link_paused) return false;
  start_pending = start && source.state() == Client::Opening;
  return true;
}

void CardReader::virtualKeepAlive(const bool eeprom) {
  if (servicing || (source.state() != Client::Active && source.state() != Client::Online)) return;
  servicing = true;
  const millis_t now = millis();
  receive_link(now, eeprom);
  // Never replay clicks, SD list entries or queued commands. A CONTROL reply
  // remains pending until virtualTask consumes it in the normal idle loop.
  if (now - last_event >= 100 && last_event && source.event(heartbeat)) last_event = now;
  transmit_link(now);
  servicing = false;
}

void CardReader::virtualTask() {
  if (servicing) return;
  struct ServiceGuard {
    ServiceGuard() { servicing = true; }
    ~ServiceGuard() { servicing = false; }
  } guard;
  const millis_t now = millis();
  if (virtualAborting()) marlin.end_waiting();
  receive_link(now);

  if (link_park_pending && !queue.injected_commands_P) {
    link_park_pending = false;
    if (isStillPrinting()) {
      virtual_queued_pause = PauseCause::Link;
      queue.inject(F("M25"));
    }
  }

  // Control replies are accepted once, only in the corresponding job state.
  const uint8_t action = source.take_action();
  const int16_t arg = source.action_arg();
  const bool local_job = !flag.virtual_job && isFileOpen();
  using namespace VirtualStorage;

  if (action == ActFlashMcu && fw_state == FwIdle && !flag.virtual_job && !isFileOpen()
      && !marlin.printJobOngoing() && !print_job_timer.isPaused()) {
    sd_scan_active = false;
    if (!isMounted()) mount(false);
    if (!isMounted()) {
      fw_abort("MCU OTA: No TF card");
    }
    else if (!fw_open_update_dir(root)) {
      fw_abort("MCU OTA: Cannot open STM32F4_UPDATE");
    }
    else if (!fw_file.open(&fw_dir, "STAGING.TMP", O_CREAT | O_WRITE | O_TRUNC)) {
      fw_abort("MCU OTA: Cannot create staging file");
    }
    else if (!source.open(source.action_text())) {
      fw_abort("MCU OTA: Virtual open failed");
    }
    else {
      fw_state = FwOpening;
      fw_total = fw_written = 0;
      fw_crc = 0xFFFF;
      SERIAL_ECHOLNPGM("MCU OTA: Downloading ", source.action_text());
    }
  }
  else if (action == ActStart && fw_state == FwIdle && !flag.virtual_job && !isFileOpen() && !marlin.printJobOngoing()) {
    selectVirtual(source.filename());
    deferVirtualStart(true);
  }
  else if (action == ActStartAt && fw_state == FwIdle && !flag.virtual_job && !isFileOpen() && !marlin.printJobOngoing()) {
    const uint32_t req_off = source.action_offset();
    selectVirtual(source.filename());
    if (flag.virtual_job) {
      start_offset = req_off;
      deferVirtualStart(true);
    }
  }
  else if (action == ActStartLocal && fw_state == FwIdle && !flag.virtual_job && !isFileOpen() && !marlin.printJobOngoing()) {
    sd_scan_active = false;
    if (!isMounted()) mount(false);
    if (isMounted()) {
      cdroot();
      openAndPrintFile(source.action_text());
    }
  }
  else if (action == ActSdList && fw_state == FwIdle && !flag.virtual_job && !isFileOpen() && !marlin.printJobOngoing()) {
    if (!isMounted()) mount(false);
    if (isMounted()) {
      cdroot();
      const int16_t total = get_num_items();
      sd_scan_total = total > 0 ? uint16_t(total > 250 ? 250 : total) : 0;
      sd_scan_cursor = uint16_t(arg) < sd_scan_total ? uint16_t(arg) : sd_scan_total;
      sd_scan_out_idx = 0;
      sd_scan_active = true;
    }
    else {
      sd_scan_total = sd_scan_cursor = 0;
      sd_scan_out_idx = 0;
      sd_scan_active = true;
    }
  }
  else if ((flag.virtual_open || flag.virtual_link_paused || local_job) && !flag.abort_sd_printing
           && (action == ActPause || action == ActResume || action == ActCancel)) {
    if (action == ActPause && isPrinting() && !queue.injected_commands_P) {
      virtual_queued_pause = PauseCause::Control;
      queue.inject(F("M25"));
    }
    if (action == ActResume && !isPrinting() && !flag.virtual_link_paused) {
      // M125 runs inside the queue dispatcher. A queued M24 can't release its wait.
      const ResumeAction action_on_resume = flag.virtual_job
        ? resume_action(flag.virtual_park_wait, TERN0(HAS_RESUME_CONTINUE, marlin.wait_for_user))
        : (TERN0(HAS_RESUME_CONTINUE, marlin.wait_for_user) ? ResumeAction::ConfirmPark : ResumeAction::QueueM24);
      if (action_on_resume == ResumeAction::ConfirmPark) {
        TERN_(HAS_RESUME_CONTINUE, marlin.user_resume());
      }
      else if (action_on_resume == ResumeAction::QueueM24 && !queue.injected_commands_P)
        queue.inject(F("M24"));
    }
    if (action == ActCancel) {
      flag.virtual_link_paused = false;
      flag.abort_sd_printing = true;
      marlin.end_waiting();
    }
  }
  else if (action == ActGcode) {
    if (!queue.injected_commands[0]) queue.inject(source.action_text());
  }
  else if (action == ActSetHotend) {
    #if HAS_HOTEND
      const int16_t tgt = constrain(arg, int16_t(0), int16_t(thermalManager.hotend_max_target(0)));
      thermalManager.setTargetHotend(tgt, 0);
    #else
      UNUSED(arg);
    #endif
  }
  else if (action == ActSetBed) {
    #if HAS_HEATED_BED
      const int16_t tgt = constrain(arg, int16_t(0), int16_t(BED_MAX_TARGET));
      thermalManager.setTargetBed(tgt);
    #else
      UNUSED(arg);
    #endif
  }
  else if (action == ActSetFan) {
    #if HAS_FAN
      thermalManager.set_fan_speed(0, uint8_t(constrain(arg, int16_t(0), int16_t(255))));
    #else
      UNUSED(arg);
    #endif
  }
  else if (action == ActSetFeedrate) {
    motion.feedrate_percentage = constrain(arg, int16_t(10), int16_t(500));
  }
  else if (action == ActSetFlow) {
    #if HAS_EXTRUDERS
      planner.set_flow(0, constrain(arg, int16_t(10), int16_t(250)));
    #else
      UNUSED(arg);
    #endif
  }
  else if (action == ActBabystepZ) {
    const float req_mm = constrain(arg, int16_t(-50), int16_t(50)) * 0.01f;
    float applied_mm = req_mm;
    #if HAS_BED_PROBE
      const float next_z = constrain(probe.offset.z + req_mm, float(PROBE_OFFSET_ZMIN), float(PROBE_OFFSET_ZMAX));
      applied_mm = next_z - probe.offset.z;
      probe.offset.z = next_z;
    #endif
    #if ENABLED(BABYSTEPPING)
      if (applied_mm != 0.0f) babystep.add_mm(Z_AXIS, applied_mm);
    #else
      UNUSED(applied_mm);
    #endif
  }
  else if (action == ActSetLeveling) {
    #if HAS_LEVELING
      if (!arg || leveling_is_valid()) set_bed_leveling_enabled(arg != 0);
    #else
      UNUSED(arg);
    #endif
  }
  else if (action == ActCooldown) {
    thermalManager.cooldown();
  }
  else if (action == ActUserConfirm && !flag.virtual_link_paused) {
    #if M600_PURGE_MORE_RESUMABLE
      if (flag.virtual_m600_menu_wait) {
        pause_menu_response = PAUSE_RESPONSE_RESUME_PRINT;
        #if HAS_FILAMENT_SENSOR
          if (runout.filament_ran_out) runout.reset();
        #endif
      }
    #endif
    TERN_(HAS_RESUME_CONTINUE, marlin.user_resume());
  }
  else if (action == ActQuickStop) {
    motion.quickstop_stepper();
  }
  else if (action == ActEStop) {
    marlin.kill(F("Screen E-Stop"), nullptr, true);
  }

  // Pump non-blocking MCU OTA firmware download & SD write
  if (fw_state == FwRebooting) {
    if (ELAPSED(now, fw_reboot_at)) hal.reboot();
  }
  else if (fw_state == FwOpening) {
    if (source.state() == Client::Fault) {
      source.acknowledge_fault();
      fw_abort("MCU OTA: Link failed");
    }
    else if (source.state() == Client::Active) {
      fw_total = source.size();
      if (fw_total < 16384 || fw_total > 196608) {
        fw_abort("MCU OTA: Bad firmware size");
      }
      else {
        fw_state = FwWriting;
      }
    }
  }
  else if (fw_state == FwWriting) {
    if (source.state() == Client::Fault) {
      source.acknowledge_fault();
      fw_abort("MCU OTA: Transfer lost");
    }
    else if (source.available() > 0) {
      uint8_t buf[256];
      uint16_t n = 0;
      while (n < sizeof(buf)) {
        const int16_t c = source.get();
        if (c < 0) break;
        buf[n++] = uint8_t(c);
      }
      if (n) {
        #ifdef HAL_STM32
          if (fw_written == 0) {
            if (n < 8) { fw_abort("MCU OTA: Short header"); }
            else {
              const uint32_t sp = buf[0] | uint32_t(buf[1]) << 8 | uint32_t(buf[2]) << 16 | uint32_t(buf[3]) << 24;
              const uint32_t pc = buf[4] | uint32_t(buf[5]) << 8 | uint32_t(buf[6]) << 16 | uint32_t(buf[7]) << 24;
              if (sp < 0x20000400 || sp > 0x20010000 || (sp & 3) || pc < 0x08010000 || pc >= 0x08040000 || !(pc & 1)) {
                fw_abort("MCU OTA: Invalid STM32F401 vector table");
              }
            }
          }
        #endif
        if (fw_state == FwWriting) {
          crc16(&fw_crc, buf, n);
          if (fw_file.write(buf, n) != n) {
            fw_abort("MCU OTA: SD write error");
          }
          else {
            fw_written += n;
          }
        }
      }
    }
    if (fw_state == FwWriting && fw_written >= fw_total && source.get() == Client::End) {
      if (!fw_file.sync()) {
        fw_abort("MCU OTA: SD sync failed");
      }
      else {
        source.close();
        fw_clean_old_bins();
        char fname[16];
        snprintf(fname, sizeof(fname), "FW%04X%02X.BIN", uint16_t(fw_crc), uint8_t((now ^ fw_total) & 0xFF));
        const bool ok = fw_file.rename(&fw_dir, fname);
        fw_file.sync();
        fw_file.close();
        fw_dir.close();
        if (!ok) {
          fw_abort("MCU OTA: Rename failed");
        }
        else {
          SERIAL_ECHOLNPGM("MCU OTA ready: STM32F4_UPDATE/", fname, " - rebooting");
          fw_state = FwRebooting;
          fw_reboot_at = now + 400;
        }
      }
    }
  }

  // Auto-reconnect virtual file after link-loss pause
  if (flag.virtual_link_paused && !flag.abort_sd_printing && source.state() == Client::Online
      && now - reconnect_time >= 1000) {
    reconnect_time = now;
    source.open(selected);
  }

  #if ENABLED(VIRTUAL_STORAGE_ENCODER)
    const uint8_t ab = (READ(VIRTUAL_STORAGE_EN1_PIN) << 1) | READ(VIRTUAL_STORAGE_EN2_PIN);
    encoder.sample(now, ab, !READ(VIRTUAL_STORAGE_ENC_PIN), VIRTUAL_STORAGE_PULSES);
  #endif
  if (source.state() != Client::Active && source.state() != Client::Online) {
    encoder.clear();
  }

  const millis_t ev_period = sd_scan_active ? 25 : 100;
  if (now - last_event >= ev_period && source.can_event()) {
    if (now - error_time >= 6000) report_error = false;
    Telemetry t;
    const bool is_local = !flag.virtual_job && isFileOpen();
    if (fw_state != FwIdle) {
      t.state = 6; // BUSY (flashing MCU)
      t.percent = fw_total ? uint8_t((uint64_t(fw_written) * 100) / fw_total) : (fw_state == FwRebooting ? 100 : 0);
      t.job_filesize = fw_total;
      t.cmd_sdpos = fw_written;
    }
    else if (flag.virtual_job) {
      t.state = flag.sdprintdone ? 5
              : flag.virtual_link_paused ? 4
              : !flag.virtual_open ? 1
              : isPrinting() ? 3
              : print_job_timer.isPaused() ? 4 : 2;
      t.percent = percentDone();
      t.cmd_sdpos = virtual_committed_pos;
      t.job_filesize = filesize;
    }
    else if (is_local) {
      t.state = flag.sdprintdone ? 5
              : isPrinting() ? 3
              : print_job_timer.isPaused() ? 4 : 2;
      t.percent = percentDone();
      t.cmd_sdpos = getIndex();
      t.job_filesize = getFileSize();
    }
    else {
      t.state = marlin.printJobOngoing() ? 6 : report_error ? 7 : 0;
      t.percent = 0;
    }

    t.delta = encoder.steps;
    t.buttons = (encoder.clicked ? 1 : 0) | (encoder.long_pressed ? 2 : 0);
    #if HAS_HOTEND
      t.nozzle_temp = int16_t(LROUND(thermalManager.degHotend(0) * 10.0f));
      t.nozzle_target = int16_t(thermalManager.degTargetHotend(0));
    #endif
    #if HAS_HEATED_BED
      t.bed_temp = int16_t(LROUND(thermalManager.degBed() * 10.0f));
      t.bed_target = int16_t(thermalManager.degTargetBed());
    #endif
    t.pos_x = int32_t(LROUND(motion.position.x * 100.0f));
    t.pos_y = int32_t(LROUND(motion.position.y * 100.0f));
    t.pos_z = int32_t(LROUND(motion.position.z * 100.0f));
    #if HAS_EXTRUDERS
      t.pos_e = int32_t(LROUND(motion.position.e * 100.0f));
    #endif
    #if HAS_BED_PROBE
      t.z_offset = int16_t(LROUND(probe.offset.z * 100.0f));
    #elif ENABLED(BABYSTEP_DISPLAY_TOTAL)
      t.z_offset = int16_t(LROUND(babystep.axis_total[BS_TOTAL_IND(Z_AXIS)] * planner.mm_per_step[Z_AXIS] * 100.0f));
    #endif
    t.feedrate = uint16_t(motion.feedrate_percentage);
    t.flowrate = TERN(HAS_EXTRUDERS, uint16_t(planner.flow_percentage[0]), 100);
    t.fan_speed = TERN(HAS_FAN, fans[0].speed, 0);

    uint8_t fl = 0;
    if (motion.axis_was_homed(X_AXIS)) fl |= 0x01;
    if (motion.axis_was_homed(Y_AXIS)) fl |= 0x02;
    if (motion.axis_was_homed(Z_AXIS)) fl |= 0x04;
    if (TERN0(HAS_LEVELING, planner.leveling_active)) fl |= 0x08;
    if (TERN0(HAS_LEVELING, leveling_is_valid())) fl |= 0x10;
    if (TERN0(HAS_RESUME_CONTINUE, marlin.wait_for_user) || flag.virtual_m600_menu_wait) fl |= 0x20;
    if (TERN0(HAS_HOTEND, !thermalManager.tooColdToExtrude(0))) fl |= 0x40;
    if (planner.has_blocks_queued() || queue.has_commands_queued()) fl |= 0x80;
    t.flags = fl;

    uint8_t fl2 = 0;
    if (isMounted()) fl2 |= 0x01;
    if (is_local) fl2 |= 0x02;
    if (flag.virtual_link_paused) fl2 |= 0x04;
    #if HAS_EXTRUDERS
      if (gcode.axis_is_relative(E_AXIS)) fl2 |= 0x08;
    #endif
    if (gcode.axis_is_relative(X_AXIS)) fl2 |= 0x10;
    if (fw_state != FwIdle) fl2 |= 0x20;
    t.flags2 = fl2;
    t.elapsed_s = uint32_t(print_job_timer.duration());

    // Stream one MCU SD entry per EVENT when browsing, or report active local filename
    if (sd_scan_active) {
      bool found = false;
      if (isMounted() && !flag.virtual_job && !isFileOpen()) {
        while (sd_scan_cursor < sd_scan_total && sd_scan_out_idx < 128) {
          dir_t metadata{};
          workDir.rewind();
          filename[0] = 0;
          selectByIndex(workDir, int16_t(sd_scan_cursor++), &metadata);
          hal.watchdog_refresh();
          if (flag.filenameIsDir || !filename[0]) continue;
          pack_sd_name(t.sd_name, sizeof(t.sd_name), filename, longest_filename());
          t.sd_entry_idx = sd_scan_out_idx++;
          t.sd_entry_count = sd_scan_total;
          t.sd_entry_size = metadata.fileSize;
          // No print is open while listing. Reuse its size slot for sortable FAT time.
          t.job_filesize = uint32_t(metadata.lastWriteDate) << 16 | metadata.lastWriteTime;
          found = true;
          break;
        }
      }
      if (!found) {
        t.sd_entry_idx = 0xFE; // End of scan
        t.sd_entry_count = sd_scan_out_idx;
        sd_scan_active = false;
      }
    }
    else if (is_local) {
      t.sd_entry_idx = 0xFD;
      strlcpy(t.sd_name, longest_filename(), sizeof(t.sd_name));
    }

    t.max_service_gap_ms = max_gap;
    t.link_pauses = link_pauses;
    t.diag = diag;
    t.pause_reason = uint8_t(virtual_pause_cause);
    if (source.event(t)) {
      heartbeat = t;
      heartbeat.delta = heartbeat.buttons = 0;
      if (heartbeat.sd_entry_idx < 128) heartbeat.job_filesize = 0;
      heartbeat.sd_entry_idx = 0xFF;
      heartbeat.sd_name[0] = 0;
      encoder.clear();
      last_event = now;
    }
  }

  transmit_link(now);

  if (fw_state != FwIdle) return;

  if (source.state() == Client::Fault) {
    if (flag.virtual_job && !flag.sdprintdone) {
      report_error = true;
      error_time = now;
    }
    if (!flag.virtual_job || flag.sdprintdone) {
      source.acknowledge_fault();
    }
    else if (flag.virtual_link_paused) {
      // Reconnect OPEN failed; keep paused and retry later unless aborted
      source.acknowledge_fault();
      reconnect_time = now;
    }
    else if (!flag.virtual_open && !flag.abort_sd_printing) {
      start_pending = flag.virtual_job = false;
      start_offset = 0;
      source.acknowledge_fault();
      SERIAL_ERROR_MSG("Virtual file open failed");
    }
    else if (!flag.abort_sd_printing) {
      // Link lost mid-print: auto-pause & park so we can resume seamlessly on reconnect!
      flag.virtual_open = false;
      flag.virtual_link_paused = true;
      ++link_pauses;
      diag.fault_reason = source.failure;
      diag.fault_sent = source.failure_sent;
      diag.fault_length = source.failure_length;
      diag.fault_letter = parser.command_letter;
      diag.fault_code = parser.codenum;
      diag.fault_ms = now;
      diag.fault_pos = virtual_committed_pos;
      virtual_pause_cause = PauseCause::Link;
      reconnect_time = now;
      source.acknowledge_fault();
      link_park_pending = isPrinting() && queue.injected_commands_P;
      if (isPrinting() && !link_park_pending) {
        virtual_queued_pause = PauseCause::Link;
        queue.inject(F("M25"));
      }
      SERIAL_ECHOLNPGM("Virtual storage link lost - paused for reconnect");
    }
    return;
  }

  if (source.state() != Client::Active || flag.virtual_open || flag.abort_sd_printing) return;

  if (flag.virtual_link_paused) {
    if (source.size() == filesize && virtual_committed_pos <= filesize && source.seek(virtual_committed_pos)) {
      sdpos = virtual_committed_pos;
      flag.virtual_open = flag.reset_virtual_line = true;
      flag.virtual_link_paused = false;
      report_error = false;
      SERIAL_ECHOLNPGM("Virtual storage reconnected - ready to resume");
    }
    else {
      flag.virtual_link_paused = false;
      flag.abort_sd_printing = true;
      marlin.end_waiting();
      SERIAL_ERROR_MSG("Virtual file changed during disconnect");
    }
    return;
  }

  filesize = source.size();
  if (start_offset > 0 && start_offset <= filesize && source.seek(start_offset)) {
    sdpos = virtual_committed_pos = start_offset;
  }
  else {
    sdpos = virtual_committed_pos = 0;
  }
  start_offset = 0;
  flag.virtual_open = flag.reset_virtual_line = true;
  SERIAL_ECHOLNPGM(STR_SD_FILE_OPENED, selected, STR_SD_SIZE, filesize);
  SERIAL_ECHOLNPGM(STR_SD_FILE_SELECTED);
  ui.set_status(selected);
  TERN_(SET_PROGRESS_PERCENT, ui.set_progress(filesize ? uint8_t((uint64_t(sdpos) * 100) / filesize) : 0));
  if (start_pending) {
    start_pending = false;
    startOrResumeFilePrinting();
    marlin.startOrResumeJob();
  }
}

void CardReader::closeVirtual() {
  source.close();
  link_park_pending = false;
  start_pending = flag.virtual_open = flag.virtual_link_paused = false;
  start_offset = virtual_committed_pos = 0;
  if (!flag.sdprinting) flag.virtual_job = false;
}

int16_t CardReader::getVirtual() {
  const int16_t c = source.get();
  sdpos = source.index();
  return c;
}

void CardReader::seekVirtual(const uint32_t at) {
  if (!source.seek(at)) return;
  sdpos = virtual_committed_pos = at;
  flag.reset_virtual_line = true;
}

#endif // VIRTUAL_STORAGE
