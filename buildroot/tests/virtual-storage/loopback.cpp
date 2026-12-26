// SPDX-License-Identifier: GPL-3.0-or-later
// Host-only integration test. Run via loopback.sh with the screen checkout.
#include "Marlin/src/feature/virtual_storage/client.h"
#include "Marlin/src/feature/virtual_storage/controls.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <signal.h>
#include <string>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

using VirtualStorage::Client;
using Bytes = std::vector<uint8_t>;
static Client client;
static uint32_t now = UINT32_MAX - 100;
static int master;
static pid_t server;

static Bytes response() {
  Bytes data;
  pollfd fd = { master, POLLIN, 0 };
  do {
    assert(poll(&fd, 1, 2000) == 1);
    uint8_t c;
    assert(read(master, &c, 1) == 1);
    data.push_back(c);
  } while (data.size() < 2 || data.back() != 0x7E);
  return data;
}

static void feed(const Bytes &bytes) {
  for (const auto c : bytes) client.receive(c, now);
}

static Bytes send_request() {
  client.tick(now);
  Bytes wire;
  for (;;) {
    const int16_t c = client.transmit(now);
    if (c < 0) break;
    wire.push_back(c);
  }
  assert(!wire.empty());
  assert(write(master, wire.data(), wire.size()) == ssize_t(wire.size()));
  return response();
}

static void exchange() { feed(send_request()); }

static void launch(const char *exe, const char *root) {
  int slave;
  char path[128];
  assert(openpty(&master, &slave, path, nullptr, nullptr) == 0);
  server = fork();
  assert(server >= 0);
  if (!server) {
    close(master);
    close(slave);
    execl(exe, exe, path, root, getenv("MARLIN_TEST_UI"), nullptr);
    _exit(127);
  }
  feed(response());
  close(slave);
}

static void shutdown_server() {
  close(master);
  kill(server, SIGTERM);
  waitpid(server, nullptr, 0);
}

static void test_controls() {
  using namespace VirtualStorage;
  assert(resume_action(true, true) == ResumeAction::ConfirmPark);
  assert(resume_action(false, false) == ResumeAction::QueueM24);
  assert(resume_action(false, true) == ResumeAction::Ignore);
  assert(resume_action(true, false) == ResumeAction::Ignore);
  Encoder e;
  for (const int ab : {3, 2, 3, 2, 0, 1, 3}) e.sample(0, ab, false, 4);
  assert(e.steps == 1);
  e.clear();
  for (const int ab : {1, 0, 2, 3}) e.sample(0, ab, false, 4);
  assert(e.steps == -1);
  e.clear();
  // Short click fires on debounced release after clock wrap; bounces are ignored.
  e.sample(UINT32_MAX - 20, 3, true, 4);
  e.sample(UINT32_MAX - 18, 3, false, 4);
  e.sample(UINT32_MAX - 10, 3, true, 4);
  e.sample(18, 3, true, 4);
  assert(!e.clicked && !e.long_pressed);
  e.sample(19, 3, true, 4); // Debounced down at t=19 (press_time=19)
  assert(!e.clicked && !e.long_pressed);
  e.sample(100, 3, false, 4);
  e.sample(129, 3, false, 4);
  assert(!e.clicked);
  e.sample(130, 3, false, 4); // Debounced release -> short click
  assert(e.clicked && !e.long_pressed);
  e.clear();
  // Long press fires at >= 650ms hold and suppresses short click on release.
  e.sample(200, 3, true, 4);
  e.sample(230, 3, true, 4); // Debounced down at t=230
  e.sample(879, 3, true, 4);
  assert(!e.long_pressed && !e.clicked);
  e.sample(880, 3, true, 4);
  assert(e.long_pressed && !e.clicked);
  e.clear();
  e.sample(900, 3, false, 4);
  e.sample(930, 3, false, 4);
  assert(!e.clicked && !e.long_pressed);
  puts("PASS encoder detents, bounce, short click, long press, clock wrap and park resume routing");
}

int main(int argc, char **argv) {
  test_controls();
  assert(argc == 3);
  std::string path = std::string(argv[2]) + "/part.gcode";
  FILE *out = fopen(path.c_str(), "wb");
  assert(out);
  for (int i = 0; i < 10003; ++i) fputc(i & 255, out);
  fclose(out);
  assert(symlink("part.gcode", (std::string(argv[2]) + "/link.gcode").c_str()) == 0);

  launch(argv[1], argv[2]);
  assert(client.state() == Client::Discovering);
  exchange();
  assert(!strcmp(client.device_name(), "F1C100s") && !strcmp(client.volume_name(), "Local"));
  assert(client.list(0));
  exchange();
  assert(!strcmp(client.filename(), "part.gcode"));
  assert(client.list(1));
  exchange();
  assert(!*client.filename());
  if (getenv("MARLIN_TEST_UI")) {
    auto send_tel = [](uint8_t st, uint8_t pct, int8_t turn, uint8_t btns,
                       uint8_t sd_idx = 0xFF, const char *sd_name = nullptr) {
      VirtualStorage::Telemetry t;
      t.state = st;
      t.percent = pct;
      t.delta = turn;
      t.buttons = btns;
      t.nozzle_temp = 2055;
      t.nozzle_target = 200;
      t.bed_temp = 602;
      t.bed_target = 60;
      t.pos_x = 11750;
      t.pos_y = 11750;
      t.pos_z = 20;
      t.z_offset = -275;
      t.feedrate = 100;
      t.flowrate = 100;
      t.fan_speed = 128;
      t.flags = 0x5F; // XYZ homed + ABL on/valid + can_extrude
      t.flags2 = 0x01; // MCU SD mounted
      t.elapsed_s = 125;
      t.sd_entry_idx = sd_idx;
      if (sd_idx < 128) t.job_filesize = 0x59A10000UL + sd_idx;
      if (sd_idx == 0xFE) t.sd_entry_count = 2;
      if (sd_name) snprintf(t.sd_name, sizeof t.sd_name, "%s", sd_name);
      assert(client.event(t));
      exchange();
      usleep(120000);
    };
    // Initial sync to Dashboard (tile 0 = PRINT)
    send_tel(0, 0, 0, 0);
    // Navigate Dashboard -> TEMP (tile 1) -> edit Nozzle Target (+1 detent = +5C -> 205C)
    send_tel(0, 0, 1, 1); // Move to TEMP tile and open TEMP page
    send_tel(0, 0, 0, 1); // Enter live edit on Nozzle Target (row 0)
    send_tel(0, 0, 1, 0); // Turn +1 -> 205C
    assert(client.event(0, 0, 0, false));
    exchange();
    assert(client.take_action() == VirtualStorage::ActSetHotend);
    assert(client.action_arg() == 205);
    usleep(120000);
    // Exit edit (click) and long-press Back to Dashboard
    send_tel(0, 0, 0, 1);
    send_tel(0, 0, 0, 2); // Long press -> Back to Dashboard
    // Move to PRINT tile (tile 0) -> open PAGE_MEDIA -> select MCU TF Card (row 1)
    send_tel(0, 0, -1, 1); // Open PAGE_MEDIA (row 0 = Screen Storage, row 1 = MCU TF Card)
    send_tel(0, 0, 1, 1);  // Select MCU TF Card -> sends ActSdList
    assert(client.event(0, 0, 0, false));
    exchange();
    assert(client.take_action() == VirtualStorage::ActSdList);
    usleep(120000);
    // Newer FAT timestamp must win even though the older file sorts first by name.
    send_tel(0, 0, 0, 0, 0, "AAA.GCO\taaa.gcode");
    send_tel(0, 0, 0, 0, 1, "CUBE~1.GCO\t实体34.gcode");
    send_tel(0, 0, 0, 0, 0xFE, nullptr);
    send_tel(0, 0, 0, 1); // Select row 0 -> open Confirm
    send_tel(0, 0, 1, 1); // Confirm -> sends ActStartLocal("CUBE~1.GCO")
    assert(client.event(0, 0, 0, false));
    exchange();
    assert(client.take_action() == VirtualStorage::ActStartLocal);
    assert(!strcmp(client.action_text(), "CUBE~1.GCO"));
    usleep(120000);
    // Long-press Back to PAGE_MEDIA -> select Screen Storage (row 0) -> select part.gcode -> Start
    send_tel(0, 0, 0, 2); // Back to PAGE_MEDIA (list_sel reset to 0 = Screen Storage)
    send_tel(0, 0, 0, 1); // Open Screen Storage -> PAGE_FILES (row 0 = part.gcode)
    send_tel(0, 0, 0, 1); // Select part.gcode -> open Confirm
    send_tel(0, 0, 1, 0); // Move confirm cursor to Start Print
    send_tel(0, 0, 0, 1); // Click Start Print
    assert(client.event(0, 0, 0, false));
    Bytes control = send_request();
    feed(control);
    assert(client.take_action() == VirtualStorage::ActStart);
    assert(!strcmp(client.filename(), "part.gcode"));
    feed(control);
    assert(client.take_action() == 0);
    puts("PASS portrait LVGL media menu, MCU SD browse/start, temp edit, file selection & deduplication");
  }
  assert(client.open("part.gcode"));
  exchange();
  if (getenv("MARLIN_TEST_UI")) {
    auto status = [](uint8_t s, int8_t delta, uint8_t btns) {
      VirtualStorage::Telemetry t;
      t.state = s;
      t.percent = 37;
      t.delta = delta;
      t.buttons = btns;
      t.nozzle_temp = 2000;
      t.nozzle_target = 200;
      t.bed_temp = 600;
      t.bed_target = 60;
      t.z_offset = -275;
      t.feedrate = 100;
      t.flowrate = 100;
      t.fan_speed = 255;
      t.flags = 0x5F;
      t.elapsed_s = 742;
      assert(client.event(t));
      exchange();
      usleep(120000);
    };
    status(3, 0, 0); // Enter Printing screen (btn 0 = Pause)
    status(3, 0, 1); // Click Pause
    status(3, 0, 0);
    // A keep-alive must not overwrite a queued control before idle() consumes it.
    assert(!client.can_event());
    assert(!client.event(3, 37, 0, false));
    assert(client.take_action() == VirtualStorage::ActPause);
    status(4, 0, 0); // Enter Paused screen (btn 0 = Resume)
    status(4, 0, 1); // Click Resume
    status(4, 0, 0);
    assert(client.take_action() == VirtualStorage::ActResume);
    status(3, 0, 0); // Back to Printing (btn 0 = Pause)
    status(3, 1, 1); // Move to btn 1 (Tune) & click
    status(3, 5, 1); // Move to row 5 (Babystep Z) & enter live edit
    status(3, -1, 0); // Turn -1 -> -0.02mm (-2)
    status(3, 0, 0);
    assert(client.take_action() == VirtualStorage::ActBabystepZ);
    assert(client.action_arg() == -2);
    status(3, 0, 2); // Long press -> exit edit
    status(3, 0, 2); // Long press -> Back to Printing screen
    status(3, 1, 1); // Move from btn 1 (Tune) to btn 2 (Cancel) & click -> open Confirm
    status(3, 1, 1); // Move confirm cursor to Cancel Print & click
    status(3, 0, 0);
    assert(client.take_action() == VirtualStorage::ActCancel);
    puts("PASS UI pause, resume, live babystep Z tune and confirmed cancellation");
    unsetenv("MARLIN_TEST_UI");
  }
  assert(client.size() == 10003 && client.get() == Client::Wait);
  Bytes first = send_request();
  Bytes corrupt = first;
  corrupt[20] ^= 1;
  feed(corrupt);
  assert(!client.available());
  now += 201;
  Bytes retry = send_request();
  assert(retry == first);
  feed(retry);
  feed(first);
  assert(client.available() == 512);
  for (int i = 0; i < 7; ++i) exchange();
  assert(client.available() == 4096);
  // S1 incident: 63 UART slots, then a 1402ms gap before the next idle.
  // Continue the partial frame, including a split escape, without retrying.
  for (const int limit : {0, 63, 255}) {
    VirtualStorage::Telemetry t;
    t.state = 3;
    t.pos_x = 0x7D7E;
    assert(client.event(t));
    client.tick(now, true);
    Bytes wire;
    for (int i = 0; i < (limit ? limit : 255); ++i) {
      const int16_t c = client.transmit(now);
      if (c < 0) break;
      wire.push_back(c);
      if (!limit && c == 0x7D) break;
    }
    if (!limit) assert(wire.back() == 0x7D);
    assert(write(master, wire.data(), wire.size()) == ssize_t(wire.size()));
    now += 1402;
    if (limit < 255) {
      assert(wire.back() != 0x7E);
      client.tick(now, true);
      exchange();
    }
    else {
      // Normal service drains buffered replies before checking for timeouts.
      assert(wire.back() == 0x7E);
      feed(response());
      client.tick(now, true);
    }
    assert(client.state() == Client::Active && client.can_event());
    assert(client.available() == 4096 && !client.index());
  }
  puts("PASS delayed partial and complete TX after 1402ms");
  // Hold G-code consumption across a long probe recovery, still sending telemetry.
  for (int ms = 0; ms < 4200; ms += 100) {
    now += 100;
    assert(client.event(3, 0, 0, false));
    exchange();
    assert(client.state() == Client::Active && client.available() == 4096 && !client.index());
  }
  for (int i = 0; i < 10003; ++i) {
    if (!client.available()) exchange();
    assert(client.get() == (i & 255));
  }
  assert(client.get() == Client::End && !client.seek(10004));
  assert(client.seek(0));
  Bytes stale = send_request();
  assert(client.seek(9999));
  feed(stale);
  assert(client.get() == Client::Wait);
  exchange();
  assert(client.get() == (9999 & 255));
  client.close();
  exchange();
  assert(client.state() == Client::Online);
  assert(client.open("part.gcode"));
  exchange();
  // Drop the session after a complete line plus a partially consumed next
  // line. Reopen at the committed byte, never at the FIFO read-ahead index.
  exchange();
  for (int i = 0; i < 49; ++i) assert(client.get() == i);
  const uint32_t committed = 42, original_size = client.size();
  shutdown_server();
  launch(argv[1], argv[2]);
  assert(client.state() == Client::Fault && client.failure == Client::SessionChanged);
  client.acknowledge_fault();
  feed(response());
  exchange();
  assert(client.open("part.gcode"));
  exchange();
  assert(client.size() == original_size && client.seek(committed));
  exchange();
  for (int i = committed; i < 512; ++i) assert(client.get() == (i & 255));
  puts("PASS reconnect at committed offset with discarded partial input");
  assert(truncate(path.c_str(), 100) == 0);
  exchange();
  assert(client.get() == Client::Failed && client.failure == Client::Rejected);
  shutdown_server();

  client.acknowledge_fault();
  launch(argv[1], argv[2]);
  exchange();
  assert(client.open("part.gcode"));
  exchange();
  shutdown_server();
  launch(argv[1], argv[2]);
  assert(client.state() == Client::Fault);
  client.acknowledge_fault();
  feed(response());
  exchange();
  assert(client.state() == Client::Online);
  assert(client.open("part.gcode"));
  exchange();
  shutdown_server();
  for (int i = 0; i < 4; ++i) {
    client.tick(now);
    assert(client.transmit(now) >= 0);
    while (client.transmit(now) >= 0) {}
    now += 201;
  }
  client.tick(now);
  assert(client.get() == Client::Failed && client.failure == Client::NoResponse);
  client.acknowledge_fault();
  launch(argv[1], argv[2]);
  // Actual backpressure must still fault, even after partial progress.
  client.tick(now, true);
  assert(client.transmit(now) == 0x7E);
  assert(client.transmit(now) == 1);
  now += 799;
  client.tick(now, false);
  assert(client.state() == Client::Discovering);
  ++now;
  client.tick(now, false);
  assert(client.state() == Client::Fault && client.failure == Client::TxStalled);
  assert(client.failure_sent == 1 && client.failure_length == 16);
  client.acknowledge_fault();
  feed(response());
  assert(client.state() == Client::Discovering);
  exchange();
  assert(client.open("link.gcode"));
  exchange();
  assert(client.state() == Client::Fault);
  shutdown_server();
  printf("PASS PTY discovery/list/open, CRC retry, duplicate, wrap, seek, EOF, mutation, restart, timeout. Client %zu bytes\n", sizeof client);
}
