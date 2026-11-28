// Copyright (c) 2026 Charly Huang. MIT License.
// Opt-in hardware-in-the-loop smoke test for sphero_rvr_core (never run by colcon test).
//
//   rvr_hil_smoke [--port /dev/ttyTHS1] [--seconds 5] [--drive]
//
// Without --drive the robot does not move: connect, stream encoders/IMU, report, disconnect.
// With --drive it additionally drives both tracks at 0.1 m/s for 1 s and checks the encoders.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

#include "sphero_rvr_core/rvr_client.hpp"
#include "sphero_rvr_core/serial_transport.hpp"

using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
  std::string port = "/dev/ttyTHS1";
  double seconds = 5.0;
  bool drive = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--port" && i + 1 < argc) {port = argv[++i];}
    else if (a == "--seconds" && i + 1 < argc) {seconds = std::atof(argv[++i]);}
    else if (a == "--drive") {drive = true;}
    else {
      std::fprintf(stderr, "usage: %s [--port DEV] [--seconds S] [--drive]\n", argv[0]);
      return 64;
    }
  }

  sphero_rvr_core::PosixSerialTransport transport({port, 115200});
  sphero_rvr_core::SteadyClock clock;
  sphero_rvr_core::RvrClient rvr(transport, clock);
  const auto t0 = std::chrono::steady_clock::now();
  if (auto s = rvr.connect(); !s.ok()) {
    std::fprintf(stderr, "FAIL connect: %s\n", s.error().message.c_str());
    return 1;
  }
  const double connect_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  std::printf("connected in %.0f ms\n", connect_ms);

  std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
  auto snap = rvr.snapshot();
  const bool streaming = snap.encoder_samples > 0 && snap.imu.has_value();
  std::printf("encoder samples: %llu, median interval: %.1f ms, imu: %s, decode errors: %zu\n",
    static_cast<unsigned long long>(snap.encoder_samples),
    snap.median_interval_s ? *snap.median_interval_s * 1000.0 : -1.0,
    snap.imu ? "yes" : "no", snap.decode_errors);
  bool ok = streaming && !snap.io_error && snap.decode_errors == 0;

  if (drive && ok) {
    const auto before = snap.latest->ticks;
    const auto end = std::chrono::steady_clock::now() + 1s;
    while (std::chrono::steady_clock::now() < end) {
      (void)rvr.drive_tank_si(0.1F, 0.1F);
      std::this_thread::sleep_for(50ms);
    }
    (void)rvr.drive_tank_si(0.0F, 0.0F);
    std::this_thread::sleep_for(500ms);
    const auto after = rvr.snapshot().latest->ticks;
    const int dl = after.left - before.left, dr = after.right - before.right;
    std::printf("drove 0.1 m/s for 1 s: left %+d ticks, right %+d ticks\n", dl, dr);
    ok = ok && dl > 200 && dr > 200;  // ~0.1 m at 7768 ticks/m, allowing for ramp-up
  }
  rvr.disconnect();
  std::printf("%s\n", ok ? "PASS" : "FAIL");
  return ok ? 0 : 1;
}
