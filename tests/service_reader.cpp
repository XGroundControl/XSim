// SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0
// Read another process's latest-state slots through the production client.
#include "io/shm/shm_io.hpp"
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;
struct Stream {
  std::string name;
  uint32_t slot;
  int64_t last_stamp;
  uint64_t received = 0;
  uint64_t read_failures = 0;
};
} // namespace

int main(int argc, char **argv) try {
  using namespace std::chrono_literals;
  if (argc < 3) throw std::invalid_argument("usage: xsim_service_reader SHM_NAME BODY [BODY ...]");
  xsim::ShmClientView client(argv[1], true);
  if (client.active_count() != static_cast<uint32_t>(argc - 2))
    throw std::runtime_error("unexpected shared memory roster");
  std::vector<Stream> streams;
  for (int i = 2; i < argc; ++i) {
    const int index = client.find_slot(argv[i]);
    xsim::ShmEntityStateSnapshot initial;
    if (index < 0 || !client.read_state(index, initial) || !initial.enabled || initial.stamp_ns <= 0)
      throw std::runtime_error(std::string("missing initial shared state for ") + argv[i]);
    streams.push_back({argv[i], static_cast<uint32_t>(index), initial.stamp_ns});
  }

  const auto start = Clock::now();
  const auto first = client.header()->frame_seq.load(std::memory_order_acquire);
  while (Clock::now() - start < 2s) {
    for (auto &stream : streams) {
      xsim::ShmEntityStateSnapshot state;
      if (!client.read_state(stream.slot, state)) {
        ++stream.read_failures;
        continue;
      }
      if (!state.enabled || state.name != stream.name || state.stamp_ns < stream.last_stamp)
        throw std::runtime_error("invalid state or time regression for " + stream.name);
      // A slot may be read many times per frame. Count only fresh snapshots.
      if (state.stamp_ns > stream.last_stamp) {
        stream.last_stamp = state.stamp_ns;
        ++stream.received;
      }
    }
    std::this_thread::sleep_for(500us);
  }
  const auto last = client.header()->frame_seq.load(std::memory_order_acquire);
  const auto seconds = std::chrono::duration<double>(Clock::now() - start).count();
  if (last <= first) throw std::runtime_error("shared frame sequence did not advance");
  xsim::Json report{{"wall_seconds", seconds}, {"writer_frames", last - first}};
  for (const auto &stream : streams) {
    if (stream.received < 2) throw std::runtime_error("no fresh stream for " + stream.name);
    report["bodies"][stream.name] = {{"distinct_snapshots", stream.received},
                                    {"wall_hz", stream.received / seconds},
                                    {"read_failures", stream.read_failures}};
  }
  std::cout << report.dump() << '\n';
  return 0;
} catch (const std::exception &error) {
  std::cerr << "SHM reader: " << error.what() << '\n';
  return 1;
}
