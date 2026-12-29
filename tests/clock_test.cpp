#include "core/physics_clock.hpp"
#include "core/world.hpp"
#include <atomic>
#include <cassert>
#include <future>
#include <iostream>
using namespace xsim;
namespace {
// The world releases the last ticket reference after processing it at a
// boundary. This fixture can hold that boundary without a production hook.
class BoundaryGate {
public:
  explicit BoundaryGate(World &world) {
    const auto creator = std::this_thread::get_id();
    auto release = release_.get_future().share();
    for (;;) {
      auto arrived = std::make_shared<std::promise<void>>();
      auto released_here = std::make_shared<std::atomic<bool>>(false);
      arrival_ = arrived->get_future();
      Ticket ticket(new Command, [arrived, release, creator, released_here](Command *command) {
        delete command;
        // Only the world thread may be held. A loaded machine can let it process the ticket before this thread
        // drops its own reference; then nothing is held here and the gate is built again.
        if (std::this_thread::get_id() == creator) {
          *released_here = true;
          return;
        }
        arrived->set_value();
        release.wait();
      });
      ticket->op = Op::Provider; // Unknown entity: no world state change.
      world.submit(ticket);
      ticket.reset();
      if (!*released_here) return;
    }
  }
  ~BoundaryGate() { open(); }
  void wait() { assert(arrival_.wait_for(std::chrono::seconds(5)) == std::future_status::ready); }
  void open() {
    if (!opened_) {
      opened_ = true;
      release_.set_value();
    }
  }
private:
  std::promise<void> release_;
  std::future<void> arrival_;
  bool opened_ = false;
};
int64_t wall_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}
struct OffsetRange { int64_t lower, upper; };
OffsetRange input_offset(World &world) {
  auto input = std::make_shared<Command>();
  input->op = Op::Velocity;
  input->at = INT64_MAX; // Observe its arrival guard without applying it.
  const auto before = wall_ns();
  world.submit(input);
  const auto after = wall_ns();
  assert(input->arrival_ns > 0);
  return {input->arrival_ns - after, input->arrival_ns - before};
}
void resume_clock_regression(bool pause_in_boundary) {
  World world(1700000000000000000LL);
  world.start();
  BoundaryGate first(world);
  first.wait();
  const auto original = input_offset(world);
  // Create a known wall-time debt while the gate prevents any integration.
  // Oversleep only increases that debt; it is not used to infer thread progress.
  std::this_thread::sleep_until(Clock::time_point(std::chrono::nanoseconds(
      world.metrics.sim_ns.load() - original.lower + 16 * world.dt)));
  if (pause_in_boundary) {
    auto pause = std::make_shared<Command>();
    pause->op = Op::Pause;
    world.submit(pause);
  }
  auto resume = std::make_shared<Command>();
  resume->op = Op::Resume;
  resume->deadline = Clock::now() + std::chrono::seconds(5);
  world.submit(resume);
  BoundaryGate second(world);
  first.open();
  second.wait();
  assert(resume->phase == 2 && resume->result.success && !world.metrics.paused);
  if (!pause_in_boundary) {
    const auto repeated = input_offset(world);
    assert(original.lower <= repeated.upper && repeated.lower <= original.upper);
  } else {
    // This boundary is inside a catch-up batch. Its Pause/Resume pair must
    // invalidate the target captured before it, with no extra historical step.
    const auto resumed_time = world.metrics.sim_ns.load();
    BoundaryGate next(world);
    second.open();
    next.wait();
    assert(world.metrics.sim_ns == resumed_time);
    next.open();
  }
  second.open();
  world.stop();
}
// Use the production clock and World publication path. A delayed wake at
// the end of a model tick used to move an output across a second boundary.
void output_grid_regression(int64_t dt, int64_t period) {
  constexpr int64_t epoch = 1700000000000000000LL;
  constexpr int64_t ms = 1000000;
  PhysicsClock timer(dt, 10 * ms);
  timer.rebase(0, epoch);
  World world(epoch, dt, period);
  int64_t simulated = epoch;
  int64_t next = epoch + period;
  int frames = 0;
  Frame frame;
  while (simulated < epoch + 1000 * ms) {
    auto wall = timer.next_wake();
    if (wall == 209 * ms) wall += 915500;
    if (wall == 210 * ms) wall += 1165500;
    if (wall == 215 * ms) wall += 140700;
    if (wall == 400 * ms) wall += 3 * ms + 731100;
    const auto target = timer.target(wall);
    while (const auto h = timer.world_step(target, simulated, period, next)) {
      assert(h == dt && simulated + h <= target);
      world.advance(h);
      simulated += h;
      if (world.take_frame(frame)) {
        assert(frame.stamp == simulated && frame.stamp == next);
        next += period;
        ++frames;
      }
    }
    assert(target >= simulated && target - simulated < dt);
    timer.schedule(wall);
  }
  assert(simulated == epoch + 1000 * ms && frames == 1000 * ms / period);
}
// The step that integrates the state must land on the output grid even
// when the adaptive scheduler changes its period under compute pressure.
void overloaded_output_grid() {
  constexpr int64_t ms = 1000000, epoch = 1700000000000000000LL;
  PhysicsClock clock(ms, 10 * ms);
  clock.rebase(0, epoch);
  for (int i = 1; i <= 2; ++i) {
    clock.observe(100 * ms, 90 * ms);
    clock.schedule(i * 100 * ms);
  }
  assert(clock.period() == 1250000);
  World world(epoch + 200 * ms, ms, 5 * ms);
  int64_t time = world.epoch;
  int64_t next = time + world.output_period;
  int frames = 0;
  Frame frame;
  for (const auto wall : {201250000, 202500000, 204900000, 206300000, 207500000, 208750000, 210000000}) {
    const auto target = clock.target(wall);
    while (const auto h = clock.world_step(target, time, world.output_period, next)) {
      assert(h >= PhysicsClock::minimum_step && h <= 1562500 && time + h <= target);
      world.advance(h);
      time += h;
      if (world.take_frame(frame)) {
        if (frame.stamp != next)
          std::cerr << "expected frame_ns=" << next - epoch << " actual=" << frame.stamp - epoch << '\n';
        assert(frame.stamp == next && frame.stamp == time);
        next += world.output_period;
        ++frames;
      }
    }
    clock.schedule(wall);
  }
  assert(time == epoch + 210 * ms && frames == 2);
}
// Domain phase is the World's output deadline, not absolute UTC, a new
// wall anchor or the current adaptive period.
void adaptive_grid_limits(int64_t dt, int64_t period) {
  constexpr int64_t ms = 1000000, epoch = 1700000000000012345LL;
  constexpr auto minimum = PhysicsClock::minimum_step;
  PhysicsClock clock(dt, 10 * ms);
  clock.rebase(0, epoch);
  for (int i = 1; i <= 20; ++i) {
    clock.observe(100 * ms, 120 * ms);
    clock.schedule(i * 100 * ms);
  }
  assert(clock.period() == 10 * ms);
  assert(clock.world_step(epoch + 9 * ms, epoch, period, epoch + period) == period);
  // A nonintegral output grid retains the bounded elapsed-time behavior.
  assert(clock.world_step(epoch + 9 * ms, epoch, period + 1, epoch + period + 1) == 9 * ms);

  clock.rebase(0, epoch);
  World world(epoch, dt, period);
  Frame frame;
  int64_t simulated = epoch;
  auto next = epoch + period;
  const auto target = clock.target(10 * period);
  // One integration per scheduled step, including a large backlog.
  for (int i = 1; i <= 8; ++i) {
    const auto h = clock.world_step(target, simulated, period, next);
    assert(h == period); // overload can still use a larger step than dt
    simulated += h;
    world.advance(h);
    assert(world.take_frame(frame) && frame.steps == static_cast<uint64_t>(i));
    assert(frame.stamp == simulated && simulated == next);
    next += period;
  }
  assert(clock.finish_batch(10 * period, 10 * period, simulated, period, next));
  // A late wake one nanosecond before publication must not strand an
  // illegal step. The next batch integrates the actual final microsecond.
  const auto h = clock.world_step(next - 1, simulated, period, next);
  assert(h >= minimum && simulated + h <= next - minimum);
  world.advance(h);
  simulated += h;
  assert(!world.take_frame(frame));
  assert(clock.world_step(next - 1, simulated, period, next) == 0);
  const auto tail = clock.world_step(next + 3 * ms, simulated, period, next);
  assert(tail >= minimum && simulated + tail == next);
  world.advance(tail);
  assert(world.take_frame(frame) && frame.stamp == next);
  // No spin for a remainder too small to split, and no sub-microsecond
  // integration even if wall synchronization starts just before an output.
  assert(clock.world_step(next - 1, next - minimum - 1, period, next) == 0);
  assert(clock.world_step(next, next - minimum - 1, period, next) == minimum + 1);
  assert(clock.world_step(next + ms, next - 1, period, next) == minimum);
  assert(clock.world_step(INT64_MAX, INT64_MAX - period, period, INT64_MAX) == period);

  for (int i = 1; i <= 200; ++i) {
    clock.observe(100 * ms, 10 * ms);
    clock.schedule(i * 100 * ms);
  }
  assert(clock.period() == dt);
  // Recovery after a fractional adaptive step first closes the partial
  // interval, then retains the usual full nominal quantum.
  assert(clock.world_step(next, next - dt / 2, period, next) == dt / 2);
  assert(clock.world_step(next + dt - 1, next, period, next + period) == 0);
  assert(clock.world_step(next + dt, next, period, next + period) == dt);
}
void deadline_during_computation() {
  constexpr int64_t ms = 1000000, epoch = 1700000000000000000LL;
  PhysicsClock clock(ms, 10 * ms);
  clock.rebase(0, epoch);
  // A full model tick is not yet due when finishing at 209.9955 ms.
  assert(!clock.finish_batch(209915500, 209995500, epoch + 209 * ms, 5 * ms));
  assert(clock.next_wake() == 210 * ms);
  clock.rebase(0, epoch);
  // Ending after 210 ms skips that scheduled wake, so a batch must follow.
  assert(clock.finish_batch(209915500, 210015500, epoch + 209 * ms, 5 * ms));
  assert(clock.next_wake() == 211 * ms);
  assert(clock.world_step(clock.target(210115500), epoch + 209 * ms, 5 * ms) == ms);
  assert(!clock.finish_batch(210115500, 210215500, epoch + 210 * ms, 5 * ms));
  // No old debt across a pause/resume. Separate worlds retain their own phases.
  clock.rebase(350 * ms, epoch + 210 * ms + 270000);
  assert(clock.world_step(clock.target(350900000), epoch + 210 * ms + 270000, 5 * ms) == 0);
  assert(clock.world_step(clock.target(351000000), epoch + 210 * ms + 270000, 5 * ms) == ms);
}
} // namespace
int main() {
  overloaded_output_grid();
  adaptive_grid_limits(1000000, 5000000);
  adaptive_grid_limits(2000000, 8000000);
  deadline_during_computation();
  output_grid_regression(1000000, 5000000);
  output_grid_regression(2000000, 8000000);
  resume_clock_regression(false);
  resume_clock_regression(true);
  PhysicsClock clock(2000000, 10000000);
  clock.rebase(0, 0);
  assert(clock.step(clock.target(2350000), 0) == 2350000);
  assert(clock.world_step(2350000, 0, 7000000) == 2350000);
  assert(clock.world_step(1999999, 0, 8000000) == 0);
  assert(clock.step(clock.target(999), 0) == 0);
  assert(clock.step(clock.target(1001), 0) == 1001); // tail retained
  int64_t simulated = 0;
  const auto stalled_target = clock.target(50000000);
  unsigned count = 0;
  while (const auto h = clock.step(stalled_target, simulated)) {
    assert(h <= 2500000);
    simulated += h;
    ++count;
    clock.observe(h, 50000);
  }
  assert(simulated == 50000000 && count == 20);
  clock.schedule(150000000);
  assert(clock.period() == 2000000 && clock.degradations() == 0);
  // Sustained compute overload degrades smoothly and remains bounded.
  int64_t wall = 150000000;
  for (int k = 0; k < 20; ++k) {
    clock.observe(100000000, 120000000);
    wall += 100000000;
    const auto previous = clock.period();
    clock.schedule(wall);
    assert(clock.period() >= previous && clock.period() <= previous * 5 / 4);
  }
  assert(clock.period() == 10000000 && clock.degradations() > 0);
  assert(clock.world_step(9000000, 0, 8000000) == clock.step(9000000, 0));
  for (int k = 0; k < 200; ++k) {
    clock.observe(100000000, 10000000);
    wall += 100000000;
    const auto previous = clock.period();
    clock.schedule(wall);
    assert(clock.period() <= previous && clock.period() >= previous * 95 / 100);
  }
  assert(clock.period() == 2000000);
  clock.rebase(wall + 10000000000LL, simulated);
  assert(clock.target(wall + 10000000000LL) == simulated); // pause has no debt
  clock.rebase(INT64_MAX - 500, INT64_MAX - 500);
  assert(clock.next_wake() == INT64_MAX);
  clock.schedule(INT64_MAX);
  assert(clock.next_wake() == INT64_MAX && clock.target(INT64_MAX) == INT64_MAX);

  // Timestamp and state advance by the actual shared dt, independent of count.
  World world(1700000000000000000LL);
  Config config; config.kind = Kind::Mecanum; config.name = "clock_body";
  auto entity = std::make_shared<Entity>(config);
  auto execute = [&](const Ticket &t) { world.submit(t); world.boundary(); assert(t->phase == 2 && t->result.success); };
  auto add = std::make_shared<Command>(); add->op = Op::Add;
  add->prepared = std::make_unique<Prepared>(Prepared{entity, prepare_model(config)});
  execute(add);
  auto start = std::make_shared<Command>(); start->op = Op::Provider;
  start->key = {entity->id, entity->generation}; start->action = 1;
  start->prepared = std::make_unique<Prepared>(Prepared{entity, prepare_model(config)});
  execute(start);
  auto move = std::make_shared<Command>(); move->op = Op::Velocity;
  move->key = {entity->id, entity->generation}; move->velocity = {1, 0, 0};
  execute(move);
  int64_t total = 0;
  for (const auto h : {2350000, 6000000, 10000000, 1700000, 1001}) {
    world.advance(h); total += h;
  }
  const auto frame = world.capture();
  assert(frame.steps == 5 && frame.stamp == world.epoch + total);
  assert(std::abs(frame.states.front().position.x() - double(total) * 1e-9) < 1e-12);
  // Manual HOLD ticks bind the deterministic world to this thread. Native stepping gets a new World.
  World stepping(frame.stamp);
  stepping.metrics.paused = true;
  stepping.start();
  auto steps = std::make_shared<Command>(); steps->op = Op::Step; steps->steps = 7;
  stepping.submit(steps); assert(World::wait(steps));
  stepping.stop();
  assert(stepping.metrics.steps == 7);
  assert(stepping.metrics.sim_ns == frame.stamp + 7 * stepping.dt);

  // A real paced fleet shares one elapsed interval and keeps constant-twist
  // geometry aligned with the committed clock, without per-entity clocks.
  World fleet(world.epoch);
  for (int i = 0; i < 1000; ++i) {
    Config c; c.kind = Kind::Mecanum; c.name = "fleet_" + std::to_string(i);
    auto e = std::make_shared<Entity>(c);
    auto a = std::make_shared<Command>(); a->op = Op::Add;
    a->prepared = std::make_unique<Prepared>(Prepared{e, prepare_model(c)});
    fleet.submit(a); fleet.apply_commands(); assert(a->result.success);
    auto enable = std::make_shared<Command>(); enable->op = Op::Provider;
    enable->key = {e->id, e->generation}; enable->action = 1;
    enable->prepared = std::make_unique<Prepared>(Prepared{e, prepare_model(c)});
    fleet.submit(enable); fleet.apply_commands(); assert(enable->result.success);
    auto velocity = std::make_shared<Command>(); velocity->op = Op::Velocity;
    velocity->key = {e->id, e->generation}; velocity->velocity = {1, .2, .1};
    fleet.submit(velocity); fleet.apply_commands(); assert(velocity->result.success);
  }
  const auto wall_begin = Clock::now();
  fleet.start();
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  fleet.stop();
  const auto wall_duration = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - wall_begin).count();
  const auto fleet_frame = fleet.capture();
  const auto duration = fleet_frame.stamp - fleet.epoch;
  assert(duration > 0 && duration <= wall_duration && fleet_frame.states.size() == 1000);
  const auto expected = xgc_math::stepBodyVelocity(xgc_math::Pose2{}, {1, .2}, .1, double(duration) * 1e-9);
  for (const auto &s : fleet_frame.states) {
    assert((s.position.head<2>() - expected.position).norm() < 1e-10);
  }
  std::cout << "1000 Mecanum: simulation_ns=" << duration << " wall_ns=" << wall_duration
            << " rtf=" << double(duration) / double(wall_duration)
            << " period_ns=" << fleet.metrics.scheduling_period_ns
            << " last_dt_ns=" << fleet.metrics.last_dt_ns << '\n';
  std::cout << "PASS: actual dt, stall catch-up, bounded adaptive load, recovery, idempotent resume, boundary rebase, pause and manual step\n";
}
