#pragma once
#include "core/world.hpp"
#ifdef XSIM_LIDAR_COMPUTE
#include <deque>
#include <future>
#endif
#include "io/config.hpp"
#include "sensors/cadence.hpp"
#include "sensors/scene_document.hpp"
#include <xgc_math/scene.hpp>
#include <xgc_math/scene/body_returns.hpp>
namespace xsim {
struct Sample {
  Key key;
  int64_t stamp = 0;
  uint64_t scene_version = 1;
  // Captured with scene_version under the same lock. A scan uses this pointer
  // and never the scene published by a later update.
  std::shared_ptr<const xgc_math::scene::LidarScene> scene;
  uint64_t geometry_revision = 0;
  bool body_observation = false;
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  Clock::time_point submitted;
  std::shared_ptr<const Frame> bodies;
};
struct SceneObstaclePose {
  std::string id;
  xgc_math::Pose3 pose;
};
struct SensorPayload {
  std::vector<uint8_t> data, beam_data;
};
struct Sensor {
  static constexpr size_t payload_pool_size = 4;
  std::weak_ptr<Entity> entity;
  // One sensor per scanner: a scan advances the sensor's own scan index and scratch, and only the worker that
  // holds `busy` scans it.
  std::unique_ptr<xgc_math::scene::WorldLidar> cpu;
  bool accelerated = false;
  std::string renderer, vendor;
  uint64_t capture_sequence = 0;
  // Worker-owned beam scratch of a publish_beams sensor, reused by every scan.
  xgc_math::scene::BeamScan beams;
  bool with_bodies=false, publish_beams=false;
  bool cacheable = false, cache_valid = false;
  bool offset_origin = false;
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
  int64_t period = 100000000, next = 0, next_requested = 0, last_submitted_stamp = 0;
  uint64_t schedule_generation = 0, observed_generation = 0;
  int64_t last_sample_stamp = 0;
  AdaptiveCadence cadence;
  std::atomic<int64_t> effective_period_ns{100000000}, observed_period_ns{0};
  std::string topic, frame = "world";
  std::mutex mutex;
  Sample pending, completed;
  bool has_pending = false, busy = false, has_completed = false;
  bool queued = false; // Sensors::mutex_; one ready token, never one per sample
  // Sensor::mutex; no output token until its transport is bound.
  bool completion_enabled = false, completion_queued = false;
  bool retain_output = true; // Set before registration in the world.
  // Fixed owners; only the single scan worker may rewrite a unique payload.
  std::array<std::shared_ptr<SensorPayload>, payload_pool_size> payload_pool;
  size_t payload_cursor = 0;
  std::shared_ptr<const SensorPayload> completed_payload;
  // Worker-owned immutable geometry cache. Hits share bytes without copying.
  Sample cached_sample;
  std::shared_ptr<const SensorPayload> cached_payload;
  std::vector<xgc_math::scene::VehicleBody> others;
  xgc_math::scene::SensorConfig body_config;
  std::atomic<uint64_t> misses{0}, scans{0}, errors{0};
  std::atomic<uint64_t> throttled{0}, cache_hits{0}, computed_scans{0}, published{0};
  std::atomic<uint64_t> rate_degradations{0}, rate_recoveries{0};
  std::atomic<uint64_t> payload_grows{0}, payload_misses{0};
  uint64_t previous_misses = 0;
  std::atomic<int64_t> latency_ns{0}, max_latency_ns{0};
  std::string error;
};
class Sensors {
public:
  explicit Sensors(const Json &scene, unsigned workers = 2,
                   std::chrono::milliseconds initialization_timeout = std::chrono::seconds(10),
                   const int64_t *phase_t0_ns = nullptr);
  ~Sensors();
  std::shared_ptr<Sensor> prepare(const std::shared_ptr<Entity> &, const Json &config);
  // Single output-thread producer. A whole frame keeps sensor/body observations
  // on the same simulation stamp without reading the live World.
  void submit_frame(const std::shared_ptr<const Frame> &);
  void submit_frame(const Frame &); // ad-hoc fixture copy, not production
  void submit(const State &, std::shared_ptr<const Frame> bodies = {});
  bool has_dynamic_scene() const { return dynamic_scene_; }
  bool has_dynamic_obstacles() const { return dynamic_scene_; }
  bool scene_ready() const { return scene_ready_.load(std::memory_order_acquire); }
  uint64_t scene_version() const { return scene_version_.load(std::memory_order_acquire); }
  // Cold identity comes from the latched /xgc_scene/snapshot once. frame must be
  // world and dynamic_ids must equal the cold document's dynamic ids in
  // definition order. A later epoch, document revision, frame, or id set
  // invalidates until process restart and does not retarget the loaded geometry.
  // Static scenes return false.
  bool bind_dynamic_scene(const std::string &epoch, uint64_t document_revision,
                          const std::string &frame_id, const std::vector<std::string> &dynamic_ids);
  // Queues the latest poses from the 30 Hz /xgc_scene/state stream. That stream
  // is not latched. Requires the bound epoch and document revision. A duplicate
  // or unknown id, or a count other than the cold dynamic set, uses the same
  // bad-state fence. Does not build a LidarScene and does not replace an
  // already captured Sample.
  bool update_scene_state(const std::string &frame_id, const std::string &epoch,
                          uint64_t revision, const std::vector<SceneObstaclePose> &poses, uint64_t sample_ns = 0);
  std::vector<uint8_t> reference_cloud() const;
  void stop();
  // One completion consumer. Interrupt preserves queued latest samples for resume.
  void start_completions();
  void interrupt_completions();
  // Notify the existing output owner when a completion token becomes ready.
  void bind_completion_wake(std::function<void()>);
  void enable_completions(const std::shared_ptr<Sensor> &);
  std::shared_ptr<Sensor> wait_completion();
  std::shared_ptr<Sensor> try_completion();
  bool has_completion();
  static bool take_completion(const std::shared_ptr<Sensor> &, Sample &,
                              std::shared_ptr<const SensorPayload> &);
  // Direct pull is only for ad-hoc fixtures without a completion consumer.
  static bool take_shared(const std::shared_ptr<Sensor> &, Sample &,
                          std::shared_ptr<const SensorPayload> &);
  // Fixture compatibility: copies payload bytes after releasing the sensor lock.
  static bool take(const std::shared_ptr<Sensor> &, Sample &,
                   std::vector<uint8_t> &, std::vector<uint8_t> *beams=nullptr);
  Json status() const;

private:
  // Reused circular storage; capacity grows only when sensors are prepared.
  // Weak tokens do not retain removed sensors or their payload/frame pools.
  struct Ready {
    std::vector<std::weak_ptr<Sensor>> slots;
    size_t head = 0, count = 0;
    void reserve(size_t);
    void push(const std::shared_ptr<Sensor>&);
    std::shared_ptr<Sensor> pop();
  };
  struct FixtureGeometry {
    Key key;
    double radius = 0;
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  };
  struct BodyReturnSummary {
    size_t count = 0;
    uint64_t sole_id = 0;
  };
  bool phased_ = false;
  int64_t phase_t0_ns_ = 0;
  std::shared_ptr<const xgc_math::scene::LidarScene> scene_;
  std::vector<xgc_math::scene::Obstacle> obstacles_;
  std::vector<DynamicObstacle> dynamic_obstacles_;
  bool dynamic_scene_ = false;
  std::vector<std::string> dynamic_ids_;
  bool identity_bound_ = false;
  bool identity_invalidated_ = false;
  std::string bound_epoch_;
  uint64_t bound_revision_ = 0, latest_scene_stamp_ = 0;
  std::atomic<bool> scene_ready_{true};
  std::atomic<uint64_t> scene_version_{1};
  // Serializes cold policy construction and the worker scene build.
  // update_scene_state never takes this lock.
  std::mutex update_mu_;
  struct SceneJob {
    uint64_t ticket = 0;
    std::map<std::string, xgc_math::Pose3> poses;
  };
  SceneJob pending_job_;
  bool has_pending_job_ = false;
  bool bootstrap_queued_ = false;
  bool build_inflight_ = false;
  uint64_t next_ticket_ = 0;
  uint64_t installed_ticket_ = 0;
  uint64_t fence_ticket_ = 0;
  double spacing_ = 0.1;
  bool buried_ = false;
  unsigned workers_;
  std::chrono::milliseconds initialization_timeout_;
  int64_t last_frame_stamp_ = 0;
  std::atomic<int64_t> source_period_ns_{0};
  std::vector<FixtureGeometry> fixture_geometry_;
  uint64_t fixture_geometry_revision_ = 0;
  std::map<std::pair<double,bool>,std::shared_ptr<const xgc_math::scene::LidarScene>> sampled_scenes_;
  mutable std::mutex mutex_;
  std::condition_variable cpu_wake_;
  Ready cpu_ready_;
#ifdef XSIM_LIDAR_COMPUTE
  struct Warmup {
    xgc_math::scene::SensorConfig config;
    std::shared_ptr<const xgc_math::scene::LidarScene> map;
    std::promise<std::pair<std::string, std::string>> ready;
    Clock::time_point deadline;
  };
  Ready device_ready_;
  std::condition_variable device_wake_;
  std::thread device_thread_;
  std::deque<std::shared_ptr<Warmup>> warmups_;
  bool software_device_for_tests_ = false;
  friend struct TestComputeAccess;
  std::pair<std::string, std::string> warm_device(const xgc_math::scene::SensorConfig &, Clock::time_point deadline);
#endif
  std::mutex completion_mutex_;
  std::condition_variable completion_wake_;
  std::function<void()> completion_notify_;
  Ready completed_ready_;
  bool completion_active_ = false;
  void notify_completed(const std::shared_ptr<Sensor> &);
  static bool take_locked(const std::shared_ptr<Sensor> &, Sample &,
                          std::shared_ptr<const SensorPayload> &);
  std::vector<std::weak_ptr<Sensor>> sensors_;
  std::vector<std::thread> cpu_threads_;
  bool stopping_ = false;
  void work(bool accelerated = false);
  void enqueue(const std::shared_ptr<Sensor>&);
  void submit_sample(const State &, const std::shared_ptr<const Frame> &,
                     uint64_t body_revision = 0,
                     const BodyReturnSummary *body_summary = nullptr);
  std::shared_ptr<const xgc_math::scene::LidarScene> scene_for(const xgc_math::scene::SensorConfig &) const;
  bool claim_scene_job(bool bootstrap, SceneJob *job);
  void publish_scene_job(const SceneJob &job);
  void release_scene_claim();
  void invalidate_dynamic_scene();
  std::shared_ptr<const xgc_math::scene::LidarScene> cold_policy(double spacing, bool buried);
  uint64_t fixture_geometry_revision(const Frame &, BodyReturnSummary *summary = nullptr);
};
} // namespace xsim
