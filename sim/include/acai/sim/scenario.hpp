// Scénario simulé de P0 : un objet apparaît à t = 2 s, puis est déplacé de 30 cm à t = 5 s (SC-1 et SC-2 en miniature).
// Tout le bruit vient d'un PRNG à graine fixée et de calculs entiers : les enregistrements sont identiques
// d'une exécution à l'autre, y compris entre Linux et macOS.
#pragma once

#include <cstdint>

#include "acai/idl/idl.hpp"
#include "acai/platform/bus.hpp"
#include "acai/platform/clock.hpp"
#include "acai/platform/prng.hpp"

namespace acai::sim {

struct ScenarioConfig {
  std::uint64_t seed = 42;
  platform::TimeNs duration_ns = 10'000'000'000;  // 10 s simulées
  platform::TimeNs step_ns = 10'000'000;          // pas de 10 ms : IMU à 100 Hz, observations à 10 Hz
};

class BasicScenario {
 public:
  BasicScenario(platform::Bus& bus, platform::SimClock& clock, const ScenarioConfig& cfg)
      : clock_(clock),
        cfg_(cfg),
        rng_(cfg.seed),
        imu_(bus, clock, "sim/imu", "/sensors/imu"),
        camera_(bus, clock, "sim/camera", "/perception/observations") {}

  void run() {
    const std::int64_t steps = cfg_.duration_ns / cfg_.step_ns;
    for (std::int64_t i = 0; i < steps; ++i) {
      const platform::TimeNs t = i * cfg_.step_ns;
      clock_.set_ns(t);
      publish_imu(t);
      if (i % 10 == 0 && t >= kAppearNs) publish_observation(t);
    }
  }

 private:
  static constexpr platform::TimeNs kAppearNs = 2'000'000'000;
  static constexpr platform::TimeNs kMoveNs = 5'000'000'000;

  // Conversions à arrondi unique (une division IEEE) : mêmes résultats sur toutes les plateformes.
  static double milli(std::int64_t v) { return static_cast<double>(v) / 1000.0; }
  static double micro(std::int64_t v) { return static_cast<double>(v) / 1000000.0; }

  void publish_imu(platform::TimeNs t) {
    idl::ImuSample s;
    s.accel_mps2 = {micro(rng_.range(-2000, 2000)), micro(rng_.range(-2000, 2000)),
                    9.80665 + micro(rng_.range(-2000, 2000))};
    s.gyro_radps = {micro(rng_.range(-500, 500)), micro(rng_.range(-500, 500)), micro(rng_.range(-500, 500))};
    platform::PublishMeta meta;
    meta.capture_ns = t;
    meta.frame_id = "base_link";
    imu_.publish(s, meta);
  }

  void publish_observation(platform::TimeNs t) {
    const std::int64_t x_mm = t < kMoveNs ? 1000 : 1300;  // déplacé de +30 cm en x
    idl::Observation o;
    o.track_id = 1;
    o.class_probs = {{"cup", 0.9f}, {"bottle", 0.1f}};
    o.pose.position_m = {milli(x_mm + rng_.range(-3, 3)), milli(500 + rng_.range(-3, 3)), milli(rng_.range(-3, 3))};
    o.pose.orientation_xyzw = {0.0, 0.0, 0.0, 1.0};
    o.pose.covariance_6x6[0] = 1e-4;  // ecart-type de 1 cm en x, y, z ; orientation inconnue
    o.pose.covariance_6x6[7] = 1e-4;
    o.pose.covariance_6x6[14] = 1e-4;
    o.pose.covariance_6x6[21] = 1e3;
    o.pose.covariance_6x6[28] = 1e3;
    o.pose.covariance_6x6[35] = 1e3;
    o.source_sensors = {"camera_link"};
    o.quality = 0.95f;
    platform::PublishMeta meta;
    meta.capture_ns = t;
    meta.frame_id = "map";
    meta.confidence = o.quality;
    camera_.publish(o, meta);
  }

  platform::SimClock& clock_;
  ScenarioConfig cfg_;
  platform::SplitMix64 rng_;
  platform::Publisher<idl::ImuSample> imu_;
  platform::Publisher<idl::Observation> camera_;
};

}  // namespace acai::sim
