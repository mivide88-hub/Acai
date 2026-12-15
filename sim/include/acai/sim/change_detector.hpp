// Étage de démonstration de P0 (jetable) : transforme les observations en événements d'apparition et de déplacement.
// C'est la « décision » dont on vérifie qu'elle se reproduit au rejeu. Le vrai modèle du monde arrive en P1 (MON-*).
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <string_view>

#include "acai/idl/idl.hpp"
#include "acai/platform/bus.hpp"
#include "acai/platform/clock.hpp"

namespace acai::sim {

class DemoChangeDetector {
 public:
  // Déplacement minimal signalé : 20 cm (SC-2). On compare des carrés pour éviter toute racine carrée.
  static constexpr double kMinMoveM = 0.20;

  DemoChangeDetector(platform::Bus& bus, const platform::Clock& clock)
      : events_(bus, clock, "world/demo_change_detector", "/world/events"),
        sub_(bus.subscribe("/perception/observations",
                           [this](std::string_view, const platform::MessagePtr& m) { on_observation(*m); })) {}

  std::uint64_t decode_errors() const { return decode_errors_; }

 private:
  void on_observation(const platform::Message& m) {
    const auto obs = idl::from_bytes<idl::Observation>(m.payload);
    if (!obs) {
      ++decode_errors_;
      return;
    }
    const std::array<double, 3>& pos = obs->pose.position_m;
    idl::ChangeEvent ev;
    ev.track_id = obs->track_id;
    const auto known = reference_.find(obs->track_id);
    if (known == reference_.end()) {
      ev.kind = idl::ChangeKind::appearance;
      ev.new_position_m = pos;
      reference_[obs->track_id] = pos;
    } else {
      const std::array<double, 3>& ref = known->second;
      const double dx = pos[0] - ref[0];
      const double dy = pos[1] - ref[1];
      const double dz = pos[2] - ref[2];
      if (dx * dx + dy * dy + dz * dz < kMinMoveM * kMinMoveM) return;
      ev.kind = idl::ChangeKind::displacement;
      ev.previous_position_m = ref;
      ev.new_position_m = pos;
      known->second = pos;
    }
    platform::PublishMeta meta;
    meta.capture_ns = m.env.capture_time_ns;  // l'événement hérite de l'instant de capture de sa cause
    meta.frame_id = m.env.frame_id;
    meta.cause_ids = {m.env.msg_id};
    meta.confidence = obs->quality;
    meta.provenance = idl::Provenance::inferred;
    events_.publish(ev, meta);
  }

  platform::Publisher<idl::ChangeEvent> events_;
  std::map<std::uint64_t, std::array<double, 3>> reference_;
  std::uint64_t decode_errors_ = 0;
  platform::Subscription sub_;  // en dernier : détruit en premier
};

}  // namespace acai::sim
