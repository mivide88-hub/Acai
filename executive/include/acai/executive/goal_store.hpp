// Persistance des buts et intentions (EXE-07) : instantané ACAILOG écrit de façon atomique (fichier temporaire, sync, renommage).
// Une coupure brutale laisse l'ancien instantané intact. Au redémarrage, les buts reviennent « à revalider » (voir GoalArbiter).
#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "acai/executive/topics.hpp"
#include "acai/executive/types.hpp"
#include "acai/platform/log.hpp"

namespace acai::executive {

class GoalStore {
 public:
  explicit GoalStore(std::string path) : path_(std::move(path)) {}
  bool enabled() const { return !path_.empty(); }

  bool save(const std::vector<idl::GoalState>& goals, TimeNs now) {
    if (!enabled()) return true;
    const std::string tmp = path_ + ".tmp";
    {
      platform::LogWriter w(tmp);
      if (!w.ok()) return false;
      std::uint32_t n = 0;
      for (const idl::GoalState& g : goals) {
        platform::Message m;
        m.env.schema = idl::schema_id_of<idl::GoalState>();
        m.env.msg_id = (static_cast<std::uint64_t>(platform::fnv1a32(topics::kSrcGoals)) << 32) | ++n;
        m.env.source = topics::kSrcGoals;
        m.env.capture_time_ns = now;
        m.env.publish_time_ns = now;
        m.env.frame_id = "map";
        m.env.provenance = idl::Provenance::inferred;
        m.env.qos = idl::Qos::state;
        m.payload = idl::to_bytes(g);
        if (!w.append(topics::kGoalState, m)) return false;
      }
      if (!w.sync() || !w.close()) return false;
    }
    std::error_code ec;
    std::filesystem::rename(tmp, path_, ec);
    return !ec;
  }

  struct Loaded {
    std::vector<idl::GoalState> goals;
    TimeNs saved_at = 0;  // instant (horloge de l'exécution précédente) de l'enregistrement : sert à recaler les dates
    bool clean = true;    // false : fichier illisible ou corrompu, on rend ce qui a pu être lu
  };

  // Un fichier absent donne une liste vide.
  Loaded load() const {
    Loaded out;
    if (!enabled() || !std::filesystem::exists(path_)) return out;
    platform::LogReader r(path_);
    if (!r.ok()) {
      out.clean = false;
      return out;
    }
    platform::LogRecord rec;
    platform::ReadStatus st = platform::ReadStatus::Ok;
    while ((st = r.next(rec)) == platform::ReadStatus::Ok) {
      if (rec.topic != topics::kGoalState) continue;
      if (auto g = decode<idl::GoalState>(rec.message)) {
        out.goals.push_back(std::move(*g));
        out.saved_at = rec.message.env.publish_time_ns;
      }
    }
    if (st != platform::ReadStatus::End) out.clean = false;
    return out;
  }

 private:
  std::string path_;
};

}  // namespace acai::executive
