// Chaîne complète de P0 : scénario simulé -> bus -> détecteur -> enregistreur, puis rejeu des seules entrées.
#pragma once

#include <cstdint>
#include <fstream>
#include <iterator>
#include <string>
#include <string_view>
#include <vector>

#include "acai/platform/bus.hpp"
#include "acai/platform/clock.hpp"
#include "acai/platform/integrity.hpp"
#include "acai/platform/log.hpp"
#include "acai/platform/recorder.hpp"
#include "acai/sim/change_detector.hpp"
#include "acai/sim/scenario.hpp"

namespace acai::sim {

// Les entrées sont ce que le monde extérieur fournit ; tout le reste (événements) doit être régénéré par le rejeu.
inline bool is_input_topic(std::string_view topic) {
  return topic.rfind("/sensors/", 0) == 0 || topic.rfind("/perception/", 0) == 0;
}

// Exécute le scénario en direct (horloge simulée) et enregistre tous les messages dans `path`.
inline bool record_live_run(const std::string& path, const ScenarioConfig& cfg) {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  platform::LogWriter log(path);
  if (!log.ok()) return false;
  platform::Recorder recorder(bus, log);  // abonné avant le détecteur : il voit la cause avant sa conséquence
  DemoChangeDetector detector(bus, clock);
  BasicScenario scenario(bus, clock, cfg);
  scenario.run();
  const bool clean = recorder.failures() == 0 && detector.decode_errors() == 0;
  return log.sync() && log.close() && clean;
}

// Rejoue uniquement les entrées de `src` dans un système neuf et enregistre le résultat dans `dst`.
inline bool replay_run(const std::string& src, const std::string& dst, platform::ReplayStats* stats = nullptr) {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  platform::LogReader reader(src);
  if (!reader.ok()) return false;
  platform::LogWriter log(dst);
  if (!log.ok()) return false;
  platform::Recorder recorder(bus, log);
  DemoChangeDetector detector(bus, clock);
  const platform::ReplayStats s = platform::replay(reader, bus, clock, is_input_topic);
  if (stats != nullptr) *stats = s;
  const bool clean = s.end_status == platform::ReadStatus::End && recorder.failures() == 0 &&
                     detector.decode_errors() == 0;
  return log.sync() && log.close() && clean;
}

inline std::vector<std::uint8_t> read_all(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  return std::vector<std::uint8_t>((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

inline bool files_identical(const std::string& a, const std::string& b) {
  const std::vector<std::uint8_t> da = read_all(a);
  return !da.empty() && da == read_all(b);
}

inline std::uint64_t file_digest(const std::string& path) {
  const std::vector<std::uint8_t> d = read_all(path);
  return platform::fnv1a64(d.data(), d.size());
}

}  // namespace acai::sim
