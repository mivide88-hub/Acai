// Démonstration de P0 (porte G0, « rejeu déterministe démontré ») :
// scénario simulé -> bus -> détecteur -> enregistrement, puis rejeu des seules entrées dans un système neuf,
// puis comparaison octet à octet des deux enregistrements.
//
//   acai_demo [--out DOSSIER] [--seed N] [--check]      (--check : une seule ligne de sortie, code retour 0 si identiques)
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <string>

#include "acai/idl/idl.hpp"
#include "acai/platform/log.hpp"
#include "acai/sim/pipeline.hpp"

namespace {

void print_summary(const std::string& path) {
  acai::platform::LogReader reader(path);
  acai::platform::LogRecord rec;
  std::map<std::string, std::uint64_t> counts;
  std::printf("evenements detectes :\n");
  while (reader.next(rec) == acai::platform::ReadStatus::Ok) {
    ++counts[rec.topic];
    if (rec.topic != "/world/events") continue;
    const auto ev = acai::idl::from_bytes<acai::idl::ChangeEvent>(rec.message.payload);
    if (!ev || !ev->new_position_m) continue;
    const auto& p = *ev->new_position_m;
    std::printf("  t = %.3f s  %-12s piste %" PRIu64 "  ->  (%.3f, %.3f, %.3f) m\n",
                static_cast<double>(rec.message.env.capture_time_ns) / 1e9, acai::idl::to_string(ev->kind), ev->track_id,
                p[0], p[1], p[2]);
  }
  std::printf("messages enregistres :\n");
  for (const auto& [topic, n] : counts) std::printf("  %6" PRIu64 "  %s\n", n, topic.c_str());
}

}  // namespace

int main(int argc, char** argv) {
  std::string out_dir = "acai_demo_out";
  acai::sim::ScenarioConfig cfg;
  bool check = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--out" && i + 1 < argc) {
      out_dir = argv[++i];
    } else if (a == "--seed" && i + 1 < argc) {
      cfg.seed = std::strtoull(argv[++i], nullptr, 10);
    } else if (a == "--check") {
      check = true;
    } else {
      std::fprintf(stderr, "usage : acai_demo [--out DOSSIER] [--seed N] [--check]\n");
      return 2;
    }
  }
  std::error_code ec;
  std::filesystem::create_directories(out_dir, ec);
  const std::string live = out_dir + "/live.acailog";
  const std::string replayed = out_dir + "/replay.acailog";

  if (!acai::sim::record_live_run(live, cfg)) {
    std::fprintf(stderr, "echec : enregistrement du run en direct (%s)\n", live.c_str());
    return 1;
  }
  acai::platform::ReplayStats stats;
  if (!acai::sim::replay_run(live, replayed, &stats)) {
    std::fprintf(stderr, "echec : rejeu (%s)\n", live.c_str());
    return 1;
  }
  const bool identical = acai::sim::files_identical(live, replayed);

  if (!check) {
    print_summary(live);
    std::printf("rejeu : %" PRIu64 " messages d'entree rejoues, %" PRIu64 " derives regeneres par le systeme\n",
                stats.replayed, stats.skipped);
    std::printf("empreinte FNV-1a  direct : %016" PRIx64 "\n", acai::sim::file_digest(live));
    std::printf("empreinte FNV-1a  rejeu  : %016" PRIx64 "\n", acai::sim::file_digest(replayed));
  }
  std::printf("rejeu deterministe : %s (graine %" PRIu64 ")\n", identical ? "OK, enregistrements identiques" : "ECHEC",
              cfg.seed);
  return identical ? 0 : 1;
}
