// Profilage de plateforme (P0, DO-1) : à lancer sur chaque calculateur candidat, puis à comparer les tableaux.
//
//   acai_bench [--quick] [--dir DOSSIER]     (--quick : test de fumée rapide ; --dir : support disque à mesurer)
//
// Les valeurs sont indicatives (pas d'isolation de cœurs, une seule exécution) : elles servent à comparer des machines et à
// calibrer les cibles initiales de PRF-01 et PRF-02, pas à certifier quoi que ce soit.
#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <limits>
#include <string>
#include <thread>
#include <vector>

#include "acai/idl/idl.hpp"
#include "acai/platform/bus.hpp"
#include "acai/platform/clock.hpp"
#include "acai/platform/log.hpp"

using namespace acai;
using std::chrono::steady_clock;

namespace {

double since_ns(steady_clock::time_point t0) {
  return std::chrono::duration<double, std::nano>(steady_clock::now() - t0).count();
}

struct Pct {
  double p50, p95, p99, max;
};
Pct percentiles(std::vector<double> v) {
  std::sort(v.begin(), v.end());
  const auto at = [&v](double q) { return v[static_cast<std::size_t>(q * static_cast<double>(v.size() - 1))]; };
  return {at(0.50), at(0.95), at(0.99), v.back()};
}

std::string f(const char* fmt, double a) {
  char buf[64];
  std::snprintf(buf, sizeof buf, fmt, a);
  return buf;
}
std::string pct_row(const Pct& p, double scale, const char* unit) {
  return f("%.3f", p.p50 / scale) + " / " + f("%.3f", p.p95 / scale) + " / " + f("%.3f", p.p99 / scale) + " / " +
         f("%.3f", p.max / scale) + " " + unit;
}
void row(const char* what, const std::string& value) { std::printf("| %-46s | %-48s |\n", what, value.c_str()); }

idl::Observation sample_observation() {
  idl::Observation o;
  o.track_id = 1;
  o.class_probs = {{"cup", 0.9f}, {"bottle", 0.1f}};
  o.pose.position_m = {1.0, 0.5, 0.0};
  o.pose.orientation_xyzw = {0.0, 0.0, 0.0, 1.0};
  o.source_sensors = {"camera_link"};
  o.quality = 0.95f;
  return o;
}

}  // namespace

int main(int argc, char** argv) {
  bool quick = false;
  std::filesystem::path dir = std::filesystem::temp_directory_path() / "acai_bench";
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--quick") == 0) {
      quick = true;
    } else if (std::strcmp(argv[i], "--dir") == 0 && i + 1 < argc) {
      dir = argv[++i];
    } else {
      std::fprintf(stderr, "usage : acai_bench [--quick] [--dir DOSSIER]\n");
      return 2;
    }
  }
  std::error_code ec;
  std::filesystem::create_directories(dir, ec);

#if defined(__APPLE__)
  const char* os = "macOS";
#elif defined(__linux__)
  const char* os = "Linux";
#else
  const char* os = "autre";
#endif
#if defined(__aarch64__)
  const char* arch = "arm64";
#elif defined(__x86_64__)
  const char* arch = "x86_64";
#else
  const char* arch = "autre";
#endif
#if defined(__clang__)
  const char* compiler = "clang " __clang_version__;
#elif defined(__GNUC__)
  const char* compiler = "gcc " __VERSION__;
#else
  const char* compiler = "inconnu";
#endif
  std::printf("## acai_bench%s\n\n", quick ? " (mode rapide)" : "");
  std::printf("- systeme : %s %s ; compilateur : %s\n", os, arch, compiler);
  std::printf("- coeurs logiques : %u ; support disque mesure : %s\n\n", std::thread::hardware_concurrency(),
              dir.string().c_str());
  std::printf("| %-46s | %-48s |\n|%s|%s|\n", "Mesure", "Valeur", std::string(48, '-').c_str(), std::string(50, '-').c_str());

  // 1. Horloge monotone (PLT-01)
  {
    const int n = quick ? 20000 : 1000000;
    platform::MonotonicClock clock;
    platform::TimeNs prev = clock.now_ns();
    platform::TimeNs min_step = std::numeric_limits<platform::TimeNs>::max();
    const auto t0 = steady_clock::now();
    for (int i = 0; i < n; ++i) {
      const platform::TimeNs now = clock.now_ns();
      if (now > prev && now - prev < min_step) min_step = now - prev;
      prev = now;
    }
    row("horloge : plus petit pas observe", f("%.0f", static_cast<double>(min_step)) + " ns");
    row("horloge : cout d'un appel", f("%.1f", since_ns(t0) / n) + " ns");
  }

  // 2. Gigue de reveil : de combien sleep_for(1 ms) depasse-t-il ? (indicatif pour ROB-04 ; le vrai test est sous PREEMPT_RT)
  {
    const int n = quick ? 20 : 500;
    std::vector<double> over;
    for (int i = 0; i < n; ++i) {
      const auto t0 = steady_clock::now();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      over.push_back(since_ns(t0) - 1e6);
    }
    row("sleep_for(1 ms) : depassement p50/p95/p99/max", pct_row(percentiles(over), 1e3, "us"));
  }

  // 3. Bus en memoire (PLT-07) : publication synchrone vers un abonne
  {
    const int n = quick ? 20000 : 500000;
    platform::InMemoryBus bus;
    std::uint64_t seen = 0;
    auto sub = bus.subscribe("/bench", [&seen](std::string_view, const platform::MessagePtr&) { ++seen; });
    const platform::MessagePtr msg = std::make_shared<platform::Message>();
    const auto t0 = steady_clock::now();
    for (int i = 0; i < n; ++i) bus.publish("/bench", msg);
    const double ns = since_ns(t0) / n;
    row("bus memoire : publication + 1 abonne", f("%.1f", ns) + " ns/message (" + f("%.2f", 1e3 / ns) + " M msg/s)");
    if (seen != static_cast<std::uint64_t>(n)) return 1;
  }

  // 4. Codec IDL
  {
    const int n = quick ? 5000 : 100000;
    const idl::Observation o = sample_observation();
    std::size_t size = 0;
    const auto t0 = steady_clock::now();
    for (int i = 0; i < n; ++i) {
      const std::vector<std::uint8_t> bytes = idl::to_bytes(o);
      size = bytes.size();
      if (!idl::from_bytes<idl::Observation>(bytes)) return 1;
    }
    row("codec : encodage + decodage d'une Observation", f("%.0f", since_ns(t0) / n) + " ns (" + std::to_string(size) + " octets)");
  }

  // 5. Journal ACAILOG : debit sans synchronisation, puis cout de durable_sync (F_FULLFSYNC sous macOS)
  {
    const std::string path = (dir / "bench.acailog").string();
    platform::LogWriter log(path);
    if (!log.ok()) return 1;
    platform::Message m;
    m.env.schema = idl::schema_id_of<idl::Observation>();
    m.env.source = "bench";
    m.env.frame_id = "map";
    m.payload = idl::to_bytes(sample_observation());
    const int n = quick ? 2000 : 50000;
    const auto t0 = steady_clock::now();
    for (int i = 0; i < n; ++i) {
      m.env.msg_id = static_cast<std::uint64_t>(i);
      if (!log.append("/bench", m)) return 1;
    }
    const double s = since_ns(t0) / 1e9;
    row("journal : ecriture sans synchronisation", f("%.1f", static_cast<double>(log.bytes_written()) / 1e6 / s) + " Mo/s");

    const int syncs = quick ? 5 : 50;
    std::vector<double> lat;
    for (int i = 0; i < syncs; ++i) {
      if (!log.append("/bench", m)) return 1;
      const auto t1 = steady_clock::now();
      if (!log.sync()) return 1;
      lat.push_back(since_ns(t1));
    }
    row("journal : durable_sync p50/p95/p99/max", pct_row(percentiles(lat), 1e6, "ms"));
    log.close();
    std::filesystem::remove(path, ec);
  }
  std::printf("\nA coller dans docs/profiling/<machine>.md avec la reference du materiel (DO-1).\n");
  return 0;
}
