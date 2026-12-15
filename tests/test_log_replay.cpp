// Journal d'enregistrement (format ACAILOG v1), rejeu déterministe et chaîne capteur → bus → détecteur.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "acai/idl/idl.hpp"
#include "acai/platform/bus.hpp"
#include "acai/platform/log.hpp"
#include "acai/platform/recorder.hpp"
#include "acai/sim/pipeline.hpp"
#include "testing.hpp"

using namespace acai::platform;
namespace idl = acai::idl;
namespace sim = acai::sim;
using acai::testing::read_file;
using acai::testing::temp_path;
using acai::testing::write_file;

namespace {

MessagePtr make_message(std::uint64_t id, std::size_t payload_size) {
  auto m = std::make_shared<Message>();
  m->env.schema = idl::SchemaId{"acai.ImuSample", 0, 1, 0};
  m->env.msg_id = id;
  m->env.source = "test/src";
  m->env.capture_time_ns = static_cast<TimeNs>(id) * 1000;
  m->env.publish_time_ns = m->env.capture_time_ns + 5;
  m->env.frame_id = "map";
  m->env.cause_ids = {id - 1};
  m->payload.assign(payload_size, static_cast<std::uint8_t>(id));
  return m;
}

// Écrit `count` enregistrements ; renvoie les offsets de fin d'en-tête puis de chaque enregistrement.
std::vector<std::uint64_t> write_log(const std::string& path, std::uint64_t count) {
  std::vector<std::uint64_t> boundaries;
  LogWriter w(path);
  CHECK(w.ok());
  boundaries.push_back(w.bytes_written());
  for (std::uint64_t id = 1; id <= count; ++id) {
    CHECK(w.append("/t", *make_message(id, static_cast<std::size_t>(id * 3))));
    boundaries.push_back(w.bytes_written());
  }
  CHECK(w.close());
  return boundaries;
}

bool near(double a, double b, double tol) { return std::fabs(a - b) < tol; }

}  // namespace

ACAI_TEST(log_roundtrip_preserves_topics_envelopes_and_payloads) {
  const std::string path = temp_path("roundtrip.acailog");
  const std::vector<std::pair<std::string, MessagePtr>> written = {
      {"/a", make_message(1, 0)}, {"/b/c", make_message(2, 17)}, {"/a", make_message(3, 300)}};
  {
    LogWriter w(path);
    CHECK(w.ok());
    for (const auto& [topic, msg] : written) CHECK(w.append(topic, *msg));
    CHECK(w.sync());
    CHECK(w.close());
  }
  LogReader r(path);
  CHECK(r.ok());
  LogRecord rec;
  for (const auto& [topic, msg] : written) {
    CHECK(r.next(rec) == ReadStatus::Ok);
    CHECK_EQ(rec.topic, topic);
    CHECK(rec.message.env == msg->env);
    CHECK(rec.message.payload == msg->payload);
  }
  CHECK(r.next(rec) == ReadStatus::End);
  std::remove(path.c_str());
}

ACAI_TEST(log_reader_recovers_every_complete_record_after_truncation_at_any_byte) {
  const std::string path = temp_path("trunc_src.acailog");
  const std::string cut_path = temp_path("trunc_cut.acailog");
  const std::vector<std::uint64_t> boundaries = write_log(path, 5);
  const std::vector<std::uint8_t> bytes = read_file(path);
  CHECK_EQ(bytes.size(), boundaries.back());

  for (std::size_t cut = 0; cut <= bytes.size(); ++cut) {
    write_file(cut_path, bytes.data(), cut);
    LogReader r(cut_path);
    if (cut < boundaries.front()) {  // en-tête incomplet
      CHECK(!r.ok());
      continue;
    }
    std::size_t complete = 0;
    for (std::size_t i = 1; i < boundaries.size(); ++i) {
      if (boundaries[i] <= cut) ++complete;
    }
    LogRecord rec;
    std::size_t got = 0;
    ReadStatus status = r.next(rec);
    while (status == ReadStatus::Ok) {
      ++got;
      status = r.next(rec);
    }
    CHECK_EQ(got, complete);
    const bool on_boundary = std::find(boundaries.begin(), boundaries.end(), cut) != boundaries.end();
    CHECK(status == (on_boundary ? ReadStatus::End : ReadStatus::TruncatedTail));
  }
  std::remove(path.c_str());
  std::remove(cut_path.c_str());
}

ACAI_TEST(log_reader_flags_a_corrupted_record_via_crc) {
  const std::string path = temp_path("flip.acailog");
  const std::vector<std::uint64_t> boundaries = write_log(path, 4);
  std::vector<std::uint8_t> bytes = read_file(path);
  bytes[boundaries[3] - 5] ^= 0x40;  // un bit du dernier octet de charge utile du 3e enregistrement : seul le CRC peut le voir
  write_file(path, bytes.data(), bytes.size());

  LogReader r(path);
  LogRecord rec;
  CHECK(r.next(rec) == ReadStatus::Ok);
  CHECK(r.next(rec) == ReadStatus::Ok);
  CHECK(r.next(rec) == ReadStatus::Corrupt);
  std::remove(path.c_str());
}

ACAI_TEST(log_reader_rejects_a_file_without_a_valid_header) {
  const std::string path = temp_path("garbage.acailog");
  const std::vector<std::uint8_t> garbage(32, 0xAB);
  write_file(path, garbage.data(), garbage.size());
  LogReader r(path);
  CHECK(!r.ok());
  CHECK(!LogReader(temp_path("does_not_exist.acailog")).ok());
  std::remove(path.c_str());
}

ACAI_TEST(replaying_the_inputs_reproduces_the_live_run_byte_for_byte) {
  const std::string live = temp_path("live.acailog");
  const std::string replayed = temp_path("replayed.acailog");
  const sim::ScenarioConfig cfg;  // graine 42, 10 s simulées
  CHECK(sim::record_live_run(live, cfg));
  ReplayStats stats;
  CHECK(sim::replay_run(live, replayed, &stats));
  CHECK(sim::files_identical(live, replayed));
  CHECK_EQ(stats.replayed, 1080u);  // 1000 échantillons IMU + 80 observations
  CHECK_EQ(stats.skipped, 2u);      // les 2 événements dérivés sont régénérés, pas rejoués
  CHECK(stats.end_status == ReadStatus::End);
  std::remove(live.c_str());
  std::remove(replayed.c_str());
}

ACAI_TEST(live_run_depends_only_on_the_seed) {
  const std::string a = temp_path("seed_a.acailog");
  const std::string b = temp_path("seed_b.acailog");
  const std::string c = temp_path("seed_c.acailog");
  sim::ScenarioConfig cfg;
  CHECK(sim::record_live_run(a, cfg));
  CHECK(sim::record_live_run(b, cfg));
  CHECK(sim::files_identical(a, b));
  cfg.seed = 43;
  CHECK(sim::record_live_run(c, cfg));
  CHECK(!sim::files_identical(a, c));
  std::remove(a.c_str());
  std::remove(b.c_str());
  std::remove(c.c_str());
}

ACAI_TEST(detector_reports_appearance_then_displacement_caused_by_the_right_observation) {
  const std::string live = temp_path("events.acailog");
  CHECK(sim::record_live_run(live, sim::ScenarioConfig{}));

  std::map<std::string, int> counts;
  std::vector<LogRecord> events;
  std::uint64_t last_observation_id = 0;
  LogReader r(live);
  LogRecord rec;
  while (r.next(rec) == ReadStatus::Ok) {
    ++counts[rec.topic];
    if (rec.topic == "/perception/observations") last_observation_id = rec.message.env.msg_id;
    if (rec.topic == "/world/events") {
      CHECK_EQ(rec.message.env.cause_ids.size(), 1u);
      if (rec.message.env.cause_ids.size() == 1) CHECK_EQ(rec.message.env.cause_ids[0], last_observation_id);
      CHECK(rec.message.env.provenance == idl::Provenance::inferred);
      CHECK_EQ(rec.message.env.source, std::string("world/demo_change_detector"));
      events.push_back(rec);
    }
  }
  CHECK_EQ(counts["/sensors/imu"], 1000);
  CHECK_EQ(counts["/perception/observations"], 80);
  CHECK_EQ(counts["/world/events"], 2);
  CHECK_EQ(events.size(), 2u);
  if (events.size() != 2) return;

  const auto appeared = idl::from_bytes<idl::ChangeEvent>(events[0].message.payload);
  CHECK(appeared.has_value());
  if (appeared) {
    CHECK(appeared->kind == idl::ChangeKind::appearance);
    CHECK_EQ(appeared->track_id, 1u);
    CHECK(!appeared->previous_position_m.has_value());
    CHECK(appeared->new_position_m.has_value());
    if (appeared->new_position_m) {
      CHECK(near((*appeared->new_position_m)[0], 1.0, 0.01));
      CHECK(near((*appeared->new_position_m)[1], 0.5, 0.01));
    }
  }
  CHECK_EQ(events[0].message.env.capture_time_ns, 2'000'000'000);  // apparition à t = 2 s

  const auto moved = idl::from_bytes<idl::ChangeEvent>(events[1].message.payload);
  CHECK(moved.has_value());
  if (moved) {
    CHECK(moved->kind == idl::ChangeKind::displacement);
    CHECK(moved->previous_position_m.has_value() && moved->new_position_m.has_value());
    if (moved->previous_position_m && moved->new_position_m) {
      CHECK(near((*moved->previous_position_m)[0], 1.0, 0.01));
      CHECK(near((*moved->new_position_m)[0], 1.3, 0.01));  // déplacé de 30 cm, seuil = 20 cm
    }
  }
  CHECK_EQ(events[1].message.env.capture_time_ns, 5'000'000'000);  // déplacement à t = 5 s
  std::remove(live.c_str());
}
