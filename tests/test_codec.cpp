// Contrat IDL : encodage canonique, robustesse du décodage, octets d'or écrits par l'implémentation Python.
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "acai/idl/idl.hpp"
#include "testing.hpp"

using namespace acai::idl;
using acai::testing::read_file;

namespace {

// Valeurs dupliquées dans tests/py/test_idl.py (qui produit les octets d'or).
Envelope sample_envelope() {
  Envelope e;
  e.schema = SchemaId{"acai.Observation", 0, 1, 0};
  e.msg_id = 0x0123456789ABCDEFULL;
  e.source = "sim/camera";
  e.capture_time_ns = 1'000'000'000;
  e.publish_time_ns = 1'000'500'000;
  e.frame_id = "map";
  e.cause_ids = {1, 2, 3};
  e.confidence = 0.75f;
  e.provenance = Provenance::inferred;
  e.validity_ms = 250;
  e.qos = Qos::event;
  return e;
}

Observation sample_observation() {
  Observation o;
  o.track_id = 7;
  o.class_probs = {{"cup", 0.5f}, {"bottle", 0.25f}};
  o.pose.position_m = {1.0, 0.5, 0.0};
  o.pose.orientation_xyzw = {0.0, 0.0, 0.0, 1.0};
  o.pose.covariance_6x6[0] = 0.25;
  o.pose.covariance_6x6[7] = 0.25;
  o.pose.covariance_6x6[14] = 0.25;
  o.source_sensors = {"camera_link"};
  o.quality = 0.5f;
  return o;
}

template <class T>
void check_roundtrip(const T& v) {
  const std::vector<std::uint8_t> bytes = to_bytes(v);
  const std::optional<T> back = from_bytes<T>(bytes);
  CHECK(back.has_value());
  if (back) CHECK(*back == v);
}

template <class T>
void check_every_truncation_is_rejected(const T& v) {
  const std::vector<std::uint8_t> bytes = to_bytes(v);
  for (std::size_t n = 0; n < bytes.size(); ++n) CHECK(!from_bytes<T>(bytes.data(), n).has_value());
  CHECK(from_bytes<T>(bytes.data(), bytes.size()).has_value());
}

}  // namespace

ACAI_TEST(codec_roundtrips_every_message_type) {
  check_roundtrip(sample_envelope());
  check_roundtrip(Envelope{});  // tout vide, confidence absente
  Envelope unicode = sample_envelope();
  unicode.source = "café ☕";
  unicode.confidence.reset();
  check_roundtrip(unicode);

  check_roundtrip(sample_observation());
  check_roundtrip(Observation{});

  ImuSample imu;
  imu.accel_mps2 = {0.0, -0.5, 9.80665};
  imu.gyro_radps = {1e-3, -2e-3, 0.0};
  check_roundtrip(imu);

  ChangeEvent appeared;
  appeared.kind = ChangeKind::appearance;
  appeared.track_id = 1;
  appeared.new_position_m = std::array<double, 3>{1.0, 0.5, 0.0};
  check_roundtrip(appeared);
  ChangeEvent moved = appeared;
  moved.kind = ChangeKind::displacement;
  moved.previous_position_m = std::array<double, 3>{0.7, 0.5, 0.0};
  check_roundtrip(moved);

  ModuleHealth health;
  health.module_name = "world";
  health.state = HealthState::degraded;
  health.cycle_time_ns = 1'234'567;
  health.queue_depth = 3;
  health.dropped_count = 9;
  check_roundtrip(health);
}

ACAI_TEST(codec_encoding_is_canonical_little_endian) {
  std::vector<std::uint8_t> out;
  ByteWriter w(out);
  put(w, std::uint32_t{0x01020304});
  put(w, std::int64_t{-2});
  put(w, 1.0f);
  put(w, true);
  put(w, std::string("ab"));
  put(w, Provenance::imagined);
  const std::vector<std::uint8_t> expected = {0x04, 0x03, 0x02, 0x01,                                // u32
                                              0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,        // i64
                                              0x00, 0x00, 0x80, 0x3F,                                // f32 1.0
                                              0x01,                                                  // bool
                                              0x02, 0x00, 0x00, 0x00, 'a', 'b',                      // string
                                              0x03};                                                 // enum u8
  CHECK(out == expected);
}

ACAI_TEST(codec_rejects_every_truncated_input) {
  check_every_truncation_is_rejected(sample_envelope());
  check_every_truncation_is_rejected(sample_observation());
}

ACAI_TEST(codec_rejects_trailing_bytes_unless_allowed) {
  std::vector<std::uint8_t> bytes = to_bytes(sample_observation());
  bytes.push_back(0);
  CHECK(!from_bytes<Observation>(bytes).has_value());
  CHECK(from_bytes<Observation>(bytes, /*allow_trailing=*/true).has_value());
}

ACAI_TEST(codec_rejects_absurd_lengths_and_invalid_flags) {
  const std::vector<std::uint8_t> huge = {0xFF, 0xFF, 0xFF, 0xFF, 1, 2, 3, 4, 5, 6, 7, 8};
  CHECK(!from_bytes<std::vector<std::uint64_t>>(huge).has_value());  // 4 milliards d'éléments annoncés
  CHECK(!from_bytes<std::string>(huge).has_value());
  CHECK(!from_bytes<bool>(std::vector<std::uint8_t>{2}).has_value());
  CHECK(!from_bytes<std::optional<float>>(std::vector<std::uint8_t>{2}).has_value());
}

ACAI_TEST(codec_matches_golden_bytes_written_by_python) {
  const std::string dir = ACAI_GOLDEN_DIR;
  const std::vector<std::uint8_t> env_golden = read_file(dir + "/envelope_v0_1.bin");
  const std::vector<std::uint8_t> obs_golden = read_file(dir + "/observation_v0_1.bin");
  CHECK(!env_golden.empty());
  CHECK(!obs_golden.empty());
  CHECK(to_bytes(sample_envelope()) == env_golden);
  CHECK(to_bytes(sample_observation()) == obs_golden);
  const std::optional<Envelope> env_back = from_bytes<Envelope>(env_golden);
  CHECK(env_back.has_value() && *env_back == sample_envelope());
  const std::optional<Observation> obs_back = from_bytes<Observation>(obs_golden);
  CHECK(obs_back.has_value() && *obs_back == sample_observation());
}

ACAI_TEST(schema_traits_describe_each_message) {
  const SchemaId id = schema_id_of<Observation>();
  CHECK_EQ(id.name, std::string("acai.Observation"));
  CHECK_EQ(id.version_major, 0);
  CHECK_EQ(id.version_minor, 1);
  CHECK_EQ(id.version_patch, 0);
  CHECK(SchemaTraits<ImuSample>::qos == Qos::stream);
  CHECK(SchemaTraits<Observation>::qos == Qos::event);
  CHECK(SchemaTraits<ChangeEvent>::qos == Qos::event);
  CHECK(SchemaTraits<ModuleHealth>::qos == Qos::state);
}
