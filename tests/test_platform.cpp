// Plateforme : horloges, PRNG, intégrité, bus mémoire, éditeur de messages.
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "acai/idl/idl.hpp"
#include "acai/platform/bus.hpp"
#include "acai/platform/clock.hpp"
#include "acai/platform/integrity.hpp"
#include "acai/platform/log.hpp"
#include "acai/platform/prng.hpp"
#include "testing.hpp"

using namespace acai::platform;
namespace idl = acai::idl;

namespace {
MessagePtr make_msg(std::uint64_t id) {
  auto m = std::make_shared<Message>();
  m->env.msg_id = id;
  return m;
}
const std::uint8_t* bytes_of(const std::string& s) { return reinterpret_cast<const std::uint8_t*>(s.data()); }
}  // namespace

ACAI_TEST(sim_clock_follows_set_and_advance) {
  SimClock c(5);
  CHECK_EQ(c.now_ns(), 5);
  c.advance_ns(10);
  CHECK_EQ(c.now_ns(), 15);
  c.set_ns(100);
  CHECK_EQ(c.now_ns(), 100);
}

ACAI_TEST(monotonic_clock_never_goes_backwards) {
  MonotonicClock c;
  TimeNs prev = c.now_ns();
  for (int i = 0; i < 100000; ++i) {
    const TimeNs now = c.now_ns();
    CHECK(now >= prev);
    prev = now;
  }
}

ACAI_TEST(splitmix64_matches_reference_vectors) {
  SplitMix64 a(0);  // vecteurs calculés avec une implémentation Python indépendante
  CHECK_EQ(a.next_u64(), 0xE220A8397B1DCDAFULL);
  CHECK_EQ(a.next_u64(), 0x6E789E6AA1B965F4ULL);
  CHECK_EQ(a.next_u64(), 0x06C45D188009454FULL);
  SplitMix64 b(42);
  CHECK_EQ(b.next_u64(), 0xBDD732262FEB6E95ULL);
  CHECK_EQ(b.next_u64(), 0x28EFE333B266F103ULL);
}

ACAI_TEST(splitmix64_range_is_inclusive_on_both_ends) {
  SplitMix64 r(7);
  std::int64_t lo = 100;
  std::int64_t hi = -100;
  for (int i = 0; i < 10000; ++i) {
    const std::int64_t v = r.range(-3, 3);
    lo = v < lo ? v : lo;
    hi = v > hi ? v : hi;
  }
  CHECK_EQ(lo, -3);
  CHECK_EQ(hi, 3);
}

ACAI_TEST(crc32_matches_the_standard_check_value) {
  const std::string s = "123456789";
  CHECK_EQ(crc32(bytes_of(s), s.size()), 0xCBF43926u);
}

ACAI_TEST(fnv1a_matches_reference_vectors) {
  const std::string a = "a";
  CHECK_EQ(fnv1a64(nullptr, 0), 0xCBF29CE484222325ULL);
  CHECK_EQ(fnv1a64(bytes_of(a), a.size()), 0xAF63DC4C8601EC8CULL);
  CHECK_EQ(fnv1a32("a"), 0xE40C292Cu);
}

ACAI_TEST(bus_delivers_in_publication_order_to_exact_and_wildcard_subscribers) {
  InMemoryBus bus;
  std::vector<std::string> seen;
  auto exact = bus.subscribe("/a", [&](std::string_view t, const MessagePtr& m) {
    seen.push_back("exact:" + std::string(t) + ":" + std::to_string(m->env.msg_id));
  });
  auto all = bus.subscribe("*", [&](std::string_view t, const MessagePtr& m) {
    seen.push_back("all:" + std::string(t) + ":" + std::to_string(m->env.msg_id));
  });
  bus.publish("/a", make_msg(1));
  bus.publish("/b", make_msg(2));
  const std::vector<std::string> expected = {"exact:/a:1", "all:/a:1", "all:/b:2"};
  CHECK_EQ(seen, expected);
}

ACAI_TEST(bus_stops_delivering_when_the_subscription_is_destroyed) {
  InMemoryBus bus;
  int count = 0;
  {
    auto sub = bus.subscribe("/a", [&](std::string_view, const MessagePtr&) { ++count; });
    bus.publish("/a", make_msg(1));
  }
  bus.publish("/a", make_msg(2));
  CHECK_EQ(count, 1);
}

ACAI_TEST(bus_handlers_may_publish_reentrantly) {
  InMemoryBus bus;
  std::vector<std::string> seen;
  auto all = bus.subscribe("*", [&](std::string_view t, const MessagePtr&) { seen.emplace_back(t); });
  auto relay = bus.subscribe("/in", [&](std::string_view, const MessagePtr&) { bus.publish("/out", make_msg(99)); });
  bus.publish("/in", make_msg(1));
  const std::vector<std::string> expected = {"/in", "/out"};
  CHECK_EQ(seen, expected);
}

ACAI_TEST(bus_serves_requests_and_reports_a_missing_service) {
  InMemoryBus bus;
  bus.serve("svc/inc", [](const MessagePtr& req) { return make_msg(req->env.msg_id + 1); });
  const auto reply = bus.request("svc/inc", make_msg(10), std::chrono::milliseconds(100));
  CHECK(reply.has_value());
  if (reply) CHECK_EQ((*reply)->env.msg_id, 11u);
  CHECK(!bus.request("svc/none", make_msg(1), std::chrono::milliseconds(100)).has_value());
}

ACAI_TEST(subscription_may_outlive_its_bus) {
  Subscription sub;
  {
    InMemoryBus bus;
    sub = bus.subscribe("*", [](std::string_view, const MessagePtr&) {});
    CHECK(sub.active());
  }
  sub.reset();  // le bus n'existe plus : ne doit ni planter ni fuir
  CHECK(!sub.active());
}

ACAI_TEST(publisher_stamps_envelope_and_payload) {
  SimClock clock(2'000);
  InMemoryBus bus;
  std::vector<MessagePtr> got;
  auto sub = bus.subscribe("/sensors/imu", [&](std::string_view, const MessagePtr& m) { got.push_back(m); });
  Publisher<idl::ImuSample> pub(bus, clock, "sim/imu", "/sensors/imu");

  idl::ImuSample sample;
  sample.accel_mps2 = {0.0, 0.0, 9.5};
  PublishMeta meta;
  meta.capture_ns = 1'500;
  meta.frame_id = "base_link";
  meta.cause_ids = {42};
  meta.confidence = 0.5f;
  const MessagePtr sent = pub.publish(sample, meta);

  CHECK_EQ(got.size(), 1u);
  if (got.size() == 1) CHECK(got[0] == sent);
  const idl::Envelope& e = sent->env;
  CHECK_EQ(e.schema.name, std::string("acai.ImuSample"));
  CHECK_EQ(e.schema.version_major, 0);
  CHECK_EQ(e.schema.version_minor, 1);
  CHECK_EQ(e.source, std::string("sim/imu"));
  CHECK_EQ(e.capture_time_ns, 1'500);
  CHECK_EQ(e.publish_time_ns, 2'000);
  CHECK_EQ(e.frame_id, std::string("base_link"));
  CHECK(e.cause_ids == std::vector<std::uint64_t>{42});
  CHECK(e.confidence.has_value() && *e.confidence == 0.5f);
  CHECK(e.provenance == idl::Provenance::observed);
  CHECK(e.qos == idl::Qos::stream);  // vient de l'IDL, pas de l'appelant
  const auto back = idl::from_bytes<idl::ImuSample>(sent->payload);
  CHECK(back.has_value() && *back == sample);
}

ACAI_TEST(publisher_ids_are_unique_per_source_and_across_sources) {
  SimClock clock;
  InMemoryBus bus;
  Publisher<idl::ImuSample> a(bus, clock, "sim/a", "/a");
  Publisher<idl::ImuSample> b(bus, clock, "sim/b", "/b");
  const idl::ImuSample s;
  const PublishMeta meta;
  std::set<std::uint64_t> ids;
  const std::uint64_t a1 = a.publish(s, meta)->env.msg_id;
  const std::uint64_t a2 = a.publish(s, meta)->env.msg_id;
  const std::uint64_t b1 = b.publish(s, meta)->env.msg_id;
  ids.insert({a1, a2, b1});
  CHECK_EQ(ids.size(), 3u);
  CHECK_EQ(a1 & 0xFFFFFFFFu, 1u);
  CHECK_EQ(a2 - a1, 1u);
  CHECK_EQ(a1 >> 32, a2 >> 32);
  CHECK(a1 >> 32 != b1 >> 32);
}

ACAI_TEST(bus_rejects_two_sources_sharing_an_id_prefix) {
  // "liquid" et "costarring" ont le même FNV-1a 32 bits.
  InMemoryBus bus;
  CHECK(bus.register_source("liquid").has_value());
  CHECK(!bus.register_source("costarring").has_value());
  CHECK(bus.register_source("liquid").has_value());  // idempotent pour la même source
  SimClock clock;
  bool threw = false;
  try {
    Publisher<idl::ImuSample> p(bus, clock, "costarring", "/x");
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  CHECK(threw);
}

ACAI_TEST(bus_is_safe_under_concurrent_publishers_and_subscribers) {
  InMemoryBus bus;
  SimClock clock;
  std::atomic<int> delivered{0};
  auto counter = bus.subscribe("*", [&](std::string_view, const MessagePtr&) { delivered.fetch_add(1); });
  std::atomic<bool> stop{false};
  std::thread churn([&] {
    while (!stop.load()) {
      auto tmp = bus.subscribe("/thr", [](std::string_view, const MessagePtr&) {});
    }
  });
  std::vector<std::thread> threads;
  threads.reserve(4);
  for (int t = 0; t < 4; ++t) {
    threads.emplace_back([&bus, &clock, t] {
      Publisher<idl::ImuSample> p(bus, clock, "thr/" + std::to_string(t), "/thr");
      const idl::ImuSample s;
      const PublishMeta meta;
      for (int i = 0; i < 2000; ++i) p.publish(s, meta);
    });
  }
  for (auto& th : threads) th.join();
  stop.store(true);
  churn.join();
  CHECK_EQ(delivered.load(), 8000);
}

ACAI_TEST(durable_sync_succeeds_on_a_regular_file) {
  const std::string path = acai::testing::temp_path("durable.bin");
  std::FILE* f = std::fopen(path.c_str(), "wb");
  CHECK(f != nullptr);
  if (f != nullptr) {
    std::fputs("x", f);
    CHECK(durable_sync(f));
    std::fclose(f);
  }
  std::remove(path.c_str());
}
