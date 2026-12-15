// Suiveur de pose (p3::PoseTracker) : la position du robot arrive par le bus, jamais par un accès direct à un double.
//   - rien n'est connu avant la première pose ; ensuite la dernière pose valide fait foi ;
//   - une pose imaginée, d'une source d'imagination, non finie, illisible ou plus ancienne que la courante est refusée ET comptée ;
//   - lecture concurrente : la paire (x, y) n'est jamais déchirée.
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <thread>

#include "../testing.hpp"
#include "acai/p3/pose.hpp"
#include "acai/platform/bus.hpp"
#include "acai/platform/clock.hpp"

using namespace acai;
using acai::executive::Out;
namespace pt = acai::p3::topics;

namespace {

idl::RobotPose pose_at(double x, double y, platform::TimeNs t, float speed = 0.0F) {
  idl::RobotPose p;
  p.pose.x_m = x;
  p.pose.y_m = y;
  p.pose.yaw_rad = 0.25;
  p.speed_mps = speed;
  p.estimated_ns = t;
  return p;
}

struct Rig {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  p3::PoseTracker tracker{bus};
  Out<idl::RobotPose> feed{bus, clock, pt::kSrcPoseFeed, pt::kRobotPose};
};

}  // namespace

ACAI_TEST(pose_is_unknown_until_the_first_message_then_follows_the_latest) {
  Rig r;
  CHECK(!r.tracker.known());
  const std::array<double, 2> none = r.tracker.xy();
  CHECK(none[0] == 0.0 && none[1] == 0.0);
  r.clock.advance_ns(100'000'000);
  r.feed.send(pose_at(1.5, -2.0, 100'000'000, 0.4F), 100'000'000, {}, 0, idl::Provenance::observed);
  CHECK(r.tracker.known());
  const std::array<double, 2> a = r.tracker.xy();
  CHECK(a[0] == 1.5 && a[1] == -2.0);
  CHECK(r.tracker.yaw() == 0.25);
  CHECK(std::fabs(r.tracker.speed_mps() - 0.4) < 1e-6);
  CHECK_EQ(r.tracker.estimated_ns(), std::int64_t{100'000'000});
  r.feed.send(pose_at(3.0, 0.5, 200'000'000), 200'000'000, {}, 0, idl::Provenance::observed);
  const std::array<double, 2> b = r.tracker.xy();
  CHECK(b[0] == 3.0 && b[1] == 0.5);
  CHECK_EQ(r.tracker.stats().accepted, std::uint64_t{2});
}

ACAI_TEST(pose_refuses_imagined_forged_and_non_finite_and_keeps_the_last_valid_one) {
  Rig r;
  r.feed.send(pose_at(1.0, 1.0, 100), 100, {}, 0, idl::Provenance::observed);
  Out<idl::RobotPose> imagination{r.bus, r.clock, "imagination/pose", pt::kRobotPose};
  Out<idl::RobotPose> intuition{r.bus, r.clock, "intuition/pose", pt::kRobotPose};
  imagination.send(pose_at(9.0, 9.0, 200), 200, {}, 0, idl::Provenance::observed);  // source d'imagination, même étiquetée « observée »
  intuition.send(pose_at(9.0, 9.0, 200), 200, {}, 0, idl::Provenance::inferred);
  r.feed.send(pose_at(8.0, 8.0, 300), 300, {}, 0, idl::Provenance::imagined);       // étiquette « imaginée » sur la source ordinaire
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  r.feed.send(pose_at(nan, 1.0, 400), 400, {}, 0, idl::Provenance::observed);
  r.feed.send(pose_at(1.0, inf, 410), 410, {}, 0, idl::Provenance::observed);
  r.feed.send(pose_at(1.0, 1.0, 420, std::numeric_limits<float>::quiet_NaN()), 420, {}, 0, idl::Provenance::observed);
  idl::RobotPose bad_yaw = pose_at(1.0, 1.0, 430);
  bad_yaw.pose.yaw_rad = -inf;
  r.feed.send(bad_yaw, 430, {}, 0, idl::Provenance::observed);
  const std::array<double, 2> kept = r.tracker.xy();
  CHECK(kept[0] == 1.0 && kept[1] == 1.0);  // la dernière pose valide
  const p3::PoseStats s = r.tracker.stats();
  CHECK_EQ(s.accepted, std::uint64_t{1});
  CHECK_EQ(s.refused_by_gate, std::uint64_t{3});
  CHECK_EQ(s.non_finite, std::uint64_t{4});
}

ACAI_TEST(pose_estimation_older_than_the_current_one_does_not_overwrite_it) {
  Rig r;
  r.feed.send(pose_at(5.0, 5.0, 1000), 1000, {}, 0, idl::Provenance::observed);
  r.feed.send(pose_at(2.0, 2.0, 900), 1000, {}, 0, idl::Provenance::observed);  // un relais en retard : le robot ne recule pas
  const std::array<double, 2> a = r.tracker.xy();
  CHECK(a[0] == 5.0 && a[1] == 5.0);
  CHECK_EQ(r.tracker.stats().stale, std::uint64_t{1});
  r.feed.send(pose_at(6.0, 6.0, 1000), 1100, {}, 0, idl::Provenance::observed);  // même instant : la plus récente publication fait foi
  const std::array<double, 2> b = r.tracker.xy();
  CHECK(b[0] == 6.0 && b[1] == 6.0);
}

ACAI_TEST(pose_message_of_the_wrong_schema_is_counted_and_ignored) {
  Rig r;
  r.feed.send(pose_at(1.0, 2.0, 10), 10, {}, 0, idl::Provenance::observed);
  Out<idl::Observation> wrong{r.bus, r.clock, "hal/pose_wrong", pt::kRobotPose};  // un autre schéma sur le topic de pose
  idl::Observation o;
  o.track_id = 5;
  wrong.send(o, 20, {}, 0, idl::Provenance::observed);
  const std::array<double, 2> a = r.tracker.xy();
  CHECK(a[0] == 1.0 && a[1] == 2.0);
  CHECK_EQ(r.tracker.stats().undecodable, std::uint64_t{1});
}

ACAI_TEST(pose_pair_is_never_torn_under_concurrent_reads) {
  Rig r;
  std::atomic<bool> stop{false};
  std::atomic<std::uint64_t> torn{0}, reads{0};
  std::thread reader([&] {
    while (!stop.load()) {
      const std::array<double, 2> p = r.tracker.xy();
      if (p[0] != p[1]) ++torn;  // chaque pose publiée vérifie x == y : une paire déchirée ne le vérifie plus
      ++reads;
    }
  });
  for (int k = 1; k <= 3000; ++k) {
    const double v = static_cast<double>(k);
    r.feed.send(pose_at(v, v, k), k, {}, 0, idl::Provenance::observed);
  }
  stop.store(true);
  reader.join();
  CHECK_EQ(torn.load(), std::uint64_t{0});
  CHECK(reads.load() > 0);
  const std::array<double, 2> last = r.tracker.xy();
  CHECK(last[0] == 3000.0 && last[1] == 3000.0);
}
