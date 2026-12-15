// Enregistreur (abonné « * » qui écrit dans un LogWriter) et rejeu avec horloge simulée (PLT-10).
#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string_view>
#include <utility>

#include "acai/platform/bus.hpp"
#include "acai/platform/clock.hpp"
#include "acai/platform/log.hpp"

namespace acai::platform {

class Recorder {
 public:
  Recorder(Bus& bus, LogWriter& log)
      : log_(log), sub_(bus.subscribe("*", [this](std::string_view topic, const MessagePtr& m) {
          std::lock_guard<std::mutex> lock(mu_);
          if (!log_.append(topic, *m)) failures_.fetch_add(1);
        })) {}
  Recorder(const Recorder&) = delete;
  Recorder& operator=(const Recorder&) = delete;

  std::uint64_t failures() const { return failures_.load(); }

 private:
  LogWriter& log_;
  std::mutex mu_;
  std::atomic<std::uint64_t> failures_{0};
  Subscription sub_;  // en dernier : détruit en premier
};

struct ReplayStats {
  std::uint64_t replayed = 0;
  std::uint64_t skipped = 0;
  ReadStatus end_status = ReadStatus::End;
};

// Republie les messages d'un journal dont `keep(topic)` est vrai, en recalant l'horloge simulée sur l'instant de
// publication d'origine avant chaque message. Les messages conservent leurs identifiants et horodatages d'origine.
template <class TopicFilter>
ReplayStats replay(LogReader& reader, Bus& bus, SimClock& clock, TopicFilter&& keep) {
  ReplayStats stats;
  LogRecord rec;
  for (;;) {
    const ReadStatus status = reader.next(rec);
    if (status != ReadStatus::Ok) {
      stats.end_status = status;
      break;
    }
    if (!keep(std::string_view(rec.topic))) {
      ++stats.skipped;
      continue;
    }
    clock.set_ns(rec.message.env.publish_time_ns);
    bus.publish(rec.topic, std::make_shared<const Message>(std::move(rec.message)));
    ++stats.replayed;
  }
  return stats;
}

}  // namespace acai::platform
