// Aides communes aux tests de P3 : requêtes de service (non diffusées sur le bus) et lecture typée des réponses.
#pragma once

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "acai/executive/types.hpp"
#include "acai/platform/bus.hpp"

namespace acai::p3test {

// Message de requête tel qu'un outil ou un autre composant l'enverrait à un service : jamais publié, donc jamais enregistré.
template <class T>
platform::MessagePtr make_request(const T& payload, platform::TimeNs now, const std::string& source = "tools/ask", std::uint64_t id = 1) {
  auto m = std::make_shared<platform::Message>();
  m->env.schema = idl::schema_id_of<T>();
  m->env.msg_id = id;
  m->env.source = source;
  m->env.capture_time_ns = now;
  m->env.publish_time_ns = now;
  m->env.frame_id = "map";
  m->env.qos = idl::SchemaTraits<T>::qos;
  m->payload = idl::to_bytes(payload);
  return m;
}

// Appelle un service et décode sa réponse ; nullopt si le service n'existe pas, répond « rien » ou répond illisible.
template <class Reply, class Req>
std::optional<Reply> ask(platform::Bus& bus, std::string_view service, const Req& req, platform::TimeNs now) {
  const auto r = bus.request(service, make_request(req, now), std::chrono::milliseconds(100));
  if (!r || !*r) return std::nullopt;
  return executive::decode<Reply>(**r);
}

// Collecte de tous les messages du bus, utilisable quand plusieurs fils publient en même temps. sim::Probe, lui, est conçu pour les bancs à
// un seul fil : ses rappels écrivent dans un vecteur sans verrou (ThreadSanitizer l'a montré dans le test de concurrence du service
// d'introspection). Même interface ; items() rend une copie, prise sous le verrou.
class SafeProbe {
 public:
  struct Item {
    std::string topic;
    platform::MessagePtr msg;
  };
  explicit SafeProbe(platform::Bus& bus)
      : sub_(bus.subscribe("*", [this](std::string_view t, const platform::MessagePtr& m) {
          std::lock_guard<std::mutex> lock(mu_);
          items_.push_back({std::string(t), m});
        })) {}
  SafeProbe(const SafeProbe&) = delete;
  SafeProbe& operator=(const SafeProbe&) = delete;
  std::vector<Item> items() const {
    std::lock_guard<std::mutex> lock(mu_);
    return items_;
  }
  std::vector<platform::MessagePtr> messages(const char* topic) const {
    std::vector<platform::MessagePtr> out;
    std::lock_guard<std::mutex> lock(mu_);
    for (const Item& i : items_) {
      if (i.topic == topic) out.push_back(i.msg);
    }
    return out;
  }
  template <class T>
  std::vector<T> all(const char* topic) const {
    std::vector<T> out;
    for (const platform::MessagePtr& m : messages(topic)) {
      if (auto v = executive::decode<T>(*m)) out.push_back(std::move(*v));
    }
    return out;
  }
  std::size_t count(const char* topic) const { return messages(topic).size(); }
  void clear() {
    std::lock_guard<std::mutex> lock(mu_);
    items_.clear();
  }

 private:
  mutable std::mutex mu_;
  std::vector<Item> items_;
  platform::Subscription sub_;  // en dernier : détruit en premier, plus aucun rappel ne vise le reste
};

}  // namespace acai::p3test
