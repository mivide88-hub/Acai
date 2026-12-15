// Bus de messages abstrait (PLT-07) et implémentation en mémoire. ROS 2 viendra comme seconde implémentation (ADR-0002).
//
// Contrat de P0 : la livraison est synchrone, dans l'ordre de publication, sur le thread qui publie.
// Le rejeu déterministe (PLT-10) n'est garanti que si l'exécution est pilotée par une seule horloge simulée (mono-thread) ;
// le bus reste sûr en multi-thread, mais l'ordre entre sources concurrentes n'y est pas déterministe.
#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "acai/idl/idl.hpp"
#include "acai/platform/clock.hpp"
#include "acai/platform/integrity.hpp"

namespace acai::platform {

// Un message est immuable une fois publié (PLT-04) : on ne le partage que par pointeur vers const.
struct Message {
  idl::Envelope env;
  std::vector<std::uint8_t> payload;
};
using MessagePtr = std::shared_ptr<const Message>;
using Handler = std::function<void(std::string_view topic, const MessagePtr&)>;
using Server = std::function<MessagePtr(const MessagePtr&)>;

// Désabonnement automatique à la destruction. Peut survivre au bus sans danger.
class Subscription {
 public:
  Subscription() = default;
  explicit Subscription(std::function<void()> cancel) : cancel_(std::move(cancel)) {}
  Subscription(const Subscription&) = delete;
  Subscription& operator=(const Subscription&) = delete;
  Subscription(Subscription&& other) noexcept : cancel_(std::exchange(other.cancel_, nullptr)) {}
  Subscription& operator=(Subscription&& other) noexcept {
    if (this != &other) {
      reset();
      cancel_ = std::exchange(other.cancel_, nullptr);
    }
    return *this;
  }
  ~Subscription() { reset(); }
  void reset() {
    if (cancel_) {
      auto cancel = std::move(cancel_);
      cancel_ = nullptr;
      cancel();
    }
  }
  bool active() const { return static_cast<bool>(cancel_); }

 private:
  std::function<void()> cancel_;
};

class Bus {
 public:
  virtual ~Bus() = default;
  // topic exact, ou "*" pour tout recevoir (enregistreur, outils).
  virtual Subscription subscribe(std::string topic, Handler handler) = 0;
  virtual void publish(std::string_view topic, MessagePtr message) = 0;
  virtual void serve(std::string service, Server server) = 0;
  // Requête/réponse. nullopt si le service n'existe pas. (Le délai ne s'applique pas à l'implémentation synchrone.)
  virtual std::optional<MessagePtr> request(std::string_view service, MessagePtr request,
                                            std::chrono::milliseconds timeout) = 0;
  // Réserve le préfixe de msg_id d'une source ; nullopt si le nom est vide ou si son hash 32 bits entre en collision.
  virtual std::optional<std::uint32_t> register_source(std::string_view name) = 0;
};

class InMemoryBus final : public Bus {
 public:
  Subscription subscribe(std::string topic, Handler handler) override {
    std::uint64_t id = 0;
    {
      std::lock_guard<std::mutex> lock(st_->mu);
      id = st_->next_id++;
      auto next = std::make_shared<SubList>(*st_->subs);  // copie à l'écriture : publish() ne bloque jamais
      next->push_back(Sub{id, std::move(topic), std::move(handler)});
      st_->subs = std::move(next);
    }
    std::weak_ptr<State> weak = st_;
    return Subscription([weak, id] {
      if (auto st = weak.lock()) {
        std::lock_guard<std::mutex> lock(st->mu);
        auto next = std::make_shared<SubList>(*st->subs);
        std::erase_if(*next, [id](const Sub& s) { return s.id == id; });
        st->subs = std::move(next);
      }
    });
  }

  void publish(std::string_view topic, MessagePtr message) override {
    std::shared_ptr<const SubList> subs;
    {
      std::lock_guard<std::mutex> lock(st_->mu);
      subs = st_->subs;
    }
    // Un abonné retiré pendant cette diffusion peut encore la recevoir (instantané de la liste).
    for (const Sub& s : *subs) {
      if (s.topic == "*" || s.topic == topic) s.fn(topic, message);
    }
  }

  void serve(std::string service, Server server) override {
    std::lock_guard<std::mutex> lock(st_->mu);
    st_->servers[std::move(service)] = std::move(server);
  }

  std::optional<MessagePtr> request(std::string_view service, MessagePtr request,
                                    std::chrono::milliseconds /*timeout*/) override {
    Server server;
    {
      std::lock_guard<std::mutex> lock(st_->mu);
      const auto it = st_->servers.find(service);
      if (it == st_->servers.end()) return std::nullopt;
      server = it->second;
    }
    return server(request);
  }

  std::optional<std::uint32_t> register_source(std::string_view name) override {
    if (name.empty()) return std::nullopt;
    const std::uint32_t prefix = fnv1a32(name);
    std::lock_guard<std::mutex> lock(st_->mu);
    const auto [it, inserted] = st_->sources.emplace(prefix, std::string(name));
    if (!inserted && it->second != name) return std::nullopt;
    return prefix;
  }

 private:
  struct Sub {
    std::uint64_t id;
    std::string topic;
    Handler fn;
  };
  using SubList = std::vector<Sub>;
  struct State {
    std::mutex mu;
    std::shared_ptr<const SubList> subs = std::make_shared<const SubList>();
    std::uint64_t next_id = 1;
    std::map<std::string, Server, std::less<>> servers;
    std::map<std::uint32_t, std::string> sources;
  };
  std::shared_ptr<State> st_ = std::make_shared<State>();
};

// Métadonnées fournies par l'appelant ; le reste de l'enveloppe est rempli par Publisher.
struct PublishMeta {
  TimeNs capture_ns = 0;
  std::string frame_id;
  std::vector<std::uint64_t> cause_ids;
  std::optional<float> confidence;
  idl::Provenance provenance = idl::Provenance::observed;
  std::uint32_t validity_ms = 0;  // 0 = sans péremption
};

// Publie des messages typés d'une source sur un topic : remplit l'enveloppe (schéma, msg_id, horodatage, classe de données).
// msg_id = (hash 32 bits de la source << 32) | compteur 32 bits : unique par source, collisions de sources détectées par le bus.
// À 1 kHz, le compteur dure 49 jours : au-delà de l'endurance de 72 h exigée en P7.
template <class T>
class Publisher {
 public:
  Publisher(Bus& bus, const Clock& clock, std::string source, std::string topic)
      : bus_(bus), clock_(clock), source_(std::move(source)), topic_(std::move(topic)) {
    const std::optional<std::uint32_t> prefix = bus_.register_source(source_);
    if (!prefix) throw std::invalid_argument("source vide ou en collision d'identifiant : '" + source_ + "'");
    prefix_ = *prefix;
  }

  MessagePtr publish(const T& payload, const PublishMeta& meta) {
    auto m = std::make_shared<Message>();
    m->env.schema = idl::schema_id_of<T>();
    m->env.msg_id = (static_cast<std::uint64_t>(prefix_) << 32) | static_cast<std::uint64_t>(++counter_);
    m->env.source = source_;
    m->env.capture_time_ns = meta.capture_ns;
    m->env.publish_time_ns = clock_.now_ns();
    m->env.frame_id = meta.frame_id;
    m->env.cause_ids = meta.cause_ids;
    m->env.confidence = meta.confidence;
    m->env.provenance = meta.provenance;
    m->env.validity_ms = meta.validity_ms;
    m->env.qos = idl::SchemaTraits<T>::qos;
    m->payload = idl::to_bytes(payload);
    MessagePtr out = std::move(m);
    bus_.publish(topic_, out);
    return out;
  }

 private:
  Bus& bus_;
  const Clock& clock_;
  std::string source_;
  std::string topic_;
  std::uint32_t prefix_ = 0;
  std::uint32_t counter_ = 0;
};

}  // namespace acai::platform
