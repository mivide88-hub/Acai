// Arbres de comportement (EXE-02) : nœuds avec préconditions, délais et annulation ; définitions VALIDÉES avant tout chargement.
//
// Définition (texte, commentaires « ; ... ») :
//   (tree exploration
//     (sequence (cond safety_allows_motion)
//               (action execute_plan :timeout 120000 :pre vision_ok)))
// Nœuds : sequence, fallback (≥ 1 enfant) ; (cond NOM) ; (action NOM [:timeout MS] [:pre COND]...) ; (timeout MS noeud) ; (invert noeud).
// Exécution RÉACTIVE : à chaque tick on réévalue depuis la racine ; un nœud qui tournait et n'est plus atteint est ANNULÉ
// (cancel), ce qui rend les préconditions et l'annulation effectives (batterie critique en pleine navigation, par exemple).
// Aucune dépendance externe (BehaviorTree.CPP reste un candidat, ADR-F-02) ; temps lu dans Ctx (horloge injectée).
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "acai/executive/types.hpp"

namespace acai::executive::bt {

enum class Status : std::uint8_t { success, failure, running };

struct Ctx {
  TimeNs now = 0;
};

struct ActionHandlers {
  std::function<Status(Ctx&)> start;   // premier tick de l'action
  std::function<Status(Ctx&)> tick;    // ticks suivants tant qu'elle tourne
  std::function<void(Ctx&)> cancel;    // annulation (précondition perdue, délai, changement de mode)
};

struct Behaviors {
  std::map<std::string, std::function<bool(Ctx&)>> conditions;
  std::map<std::string, ActionHandlers> actions;
};

struct Node {
  enum class Type : std::uint8_t { sequence, fallback, condition, action, timeout, invert };
  Type type = Type::sequence;
  std::string name;
  std::int64_t timeout_ms = 0;
  std::vector<Node> children;
};

struct Tree {
  std::string name;
  Node root;
};

inline constexpr int kMaxDepth = 16;
inline constexpr int kMaxNodes = 128;
inline constexpr std::size_t kMaxSourceBytes = 32 * 1024;
inline constexpr std::int64_t kMaxTimeoutMs = 3'600'000;

namespace detail {

struct Token {
  enum class Kind : std::uint8_t { lparen, rparen, atom, end } kind = Kind::end;
  std::string text;
  int line = 1;
  int col = 1;
};

inline std::string where(const Token& t) { return std::to_string(t.line) + ":" + std::to_string(t.col) + " : "; }

inline bool atom_char(char c) {
  return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-' || c == ':' || c == '.';
}

inline bool tokenize(const std::string& src, std::vector<Token>& out, std::string& error) {
  int line = 1;
  int col = 1;
  for (std::size_t i = 0; i < src.size();) {
    const char c = src[i];
    if (c == '\n') {
      ++line;
      col = 1;
      ++i;
    } else if (c == ' ' || c == '\t' || c == '\r') {
      ++col;
      ++i;
    } else if (c == ';') {
      while (i < src.size() && src[i] != '\n') ++i;
    } else if (c == '(' || c == ')') {
      out.push_back({c == '(' ? Token::Kind::lparen : Token::Kind::rparen, std::string(1, c), line, col});
      ++col;
      ++i;
    } else if (atom_char(c)) {
      const std::size_t start = i;
      const int start_col = col;
      while (i < src.size() && atom_char(src[i])) {
        ++i;
        ++col;
      }
      out.push_back({Token::Kind::atom, src.substr(start, i - start), line, start_col});
    } else {
      error = std::to_string(line) + ":" + std::to_string(col) + " : caractère inattendu";
      return false;
    }
  }
  out.push_back({Token::Kind::end, "", line, col});
  return true;
}

class Parser {
 public:
  explicit Parser(std::vector<Token> toks) : toks_(std::move(toks)) {}

  // Retourne true si tout le texte est une suite de (tree NOM noeud). Sinon `error` décrit la première faute de syntaxe.
  bool parse_all(std::vector<Tree>& out, std::string& error) {
    while (peek().kind != Token::Kind::end) {
      Tree t;
      nodes_ = 0;
      if (!expect(Token::Kind::lparen, error)) return false;
      const Token head = next();
      if (head.kind != Token::Kind::atom || head.text != "tree") return fail(head, "« tree » attendu", error);
      const Token name = next();
      if (name.kind != Token::Kind::atom) return fail(name, "nom d'arbre attendu", error);
      t.name = name.text;
      if (!parse_node(t.root, 1, error)) return false;
      if (!expect(Token::Kind::rparen, error)) return false;
      out.push_back(std::move(t));
    }
    return true;
  }

 private:
  const Token& peek() const { return toks_[i_]; }
  Token next() {
    Token t = toks_[i_];
    if (i_ + 1 < toks_.size()) ++i_;
    return t;
  }
  static bool fail(const Token& at, const std::string& msg, std::string& error) {
    error = where(at) + msg;
    return false;
  }
  bool expect(Token::Kind k, std::string& error) {
    const Token t = next();
    if (t.kind != k) return fail(t, k == Token::Kind::lparen ? "« ( » attendue" : "« ) » attendue", error);
    return true;
  }
  bool parse_int(std::int64_t& out, std::string& error) {
    const Token t = next();
    if (t.kind != Token::Kind::atom || t.text.empty() || t.text.size() > 9) return fail(t, "entier positif attendu (9 chiffres au plus)", error);
    std::int64_t v = 0;
    for (const char ch : t.text) {
      if (ch < '0' || ch > '9') return fail(t, "entier positif attendu", error);
      v = v * 10 + (ch - '0');
    }
    out = v;
    return true;
  }
  static Node make(Node::Type type, std::string name = {}) {
    Node n;
    n.type = type;
    n.name = std::move(name);
    return n;
  }

  bool parse_node(Node& out, int depth, std::string& error) {
    if (depth > kMaxDepth) return fail(peek(), "arbre trop profond (max " + std::to_string(kMaxDepth) + ")", error);
    if (++nodes_ > kMaxNodes) return fail(peek(), "trop de nœuds (max " + std::to_string(kMaxNodes) + ")", error);
    if (!expect(Token::Kind::lparen, error)) return false;
    const Token head = next();
    if (head.kind != Token::Kind::atom) return fail(head, "type de nœud attendu", error);
    if (head.text == "sequence" || head.text == "fallback") {
      out = make(head.text == "sequence" ? Node::Type::sequence : Node::Type::fallback);
      while (peek().kind == Token::Kind::lparen) {
        Node child;
        if (!parse_node(child, depth + 1, error)) return false;
        out.children.push_back(std::move(child));
      }
      if (out.children.empty()) return fail(head, head.text + " sans enfant", error);
    } else if (head.text == "cond") {
      const Token name = next();
      if (name.kind != Token::Kind::atom) return fail(name, "nom de condition attendu", error);
      out = make(Node::Type::condition, name.text);
    } else if (head.text == "action") {
      const Token name = next();
      if (name.kind != Token::Kind::atom) return fail(name, "nom d'action attendu", error);
      Node act = make(Node::Type::action, name.text);
      std::vector<std::string> pre;
      std::int64_t timeout = 0;
      while (peek().kind == Token::Kind::atom) {
        const Token opt = next();
        if (opt.text == ":timeout") {
          if (!parse_int(timeout, error)) return false;
          if (timeout <= 0) return fail(opt, ":timeout doit être > 0", error);
        } else if (opt.text == ":pre") {
          const Token p = next();
          if (p.kind != Token::Kind::atom) return fail(p, "nom de condition attendu après :pre", error);
          pre.push_back(p.text);
        } else {
          return fail(opt, "option inconnue « " + opt.text + " »", error);
        }
      }
      nodes_ += static_cast<int>(pre.size()) + (timeout > 0 ? 1 : 0) + (pre.empty() ? 0 : 1);
      if (nodes_ > kMaxNodes) return fail(head, "trop de nœuds (max " + std::to_string(kMaxNodes) + ")", error);
      Node core = std::move(act);
      if (timeout > 0) {
        Node t = make(Node::Type::timeout);
        t.timeout_ms = timeout;
        t.children.push_back(std::move(core));
        core = std::move(t);
      }
      if (pre.empty()) {
        out = std::move(core);
      } else {
        out = make(Node::Type::sequence);
        for (auto& p : pre) out.children.push_back(make(Node::Type::condition, std::move(p)));
        out.children.push_back(std::move(core));
      }
    } else if (head.text == "timeout") {
      out = make(Node::Type::timeout);
      if (!parse_int(out.timeout_ms, error)) return false;
      Node child;
      if (!parse_node(child, depth + 1, error)) return false;
      out.children.push_back(std::move(child));
    } else if (head.text == "invert") {
      out = make(Node::Type::invert);
      Node child;
      if (!parse_node(child, depth + 1, error)) return false;
      out.children.push_back(std::move(child));
    } else {
      return fail(head, "type de nœud inconnu « " + head.text + " »", error);
    }
    return expect(Token::Kind::rparen, error);
  }

  std::vector<Token> toks_;
  std::size_t i_ = 0;
  int nodes_ = 0;
};

inline int node_depth(const Node& n) {
  int d = 0;
  for (const Node& c : n.children) d = std::max(d, node_depth(c));
  return d + 1;
}

inline void validate_node(const Node& n, const Behaviors& b, const std::string& tree, std::vector<std::string>& errs) {
  if (n.type == Node::Type::condition && b.conditions.find(n.name) == b.conditions.end())
    errs.push_back(tree + " : condition inconnue « " + n.name + " »");
  if (n.type == Node::Type::action && b.actions.find(n.name) == b.actions.end())
    errs.push_back(tree + " : action inconnue « " + n.name + " »");
  if (n.type == Node::Type::timeout && (n.timeout_ms <= 0 || n.timeout_ms > kMaxTimeoutMs))
    errs.push_back(tree + " : délai hors de (0, " + std::to_string(kMaxTimeoutMs) + "] ms");
  for (const Node& c : n.children) validate_node(c, b, tree, errs);
}

}  // namespace detail

// Bibliothèque d'arbres : le chargement est « tout ou rien » (EXE-02 : définitions validées avant chargement).
class Library {
 public:
  // Retourne les erreurs (syntaxe, noms inconnus, délais, profondeur, doublons). Si la liste n'est pas vide, RIEN n'est chargé.
  std::vector<std::string> load(const std::string& text, const Behaviors& behaviors) {
    std::vector<std::string> errs;
    if (text.size() > kMaxSourceBytes) return {"définition trop longue (max " + std::to_string(kMaxSourceBytes) + " octets)"};
    std::vector<detail::Token> toks;
    std::string error;
    if (!detail::tokenize(text, toks, error)) return {error};
    std::vector<Tree> parsed;
    detail::Parser parser(std::move(toks));
    if (!parser.parse_all(parsed, error)) return {error};
    if (parsed.empty()) return {"aucun arbre dans la définition"};
    std::map<std::string, Tree> next;
    for (Tree& t : parsed) {
      detail::validate_node(t.root, behaviors, t.name, errs);
      if (detail::node_depth(t.root) > kMaxDepth) errs.push_back(t.name + " : arbre trop profond");
      if (next.find(t.name) != next.end()) errs.push_back(t.name + " : arbre défini deux fois");
      next.emplace(t.name, std::move(t));
    }
    if (!errs.empty()) return errs;
    trees_ = std::move(next);
    return {};
  }
  const Tree* tree(const std::string& name) const {
    const auto it = trees_.find(name);
    return it == trees_.end() ? nullptr : &it->second;
  }
  std::size_t size() const { return trees_.size(); }

 private:
  std::map<std::string, Tree> trees_;
};

// Exécution d'un arbre validé. Les comportements (`Behaviors`) doivent survivre à l'instance.
class Instance {
 public:
  Instance(const Tree& tree, const Behaviors& behaviors) : behaviors_(&behaviors) {
    compile(tree.root);
    run_.assign(nodes_.size(), 0);
    t0_.assign(nodes_.size(), 0);
  }

  Status tick(Ctx& ctx) { return tick_node(0, ctx); }
  // Annule toutes les actions en cours (changement de mode, mise en sécurité, arrêt).
  void halt(Ctx& ctx) { halt_node(0, ctx); }
  bool running() const {
    for (const std::uint8_t r : run_) {
      if (r != 0) return true;
    }
    return false;
  }

 private:
  struct Compiled {
    Node::Type type = Node::Type::sequence;
    std::int64_t timeout_ms = 0;
    std::vector<std::size_t> kids;
    const std::function<bool(Ctx&)>* cond = nullptr;
    const ActionHandlers* act = nullptr;
  };

  std::size_t compile(const Node& n) {
    const std::size_t idx = nodes_.size();
    nodes_.emplace_back();
    nodes_[idx].type = n.type;
    nodes_[idx].timeout_ms = n.timeout_ms;
    if (n.type == Node::Type::condition) {
      const auto it = behaviors_->conditions.find(n.name);
      if (it == behaviors_->conditions.end()) throw std::invalid_argument("condition inconnue : " + n.name);
      nodes_[idx].cond = &it->second;
    } else if (n.type == Node::Type::action) {
      const auto it = behaviors_->actions.find(n.name);
      if (it == behaviors_->actions.end()) throw std::invalid_argument("action inconnue : " + n.name);
      nodes_[idx].act = &it->second;
    }
    for (const Node& c : n.children) {
      const std::size_t k = compile(c);
      nodes_[idx].kids.push_back(k);
    }
    return idx;
  }

  void halt_node(std::size_t i, Ctx& ctx) {
    Compiled& n = nodes_[i];
    if (n.type == Node::Type::action) {
      if (run_[i] != 0) {
        run_[i] = 0;
        if (n.act->cancel) n.act->cancel(ctx);
      }
      return;
    }
    run_[i] = 0;
    for (const std::size_t k : n.kids) halt_node(k, ctx);
  }

  void halt_after(std::size_t i, std::size_t last_kept, Ctx& ctx) {
    const auto& kids = nodes_[i].kids;
    for (std::size_t j = last_kept + 1; j < kids.size(); ++j) halt_node(kids[j], ctx);
  }

  Status tick_node(std::size_t i, Ctx& ctx) {
    Compiled& n = nodes_[i];
    switch (n.type) {
      case Node::Type::condition:
        return (*n.cond)(ctx) ? Status::success : Status::failure;
      case Node::Type::action: {
        const bool was_running = run_[i] != 0;
        const Status s = was_running ? n.act->tick(ctx) : n.act->start(ctx);
        run_[i] = s == Status::running ? std::uint8_t{1} : std::uint8_t{0};
        return s;
      }
      case Node::Type::sequence:
        for (std::size_t k = 0; k < n.kids.size(); ++k) {
          const Status s = tick_node(n.kids[k], ctx);
          if (s != Status::success) {
            halt_after(i, k, ctx);
            return s;
          }
        }
        return Status::success;
      case Node::Type::fallback:
        for (std::size_t k = 0; k < n.kids.size(); ++k) {
          const Status s = tick_node(n.kids[k], ctx);
          if (s != Status::failure) {
            halt_after(i, k, ctx);
            return s;
          }
        }
        return Status::failure;
      case Node::Type::timeout: {
        if (run_[i] == 0) t0_[i] = ctx.now;
        const Status s = tick_node(n.kids[0], ctx);
        if (s == Status::running) {
          if (ctx.now - t0_[i] >= n.timeout_ms * kMs) {  // délai dépassé : on annule l'enfant et on échoue
            halt_node(n.kids[0], ctx);
            run_[i] = 0;
            return Status::failure;
          }
          run_[i] = 1;
          return s;
        }
        run_[i] = 0;
        return s;
      }
      case Node::Type::invert: {
        const Status s = tick_node(n.kids[0], ctx);
        if (s == Status::success) return Status::failure;
        if (s == Status::failure) return Status::success;
        return s;
      }
    }
    return Status::failure;
  }

  const Behaviors* behaviors_;
  std::vector<Compiled> nodes_;
  std::vector<std::uint8_t> run_;
  std::vector<TimeNs> t0_;
};

}  // namespace acai::executive::bt
