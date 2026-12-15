// Encodage canonique ACAI (miroir de interfaces/python/acai_idl/codec.py ; spécification : docs/conventions.md §6).
// Entiers et flottants en little-endian ; string = u32 + octets ; list = u32 + éléments ; array = éléments sans préfixe ;
// optional = u8 (0 ou 1) puis la valeur ; enum = son entier sous-jacent. Aucune exception : le décodage échoue proprement.
#pragma once

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace acai::idl {

static_assert(std::numeric_limits<float>::is_iec559 && std::numeric_limits<double>::is_iec559,
              "L'encodage ACAI suppose des flottants IEEE-754");

class ByteWriter {
 public:
  explicit ByteWriter(std::vector<std::uint8_t>& out) : out_(out) {}
  void put_u8(std::uint8_t v) { out_.push_back(v); }
  void put_u16(std::uint16_t v) { put_le(v, 2); }
  void put_u32(std::uint32_t v) { put_le(v, 4); }
  void put_u64(std::uint64_t v) { put_le(v, 8); }
  void put_bytes(const std::uint8_t* p, std::size_t n) { out_.insert(out_.end(), p, p + n); }

 private:
  void put_le(std::uint64_t v, int n) {
    for (int i = 0; i < n; ++i) out_.push_back(static_cast<std::uint8_t>((v >> (8 * i)) & 0xFFu));
  }
  std::vector<std::uint8_t>& out_;
};

// Lecteur à erreur « collante » : après le premier échec, ok() reste faux et les lectures renvoient 0.
class ByteReader {
 public:
  ByteReader(const std::uint8_t* data, std::size_t size) : p_(data), n_(size) {}
  bool ok() const { return ok_; }
  std::size_t remaining() const { return n_ - pos_; }
  void fail() { ok_ = false; }
  std::uint8_t get_u8() { return static_cast<std::uint8_t>(get_le(1)); }
  std::uint16_t get_u16() { return static_cast<std::uint16_t>(get_le(2)); }
  std::uint32_t get_u32() { return static_cast<std::uint32_t>(get_le(4)); }
  std::uint64_t get_u64() { return get_le(8); }
  const std::uint8_t* take(std::size_t n) {
    if (!ok_ || n > remaining()) {
      ok_ = false;
      return nullptr;
    }
    const std::uint8_t* q = p_ + pos_;
    pos_ += n;
    return q;
  }

 private:
  std::uint64_t get_le(int n) {
    const std::uint8_t* q = take(static_cast<std::size_t>(n));
    if (q == nullptr) return 0;
    std::uint64_t v = 0;
    for (int i = 0; i < n; ++i) v |= static_cast<std::uint64_t>(q[i]) << (8 * i);
    return v;
  }
  const std::uint8_t* p_;
  std::size_t n_;
  std::size_t pos_ = 0;
  bool ok_ = true;
};

// Déclarations anticipées : les conteneurs s'imbriquent (optional<array<...>>, list<struct>...).
// Les entiers sont dispatchés par taille : uint64_t n'est pas le même type sur Linux (unsigned long) et sur macOS
// (unsigned long long), ce qui rendrait ambiguës des surcharges écrites type par type.
template <std::integral T> void put(ByteWriter& w, T v);
template <std::integral T> void get(ByteReader& r, T& v);
inline void put(ByteWriter& w, bool v);
inline void get(ByteReader& r, bool& v);
inline void put(ByteWriter& w, float v);
inline void get(ByteReader& r, float& v);
inline void put(ByteWriter& w, double v);
inline void get(ByteReader& r, double& v);
inline void put(ByteWriter& w, const std::string& v);
inline void get(ByteReader& r, std::string& v);
template <class E> requires std::is_enum_v<E> void put(ByteWriter& w, E v);
template <class E> requires std::is_enum_v<E> void get(ByteReader& r, E& v);
template <class T> void put(ByteWriter& w, const std::vector<T>& v);
template <class T> void get(ByteReader& r, std::vector<T>& v);
template <class T, std::size_t N> void put(ByteWriter& w, const std::array<T, N>& v);
template <class T, std::size_t N> void get(ByteReader& r, std::array<T, N>& v);
template <class T> void put(ByteWriter& w, const std::optional<T>& v);
template <class T> void get(ByteReader& r, std::optional<T>& v);

template <std::integral T>
void put(ByteWriter& w, T v) {
  if constexpr (sizeof(T) == 1) {
    w.put_u8(static_cast<std::uint8_t>(v));
  } else if constexpr (sizeof(T) == 2) {
    w.put_u16(static_cast<std::uint16_t>(v));
  } else if constexpr (sizeof(T) == 4) {
    w.put_u32(static_cast<std::uint32_t>(v));
  } else {
    static_assert(sizeof(T) == 8, "entier de taille non supportée");
    w.put_u64(static_cast<std::uint64_t>(v));
  }
}

template <std::integral T>
void get(ByteReader& r, T& v) {
  if constexpr (sizeof(T) == 1) {
    v = static_cast<T>(r.get_u8());
  } else if constexpr (sizeof(T) == 2) {
    v = static_cast<T>(r.get_u16());
  } else if constexpr (sizeof(T) == 4) {
    v = static_cast<T>(r.get_u32());
  } else {
    static_assert(sizeof(T) == 8, "entier de taille non supportée");
    v = static_cast<T>(r.get_u64());
  }
}

inline void put(ByteWriter& w, bool v) { w.put_u8(static_cast<std::uint8_t>(v ? 1 : 0)); }
inline void get(ByteReader& r, bool& v) {
  const std::uint8_t b = r.get_u8();
  if (b > 1) r.fail();
  v = (b == 1);
}

inline void put(ByteWriter& w, float v) {
  std::uint32_t bits = 0;
  std::memcpy(&bits, &v, sizeof bits);
  w.put_u32(bits);
}
inline void get(ByteReader& r, float& v) {
  const std::uint32_t bits = r.get_u32();
  std::memcpy(&v, &bits, sizeof v);
}
inline void put(ByteWriter& w, double v) {
  std::uint64_t bits = 0;
  std::memcpy(&bits, &v, sizeof bits);
  w.put_u64(bits);
}
inline void get(ByteReader& r, double& v) {
  const std::uint64_t bits = r.get_u64();
  std::memcpy(&v, &bits, sizeof v);
}

inline void put(ByteWriter& w, const std::string& v) {
  w.put_u32(static_cast<std::uint32_t>(v.size()));
  w.put_bytes(reinterpret_cast<const std::uint8_t*>(v.data()), v.size());
}
inline void get(ByteReader& r, std::string& v) {
  const std::uint32_t n = r.get_u32();
  const std::uint8_t* q = r.take(n);
  if (q == nullptr) {
    v.clear();
    return;
  }
  v.assign(reinterpret_cast<const char*>(q), n);
}

template <class E> requires std::is_enum_v<E>
void put(ByteWriter& w, E v) {
  put(w, static_cast<std::underlying_type_t<E>>(v));
}
template <class E> requires std::is_enum_v<E>
void get(ByteReader& r, E& v) {
  std::underlying_type_t<E> raw{};
  get(r, raw);
  v = static_cast<E>(raw);
}

template <class T>
void put(ByteWriter& w, const std::vector<T>& v) {
  w.put_u32(static_cast<std::uint32_t>(v.size()));
  for (const auto& e : v) put(w, e);
}
template <class T>
void get(ByteReader& r, std::vector<T>& v) {
  v.clear();
  const std::uint32_t n = r.get_u32();
  if (!r.ok() || n > r.remaining()) {  // chaque élément occupe au moins 1 octet : refuse les longueurs absurdes
    r.fail();
    return;
  }
  v.reserve(n);
  for (std::uint32_t i = 0; i < n && r.ok(); ++i) {
    T e{};
    get(r, e);
    v.push_back(std::move(e));
  }
}

template <class T, std::size_t N>
void put(ByteWriter& w, const std::array<T, N>& v) {
  for (const auto& e : v) put(w, e);
}
template <class T, std::size_t N>
void get(ByteReader& r, std::array<T, N>& v) {
  for (auto& e : v) get(r, e);
}

template <class T>
void put(ByteWriter& w, const std::optional<T>& v) {
  w.put_u8(static_cast<std::uint8_t>(v.has_value() ? 1 : 0));
  if (v) put(w, *v);
}
template <class T>
void get(ByteReader& r, std::optional<T>& v) {
  const std::uint8_t flag = r.get_u8();
  if (flag == 0) {
    v.reset();
    return;
  }
  if (flag != 1) {
    r.fail();
    v.reset();
    return;
  }
  T t{};
  get(r, t);
  v = std::move(t);
}

template <class T>
std::vector<std::uint8_t> to_bytes(const T& value) {
  std::vector<std::uint8_t> out;
  ByteWriter w(out);
  put(w, value);
  return out;
}

// Décodage strict : échoue si le tampon est tronqué ou (sauf allow_trailing) s'il reste des octets.
template <class T>
std::optional<T> from_bytes(const std::uint8_t* data, std::size_t size, bool allow_trailing = false) {
  ByteReader r(data, size);
  T value{};
  get(r, value);
  if (!r.ok() || (!allow_trailing && r.remaining() != 0)) return std::nullopt;
  return value;
}
template <class T>
std::optional<T> from_bytes(const std::vector<std::uint8_t>& bytes, bool allow_trailing = false) {
  return from_bytes<T>(bytes.data(), bytes.size(), allow_trailing);
}

}  // namespace acai::idl
