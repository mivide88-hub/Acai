// Mini-framework de tests sans dépendance (P0 : zéro dépendance externe).
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include <unistd.h>

namespace acai::testing {

struct Case {
  const char* name;
  void (*fn)();
};
inline std::vector<Case>& registry() {
  static std::vector<Case> r;
  return r;
}
inline int& failures() {
  static int f = 0;
  return f;
}
struct Registrar {
  Registrar(const char* name, void (*fn)()) { registry().push_back({name, fn}); }
};

// Fichiers temporaires uniques par processus.
inline std::string temp_path(const std::string& name) {
  return (std::filesystem::temp_directory_path() / ("acai_tests_" + std::to_string(::getpid()) + "_" + name))
      .string();
}
inline std::vector<std::uint8_t> read_file(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  return std::vector<std::uint8_t>((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}
inline void write_file(const std::string& path, const std::uint8_t* data, std::size_t n) {
  std::ofstream f(path, std::ios::binary | std::ios::trunc);
  f.write(reinterpret_cast<const char*>(data), static_cast<std::streamsize>(n));
}

}  // namespace acai::testing

#define ACAI_TEST(name)                                                         \
  static void name();                                                           \
  static ::acai::testing::Registrar registrar_##name(#name, &name);             \
  static void name()

#define CHECK(cond)                                                                        \
  do {                                                                                     \
    if (!(cond)) {                                                                         \
      std::fprintf(stderr, "  CHECK FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
      ++::acai::testing::failures();                                                       \
    }                                                                                      \
  } while (0)

#define CHECK_EQ(a, b)                                                                     \
  do {                                                                                     \
    const auto& va_ = (a);                                                                 \
    const auto& vb_ = (b);                                                                 \
    if (!(va_ == vb_)) {                                                                   \
      std::fprintf(stderr, "  CHECK_EQ FAILED %s:%d: %s == %s\n", __FILE__, __LINE__, #a, #b); \
      ++::acai::testing::failures();                                                       \
    }                                                                                      \
  } while (0)
