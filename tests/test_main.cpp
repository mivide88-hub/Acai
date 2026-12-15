#include <cstdio>
#include <cstring>

#include "testing.hpp"

int main(int argc, char** argv) {
  const char* filter = argc > 1 ? argv[1] : nullptr;
  int ran = 0;
  for (const auto& c : acai::testing::registry()) {
    if (filter != nullptr && std::strstr(c.name, filter) == nullptr) continue;
    const int before = acai::testing::failures();
    c.fn();
    std::printf("[%s] %s\n", acai::testing::failures() == before ? " OK " : "FAIL", c.name);
    ++ran;
  }
  std::printf("%d tests, %d verifications en echec\n", ran, acai::testing::failures());
  return (acai::testing::failures() == 0 && ran > 0) ? 0 : 1;
}
