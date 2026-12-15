// Journal d'enregistrement ACAILOG v1 (PLT-10) : append-only, un enregistrement = un message du bus.
//
//   fichier       := en-tête enregistrement*
//   en-tête       := "ACAILOG1" (8 octets) | u32 format_version (= 1) | u32 réservé (= 0)
//   enregistrement:= u32 longueur_corps | corps | u32 crc32(corps)
//   corps         := u16 longueur_topic | topic UTF-8 | Envelope (encodage IDL) | u32 longueur_payload | payload
//
// Entiers en little-endian. Le lecteur s'arrête proprement sur un fichier tronqué (coupure brutale) ou corrompu (CRC).
#pragma once

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

#include <fcntl.h>
#include <unistd.h>

#include "acai/idl/idl.hpp"
#include "acai/platform/bus.hpp"
#include "acai/platform/integrity.hpp"

namespace acai::platform {

inline constexpr std::array<std::uint8_t, 8> kLogMagic = {'A', 'C', 'A', 'I', 'L', 'O', 'G', '1'};
inline constexpr std::uint32_t kLogFormatVersion = 1;
inline constexpr std::size_t kLogHeaderSize = 16;
inline constexpr std::uint32_t kLogMaxRecordBytes = 64u * 1024u * 1024u;

// Vide les tampons de la bibliothèque puis force l'écriture sur le support.
// macOS : fsync() ne vide PAS le cache du disque ; F_FULLFSYNC, si (voir docs/macos.md et ADR-0004).
inline bool durable_sync(std::FILE* f) {
  if (f == nullptr || std::fflush(f) != 0) return false;
  const int fd = ::fileno(f);
  if (fd < 0) return false;
#if defined(__APPLE__)
  if (::fcntl(fd, F_FULLFSYNC) == 0) return true;
  return ::fsync(fd) == 0;  // repli : certains systèmes de fichiers n'acceptent pas F_FULLFSYNC
#elif defined(__linux__)
  return ::fdatasync(fd) == 0;
#else
  return ::fsync(fd) == 0;
#endif
}

class LogWriter {
 public:
  explicit LogWriter(const std::string& path) : f_(std::fopen(path.c_str(), "wb")) {
    if (f_ == nullptr) return;
    std::vector<std::uint8_t> header(kLogMagic.begin(), kLogMagic.end());
    idl::ByteWriter w(header);
    w.put_u32(kLogFormatVersion);
    w.put_u32(0);
    ok_ = write(header);
  }
  LogWriter(const LogWriter&) = delete;
  LogWriter& operator=(const LogWriter&) = delete;
  ~LogWriter() { close(); }

  bool ok() const { return ok_; }
  std::uint64_t bytes_written() const { return bytes_; }

  bool append(std::string_view topic, const Message& m) {
    if (!ok_ || topic.size() > 0xFFFFu) return false;
    std::vector<std::uint8_t> body;
    idl::ByteWriter bw(body);
    bw.put_u16(static_cast<std::uint16_t>(topic.size()));
    bw.put_bytes(reinterpret_cast<const std::uint8_t*>(topic.data()), topic.size());
    idl::put(bw, m.env);
    bw.put_u32(static_cast<std::uint32_t>(m.payload.size()));
    bw.put_bytes(m.payload.data(), m.payload.size());

    std::vector<std::uint8_t> record;
    idl::ByteWriter rw(record);
    rw.put_u32(static_cast<std::uint32_t>(body.size()));
    rw.put_bytes(body.data(), body.size());
    rw.put_u32(crc32(body.data(), body.size()));
    return write(record);
  }

  bool sync() { return ok_ && durable_sync(f_); }

  bool close() {
    bool good = ok_;
    if (f_ != nullptr) {
      good = (std::fclose(f_) == 0) && good;
      f_ = nullptr;
    }
    ok_ = false;
    return good;
  }

 private:
  bool write(const std::vector<std::uint8_t>& bytes) {
    if (std::fwrite(bytes.data(), 1, bytes.size(), f_) != bytes.size()) {
      ok_ = false;
      return false;
    }
    bytes_ += bytes.size();
    return true;
  }
  std::FILE* f_ = nullptr;
  bool ok_ = false;
  std::uint64_t bytes_ = 0;
};

struct LogRecord {
  std::string topic;
  Message message;
};

enum class ReadStatus : std::uint8_t {
  Ok,             // un enregistrement a été lu
  End,            // fin de fichier propre, sur une frontière d'enregistrement
  TruncatedTail,  // le fichier s'arrête au milieu d'un enregistrement (coupure brutale)
  Corrupt         // longueur invalide, CRC faux ou corps illisible
};

class LogReader {
 public:
  explicit LogReader(const std::string& path) : f_(std::fopen(path.c_str(), "rb")) {
    if (f_ == nullptr) return;
    std::array<std::uint8_t, kLogHeaderSize> header{};
    if (std::fread(header.data(), 1, header.size(), f_) != header.size()) return;
    if (std::memcmp(header.data(), kLogMagic.data(), kLogMagic.size()) != 0) return;
    idl::ByteReader r(header.data() + kLogMagic.size(), header.size() - kLogMagic.size());
    ok_ = (r.get_u32() == kLogFormatVersion);
  }
  LogReader(const LogReader&) = delete;
  LogReader& operator=(const LogReader&) = delete;
  ~LogReader() {
    if (f_ != nullptr) std::fclose(f_);
  }

  bool ok() const { return ok_; }

  ReadStatus next(LogRecord& out) {
    if (!ok_) return ReadStatus::Corrupt;
    std::array<std::uint8_t, 4> word{};
    const std::size_t got = std::fread(word.data(), 1, word.size(), f_);
    if (got == 0) return ReadStatus::End;
    if (got < word.size()) return ReadStatus::TruncatedTail;
    const std::uint32_t length = idl::ByteReader(word.data(), word.size()).get_u32();
    if (length == 0 || length > kLogMaxRecordBytes) return ReadStatus::Corrupt;

    std::vector<std::uint8_t> body(length);
    if (std::fread(body.data(), 1, body.size(), f_) != body.size()) return ReadStatus::TruncatedTail;
    if (std::fread(word.data(), 1, word.size(), f_) != word.size()) return ReadStatus::TruncatedTail;
    if (idl::ByteReader(word.data(), word.size()).get_u32() != crc32(body.data(), body.size())) {
      return ReadStatus::Corrupt;
    }

    idl::ByteReader r(body.data(), body.size());
    const std::uint16_t topic_len = r.get_u16();
    const std::uint8_t* topic = r.take(topic_len);
    if (topic == nullptr) return ReadStatus::Corrupt;
    out.topic.assign(reinterpret_cast<const char*>(topic), topic_len);
    idl::get(r, out.message.env);
    const std::uint32_t payload_len = r.get_u32();
    const std::uint8_t* payload = r.take(payload_len);
    if (!r.ok() || payload == nullptr || r.remaining() != 0) return ReadStatus::Corrupt;
    out.message.payload.assign(payload, payload + payload_len);
    return ReadStatus::Ok;
  }

 private:
  std::FILE* f_ = nullptr;
  bool ok_ = false;
};

}  // namespace acai::platform
