#!/usr/bin/env python3
"""Lecture des enregistrements ACAILOG v1 (format : platform/include/acai/platform/log.hpp), Python >= 3.9.

  python3 tools/acai_log.py stats fichier.acailog                 messages par topic, durée, état de fin de fichier
  python3 tools/acai_log.py dump fichier.acailog [--topic TOPIC]  un objet JSON par ligne
"""
from __future__ import annotations

import argparse
import dataclasses
import enum
import json
import struct
import sys
import zlib
from pathlib import Path
from typing import List, NamedTuple, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "interfaces" / "python"))
from acai_idl import codec, messages  # noqa: E402

MAGIC = b"ACAILOG1"
FORMAT_VERSION = 1
HEADER_SIZE = 16
MAX_RECORD = 64 * 1024 * 1024


class Record(NamedTuple):
    topic: str
    envelope: messages.Envelope
    payload: bytes


def read_log(path) -> Tuple[List[Record], str]:
    """Renvoie (enregistrements valides, état). État : end | truncated | corrupt | bad_header (comme ReadStatus en C++)."""
    data = Path(path).read_bytes()
    if len(data) < HEADER_SIZE or data[:8] != MAGIC or struct.unpack_from("<I", data, 8)[0] != FORMAT_VERSION:
        return [], "bad_header"
    pos, records = HEADER_SIZE, []
    while True:
        if pos == len(data):
            return records, "end"
        if pos + 4 > len(data):
            return records, "truncated"
        (length,) = struct.unpack_from("<I", data, pos)
        if length == 0 or length > MAX_RECORD:
            return records, "corrupt"
        if pos + 4 + length + 4 > len(data):
            return records, "truncated"
        body = data[pos + 4:pos + 4 + length]
        (crc,) = struct.unpack_from("<I", data, pos + 4 + length)
        if (zlib.crc32(body) & 0xFFFFFFFF) != crc:
            return records, "corrupt"
        try:
            (topic_len,) = struct.unpack_from("<H", body, 0)
            topic = body[2:2 + topic_len].decode("utf-8")
            envelope, p = codec.decode_from(messages.Envelope, body, 2 + topic_len)
            (payload_len,) = struct.unpack_from("<I", body, p)
            payload = body[p + 4:p + 4 + payload_len]
            if len(payload) != payload_len or p + 4 + payload_len != len(body):
                return records, "corrupt"
        except (codec.DecodeError, struct.error, UnicodeDecodeError):
            return records, "corrupt"
        records.append(Record(topic, envelope, payload))
        pos += 4 + length + 4


def decode_payload(rec: Record):
    """Décode la charge utile d'après le schéma de l'enveloppe ; None si le schéma est inconnu."""
    cls = messages.MESSAGES.get(rec.envelope.schema.name)
    return None if cls is None else codec.decode(cls, rec.payload)


def jsonable(value):
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return {f.name: jsonable(getattr(value, f.name)) for f in dataclasses.fields(value)}
    if isinstance(value, enum.Enum):
        return value.name
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    return value


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p_stats = sub.add_parser("stats")
    p_stats.add_argument("file")
    p_dump = sub.add_parser("dump")
    p_dump.add_argument("file")
    p_dump.add_argument("--topic")
    args = ap.parse_args(argv)

    records, status = read_log(args.file)
    if args.cmd == "stats":
        counts = {}
        for r in records:
            counts[r.topic] = counts.get(r.topic, 0) + 1
        for topic in sorted(counts):
            print("%8d  %s" % (counts[topic], topic))
        if records:
            span_ns = records[-1].envelope.publish_time_ns - records[0].envelope.publish_time_ns
            print("durée : %.3f s (horloge de publication)" % (span_ns / 1e9))
        print("fin de fichier : %s" % status)
        return 0 if status == "end" else 1
    for r in records:
        if args.topic and r.topic != args.topic:
            continue
        env = r.envelope
        payload = decode_payload(r)
        print(json.dumps({
            "topic": r.topic, "msg_id": env.msg_id, "source": env.source,
            "schema": "%s@%d.%d.%d" % (env.schema.name, env.schema.version_major, env.schema.version_minor,
                                       env.schema.version_patch),
            "capture_time_ns": env.capture_time_ns, "publish_time_ns": env.publish_time_ns,
            "cause_ids": env.cause_ids, "provenance": jsonable(env.provenance),
            "payload": jsonable(payload) if payload is not None else "<schéma inconnu : %d octets>" % len(r.payload),
        }, ensure_ascii=False))
    return 0 if status == "end" else 1


if __name__ == "__main__":
    sys.exit(main())
