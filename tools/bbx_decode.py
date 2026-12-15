#!/usr/bin/env python3
"""bbx_decode.py — lit une image de boîte noire (SEC-10) : deux emplacements A/B, vérifie marque de fin et CRC,
retient la sauvegarde valide la plus récente et l'exporte en CSV. Fonctionne sur l'image brute du stockage non volatil.

Usage : bbx_decode.py <image.bin> [--slot-size N] [--csv sortie.csv]
Code de sortie : 0 = au moins une sauvegarde valide, 1 = aucune."""
import argparse
import struct
import sys
import zlib

MAGIC, MAGIC_END = 0x31424253, 0x444E4542
HEADER = struct.Struct("<IHHHHIIQI")          # magic, version, rec_size, rate_hz, rsv, seq, count, trigger_t_us, rsv
REC = struct.Struct("<IIBBBB5fHHf")           # t_ms, faults, state, flags, rsv0, rsv1, vbus, max_cur, max_temp, tilt, accel, age_loco, age_cog, max_eff
TRAILER = struct.Struct("<II")
COLS = ["t_ms", "faults", "state", "flags", "vbus", "max_cur", "max_temp", "tilt", "accel", "age_loco_ms", "age_cog_ms", "max_eff_cmd"]
DEFAULT_SLOT = 32 + 3500 * 40 + 8             # SV_BB_HEADER + SV_BB_CAP x 40 + SV_BB_TRAILER (valeurs par défaut de sv_config.h)
assert HEADER.size == 32 and REC.size == 40


def parse_slot(img, slot, slot_size):
    base = slot * slot_size
    if base + HEADER.size > len(img):
        return {"slot": slot, "valid": False, "why": "hors de l'image"}
    magic, ver, rsz, rate, _r0, seq, count, trig, _r1 = HEADER.unpack_from(img, base)
    if magic != MAGIC:
        return {"slot": slot, "valid": False, "why": "pas de sauvegarde (marque absente)"}
    if ver != 1 or rsz != REC.size:
        return {"slot": slot, "valid": False, "why": "version ou taille d'enregistrement inconnues"}
    end = base + HEADER.size + count * REC.size
    if end + TRAILER.size > len(img):
        return {"slot": slot, "valid": False, "why": "nombre d'enregistrements incohérent"}
    crc, mend = TRAILER.unpack_from(img, end)
    if mend != MAGIC_END:
        return {"slot": slot, "valid": False, "why": "incomplète (pas de marque de fin : écriture interrompue)", "seq": seq}
    ok = zlib.crc32(img[base:end]) == crc
    recs = [REC.unpack_from(img, base + HEADER.size + i * REC.size) for i in range(count)] if ok else []
    return {"slot": slot, "valid": ok, "why": "CRC valide" if ok else "CRC INVALIDE (données corrompues)",
            "seq": seq, "count": count, "rate": rate, "trigger_t_us": trig, "records": recs}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("image")
    ap.add_argument("--slot-size", type=int, default=DEFAULT_SLOT)
    ap.add_argument("--csv")
    a = ap.parse_args()
    img = open(a.image, "rb").read()
    slots = [parse_slot(img, i, a.slot_size) for i in (0, 1)]
    for s in slots:
        extra = " seq=%d enregistrements=%d" % (s["seq"], s["count"]) if s.get("valid") else ""
        print("emplacement %d : %s%s" % (s["slot"], s["why"], extra))
    valid = [s for s in slots if s["valid"]]
    if not valid:
        print("aucune sauvegarde valide", file=sys.stderr)
        return 1
    best = max(valid, key=lambda s: s["seq"])
    recs = best["records"]
    print("retenue : emplacement %d (seq %d), %d enregistrements à %d Hz, t_ms %d -> %d, déclenchement à t=%.3f s" %
          (best["slot"], best["seq"], len(recs), best["rate"], recs[0][0], recs[-1][0], best["trigger_t_us"] / 1e6))
    if a.csv:
        with open(a.csv, "w", encoding="utf-8") as fh:
            fh.write(",".join(COLS) + "\n")
            for r in recs:
                t_ms, faults, state, flags, _a, _b, vbus, cur, tmp, tilt, acc, al, ac, eff = r
                fh.write("%d,0x%08x,%d,%d,%.3f,%.3f,%.3f,%.4f,%.3f,%d,%d,%.3f\n" % (t_ms, faults, state, flags, vbus, cur, tmp, tilt, acc, al, ac, eff))
    return 0


if __name__ == "__main__":
    sys.exit(main())
