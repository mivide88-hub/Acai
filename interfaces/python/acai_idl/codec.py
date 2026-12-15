"""Encodage canonique ACAI en Python (miroir de interfaces/include/acai/idl/codec.hpp).

Entiers et flottants en little-endian ; string = u32 + octets UTF-8 ; list = u32 + éléments ;
array = éléments sans préfixe ; optional = u8 (0 ou 1) puis la valeur ; enum = son entier sous-jacent.
"""
import re
import struct
from functools import lru_cache

_FMT = {"u8": "<B", "u16": "<H", "u32": "<I", "u64": "<Q", "i8": "<b", "i16": "<h",
        "i32": "<i", "i64": "<q", "f32": "<f", "f64": "<d"}
_SIZE = {name: struct.calcsize(fmt) for name, fmt in _FMT.items()}

REGISTRY = {}  # nom -> ("enum", classe, repr) | ("struct", classe, [(champ, type), ...])


class DecodeError(ValueError):
    """Tampon tronqué, longueur absurde, drapeau invalide ou octets en trop."""


def register_enum(cls, repr_):
    REGISTRY[cls.__name__] = ("enum", cls, repr_)


def register_struct(cls, fields):
    REGISTRY[cls.__name__] = ("struct", cls, list(fields))


@lru_cache(maxsize=None)
def _parse(text):
    text = text.strip()
    for kind in ("list", "optional"):
        m = re.fullmatch(kind + r"<(.+)>", text)
        if m:
            return (kind, _parse(m.group(1)))
    m = re.fullmatch(r"array<(.+),\s*(\d+)>", text)
    if m:
        return ("array", _parse(m.group(1)), int(m.group(2)))
    return ("name", text)


def _encode(ty, value, out):
    kind = ty[0]
    if kind == "list":
        out += struct.pack("<I", len(value))
        for item in value:
            _encode(ty[1], item, out)
    elif kind == "optional":
        if value is None:
            out.append(0)
        else:
            out.append(1)
            _encode(ty[1], value, out)
    elif kind == "array":
        if len(value) != ty[2]:
            raise ValueError("tableau de taille %d au lieu de %d" % (len(value), ty[2]))
        for item in value:
            _encode(ty[1], item, out)
    else:
        name = ty[1]
        if name in _FMT:
            out += struct.pack(_FMT[name], value)
        elif name == "bool":
            out.append(1 if value else 0)
        elif name == "string":
            raw = value.encode("utf-8")
            out += struct.pack("<I", len(raw))
            out += raw
        else:
            entry = REGISTRY[name]
            if entry[0] == "enum":
                _encode(("name", entry[2]), int(value), out)
            else:
                for field_name, field_type in entry[2]:
                    _encode(_parse(field_type), getattr(value, field_name), out)


def _need(buf, pos, n):
    if n > len(buf) - pos:
        raise DecodeError("fin de tampon : %d octet(s) demandé(s), %d disponible(s)" % (n, len(buf) - pos))


def _decode(ty, buf, pos):
    kind = ty[0]
    if kind == "list":
        _need(buf, pos, 4)
        count = struct.unpack_from("<I", buf, pos)[0]
        pos += 4
        if count > len(buf) - pos:  # chaque élément occupe au moins 1 octet
            raise DecodeError("liste de %d éléments dans %d octets" % (count, len(buf) - pos))
        items = []
        for _ in range(count):
            item, pos = _decode(ty[1], buf, pos)
            items.append(item)
        return items, pos
    if kind == "optional":
        _need(buf, pos, 1)
        flag = buf[pos]
        if flag == 0:
            return None, pos + 1
        if flag != 1:
            raise DecodeError("drapeau optional invalide : %d" % flag)
        return _decode(ty[1], buf, pos + 1)
    if kind == "array":
        items = []
        for _ in range(ty[2]):
            item, pos = _decode(ty[1], buf, pos)
            items.append(item)
        return items, pos
    name = ty[1]
    if name in _FMT:
        _need(buf, pos, _SIZE[name])
        return struct.unpack_from(_FMT[name], buf, pos)[0], pos + _SIZE[name]
    if name == "bool":
        _need(buf, pos, 1)
        if buf[pos] > 1:
            raise DecodeError("booléen invalide : %d" % buf[pos])
        return buf[pos] == 1, pos + 1
    if name == "string":
        _need(buf, pos, 4)
        length = struct.unpack_from("<I", buf, pos)[0]
        pos += 4
        _need(buf, pos, length)
        return bytes(buf[pos:pos + length]).decode("utf-8", errors="replace"), pos + length
    entry = REGISTRY[name]
    if entry[0] == "enum":
        value, pos = _decode(("name", entry[2]), buf, pos)
        try:
            return entry[1](value), pos
        except ValueError:  # valeur inconnue (version plus récente) : on garde l'entier
            return value, pos
    kwargs = {}
    for field_name, field_type in entry[2]:
        kwargs[field_name], pos = _decode(_parse(field_type), buf, pos)
    return entry[1](**kwargs), pos


def encode(obj):
    out = bytearray()
    _encode(("name", type(obj).__name__), obj, out)
    return bytes(out)


def decode(cls, data, allow_trailing=False):
    buf = bytes(data)
    value, pos = _decode(("name", cls.__name__), buf, 0)
    if pos != len(buf) and not allow_trailing:
        raise DecodeError("%d octet(s) en trop" % (len(buf) - pos))
    return value


def decode_from(cls, buf, pos):
    """Décode un objet de type `cls` à partir de `pos` ; renvoie (objet, position suivante)."""
    return _decode(("name", cls.__name__), buf, pos)
