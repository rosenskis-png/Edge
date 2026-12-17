"""Read-only package integrity and spatial index check. Python standard library."""
import argparse
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path
import struct
import zlib


def check(value, message):
    if not value:
        raise ValueError(message)


def inspect(folder):
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    digest = manifest.pop("content_sha256")
    canonical = json.dumps(manifest, sort_keys=True, separators=(",", ":")).encode()
    check(sha256(canonical).hexdigest() == digest, "manifest hash")
    check(manifest["schema"] == "edge.cottonwood/2", "unsupported schema")
    files = manifest["files"]
    payloads = {p.relative_to(folder).as_posix() for p in folder.rglob("*") if p.is_file()}
    check(payloads == set(files) | {"manifest.json"}, "payload inventory")
    for name, spec in files.items():
        file = folder / name
        check(file.resolve().is_relative_to(folder.resolve()), name)
        check(file.stat().st_size == spec["bytes"], name)
        h, crc = sha256(), 0
        with file.open("rb") as stream:
            while block := stream.read(1024 * 1024):
                h.update(block)
                crc = zlib.crc32(block, crc)
        check(h.hexdigest() == spec["sha256"] and spec["crc32"] == f"{crc:08x}", name)
    for name in ("surface.ctl.f64", "cover.ctl.f32"):
        spec = files[name]
        check(spec["origin"] == [-5122, -6274] and spec["dimensions"] == [5123, 5123], name)
        check(spec["spacing"] == 2 and spec["bytes"] == 5123**2 * (4 if name.endswith(".f32") else 8), name)
    grading = files["exposure/grading.f32"]
    check(grading["bytes"] == 5121**2 * 4 and grading["origin"] == [-5120, -6272]
          and grading["spacing"] == 2 and grading["dimensions"] == [5121, 5121], "grading grid")
    materials = files["obstacles.bin"]["materials"]
    check(materials == dict(zip("12345", ("rock", "wood", "steel", "polyethylene", "painted wood"))),
          "surface material schema")
    ids, counts = set(), Counter()
    print("Package", digest, "seed", manifest["seed"])
    print("Placeholder cover", files["cover.ctl.f32"]["placeholder"])
    print("Class order", files["snowclass.u8"]["palette"])
    for name, fmt in (("obstacles.bin", "<4I9dQ2I"), ("relief.bin", "<2I7d")):
        record = struct.Struct(fmt)
        kinds = Counter()
        with (folder / name).open("rb") as stream:
            offsets = struct.unpack("<1601I", stream.read(6404))
            check(offsets[0] == 0 and offsets[-1] * record.size + 6404 == files[name]["bytes"], name)
            for tile, (lo, hi) in enumerate(zip(offsets, offsets[1:])):
                check(lo <= hi, f"{name} index {tile}")
                data = stream.read(record.size * (hi - lo))
                check(len(data) == record.size * (hi - lo), name)
                for item in record.iter_unpack(data):
                    check(all(map(math.isfinite, item)), f"{name} tile {tile}")
                    kinds[item[0]] += 1
                    if name == "obstacles.bin":
                        uid, material, spare = item[-3:]
                        check(uid and uid not in ids and spare == 0, f"obstacle {uid}")
                        ids.add(uid)
                        counts[materials[str(material)]] += 1
        print(name, "records by type including duplicated border references", dict(sorted(kinds.items())))
    check(dict(counts) == manifest["stats"]["materials"], "material inventory")
    print("Unique anchors", len(ids), "materials", dict(counts))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    inspect(parser.parse_args().folder)
