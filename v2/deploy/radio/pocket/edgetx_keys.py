#!/usr/bin/env python3
"""List the YAML key names and enum spellings that EdgeTX accepts in a model file.

It reads two files of an EdgeTX source checkout and writes ``edgetx_keys.json``:
the structs that can be reached from ``struct_ModelData`` and the enums they use.
The fast test ``test_f_radio_estop.py`` checks the Pocket model file against that
list. This script needs the EdgeTX source, so it is not part of a test tier.

    python edgetx_keys.py <edgetx checkout> <tag> <commit>

The Pocket (128x64 screen, target ``PCBX7``) uses ``yaml_datastructs_128x64.cpp``.
"""

from __future__ import annotations

import hashlib
import json
import re
import sys
from pathlib import Path

YAML_DIR = "radio/src/storage/yaml"
FILES = ("yaml_datastructs_128x64.cpp", "yaml_datastructs_funcs.cpp")
BLOCK = re.compile(r"struct Yaml(Node|IdStr)\s+(\w+)\[\]\s*=?\s*\{(.*?)\n\};", re.DOTALL)
ENTRY = re.compile(r"YAML_(\w+)\(\s*\"(\w+)\"\s*,?([^\n]*)")
REF = re.compile(r"\b((?:struct|union|enum)_\w+)\b")
ENUM_ITEM = re.compile(r"\{[^{}]*?\"([^\"]+)\"\s*\}")
EXTRA_ENUMS = ("enum_ModuleType", "enum_SwitchSources", "enum_MixSources")
"""Enums that custom readers use (``r_moduleType``, ``r_swtchSrc``, ``r_mixSrcRaw``)."""
SOUNDS = re.compile(r"_func_sound_lookup\[\]\s*=\s*\{(.*?)\};", re.DOTALL)


def main(root: str, tag: str, commit: str) -> int:
    structs: dict[str, dict[str, dict[str, str | None]]] = {}
    enums: dict[str, list[str]] = {}
    sha: dict[str, str] = {}
    for name in FILES:
        data = (Path(root) / YAML_DIR / name).read_bytes()
        sha[name] = hashlib.sha256(data).hexdigest()
        for kind, ident, body in BLOCK.findall(data.decode("utf-8")):
            if kind == "IdStr":
                enums[ident] = ENUM_ITEM.findall(body)
                continue
            keys: dict[str, dict[str, str | None]] = {}
            for macro, key, rest in ENTRY.findall(body):
                ref = REF.search(rest)
                keys[key] = {"kind": macro, "ref": ref.group(1) if ref else None}
            structs[ident] = keys
    keep: set[str] = set()
    todo = ["struct_ModelData"]
    while todo:
        ident = todo.pop()
        if ident in keep or ident not in structs:
            continue
        keep.add(ident)
        todo += [k["ref"] for k in structs[ident].values() if k["ref"]]
    used_enums = {k["ref"] for s in keep for k in structs[s].values() if k["ref"] in enums}
    used_enums |= set(EXTRA_ENUMS)
    funcs = (Path(root) / YAML_DIR / FILES[1]).read_text(encoding="utf-8")
    sounds = re.findall(r"\"(\w+)\"", SOUNDS.search(funcs).group(1))
    out = {
        "source": {"repository": "EdgeTX/edgetx", "tag": tag, "commit": commit, "sha256": sha},
        "root": "struct_ModelData",
        "structs": {s: structs[s] for s in sorted(keep)},
        "enums": {e: enums[e] for e in sorted(used_enums)},
        "play_sound_names": sounds,
    }
    target = Path(__file__).with_name("edgetx_keys.json")
    target.write_text(json.dumps(out, indent=1, sort_keys=True) + "\n", encoding="utf-8")
    print(f"wrote {target}: {len(keep)} structs, {len(used_enums)} enums")
    return 0


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:4]))
