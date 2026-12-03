"""Check that each advertised scene maps to intact numerical and SVG data."""
from base64 import b64decode
import gzip
import json
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET


def check(study):
    web = study/"web"
    index = json.loads((web/"data.js").read_text().split("window.STUDY_INDEX = ", 1)[1].rstrip(";\n"))
    results = json.loads((study/"results.json").read_text())
    assert index["meta"]["preview"] in index["paths"], study
    assert index["paths"].keys() == results["scenarios"].keys(), study
    for name, asset in index["paths"].items():
        chunks = re.findall(r'"([a-zA-Z0-9+/=]+)"', (web/asset).read_text())
        replay = json.loads(gzip.decompress(b64decode("".join(chunks), validate=True)))
        assert results["scenarios"][name] == replay["metrics"], (study, asset)
        frames = replay["frames"]
        assert len(frames) > 30, (study, asset)
        rods = replay.get("rod_count", index["meta"].get("pairs", 0))
        particles = replay.get("particle_count", 0)
        assert len(frames[0][1]) >= 2*rods+particles, (study, asset)
        assert all(a[0] < b[0] for a, b in zip(frames, frames[1:])), (study, asset)
        assert all(len(f[1]) == len(frames[0][1]) and len(f[2]) == 4 for f in frames), (study, asset)
        assert all(len(point) == 3 for f in frames for point in f[1]), (study, asset)
    root = ET.parse(study/"animation.svg").getroot()
    assert root.find(".//{http://www.w3.org/2000/svg}animate") is not None, study
    assert (study/"animation.svg").stat().st_size < 180_000, study
    print(f"Verified {len(index['paths'])} numerical replays and preview for {study.resolve().name}")


if __name__ == "__main__":
    check(Path(sys.argv[1]))
