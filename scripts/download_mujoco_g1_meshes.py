"""Download official Unitree G1 29-DOF STL meshes for MuJoCo from unitree_rl_mjlab, plus the
Inspire RH56DFTP hand meshes from unitree_ros (pinned commit, see controllers/inspire_hand.py)."""
import re
import sys
import ssl
from pathlib import Path
import requests
from requests.adapters import HTTPAdapter

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from controllers.inspire_hand import MESH_URL as HAND_MESH_URL, hand_mesh_files  # noqa: E402
G1_XML = ROOT / "checkpoints/unitree_g1_mjlab_velocity_v0/g1_source.xml"
OUT_DIR = ROOT / "assets/robot/mujoco_g1/assets"
BASE_URL = (
    "https://raw.githubusercontent.com/unitreerobotics/unitree_rl_mjlab/"
    "1425b15f73bd4095f0df53709d7c389c3eb9e790/src/assets/robots/unitree_g1/xmls/assets/"
)


class _SystemTLSAdapter(HTTPAdapter):
    def init_poolmanager(self, *args, **kwargs):
        kwargs["ssl_context"] = ssl.create_default_context()
        return super().init_poolmanager(*args, **kwargs)


def main():
    xml_text = G1_XML.read_text(encoding="utf-8")
    files = [(BASE_URL, n) for n in sorted(set(re.findall(r'file="([^"]+\.STL)"', xml_text)))]
    files += [(HAND_MESH_URL, n) for n in hand_mesh_files()]
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    session = requests.Session()
    session.mount("https://", _SystemTLSAdapter())
    downloaded = 0
    for base_url, name in files:
        dest = OUT_DIR / name
        if dest.is_file() and dest.stat().st_size > 0:
            continue
        r = session.get(base_url + name, timeout=30)
        r.raise_for_status()
        dest.write_bytes(r.content)
        downloaded += 1
        print(f"[{downloaded}/{len(files)}] {name} ({len(r.content)//1024} KB)")
    print(f"Done: {len(files)} STL meshes ready in {OUT_DIR}")


if __name__ == "__main__":
    main()
