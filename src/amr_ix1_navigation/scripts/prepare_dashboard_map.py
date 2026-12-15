#!/usr/bin/env python3
import argparse
import json
import os
import shutil
import sys
import yaml
from PIL import Image


def main():
    parser = argparse.ArgumentParser(description="Prepare active map PNG & JSON for Node-RED dashboard")
    parser.add_argument("--map-yaml", required=True, help="Path to map .yaml file")
    parser.add_argument("--assets-dir", required=True, help="Path to dashboard/node-red/assets")
    parser.add_argument("--public-dir", required=True, help="Path to Node-RED public static directory")
    args = parser.parse_args()

    map_yaml_path = os.path.abspath(os.path.expanduser(args.map_yaml))
    if not os.path.isfile(map_yaml_path):
        print(f"[prepare_dashboard_map] Map YAML not found ({map_yaml_path}), skipping.", file=sys.stderr)
        return 0

    with open(map_yaml_path, "r", encoding="utf-8") as f:
        meta = yaml.safe_load(f) or {}

    img_rel = meta.get("image", "")
    img_path = img_rel if os.path.isabs(img_rel) else os.path.join(os.path.dirname(map_yaml_path), img_rel)
    if not os.path.isfile(img_path):
        print(f"[prepare_dashboard_map] Map image not found ({img_path}), skipping.", file=sys.stderr)
        return 0

    assets_dir = os.path.abspath(os.path.expanduser(args.assets_dir))
    public_dir = os.path.abspath(os.path.expanduser(args.public_dir))
    os.makedirs(assets_dir, exist_ok=True)
    os.makedirs(public_dir, exist_ok=True)

    active_png_name = "active_map.png"
    assets_png = os.path.join(assets_dir, active_png_name)
    assets_json = os.path.join(assets_dir, "active_map.json")
    public_png = os.path.join(public_dir, active_png_name)
    public_json = os.path.join(public_dir, "active_map.json")

    with Image.open(img_path) as im:
        rgba = im.convert("RGBA")
        rgba.save(assets_png, "PNG")
        w_px, h_px = rgba.size

    origin = [float(v) for v in meta.get("origin", [0.0, 0.0, 0.0])]
    resolution = float(meta.get("resolution", 0.05))

    payload = {
        "image": active_png_name,
        "resolution": resolution,
        "origin": origin,
        "width_px": w_px,
        "height_px": h_px,
        "source_yaml": map_yaml_path,
    }

    with open(assets_json, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)

    shutil.copyfile(assets_png, public_png)
    shutil.copyfile(assets_json, public_json)

    print(f"[prepare_dashboard_map] Ready: {active_png_name} ({w_px}x{h_px}, res={resolution}, origin={origin})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
