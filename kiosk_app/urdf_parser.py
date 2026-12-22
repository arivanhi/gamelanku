"""Parse gamelanku.urdf into lightweight JSON metadata for the offline Three.js viewer."""

from __future__ import annotations

import os
import xml.etree.ElementTree as ET
from typing import Any


def _parse_vec3(text: str | None) -> list[float]:
    if not text:
        return [0.0, 0.0, 0.0]
    parts = [float(x) for x in text.strip().split()]
    return (parts + [0.0, 0.0, 0.0])[:3]


def parse_urdf_metadata(urdf_path: str) -> dict[str, Any]:
    tree = ET.parse(urdf_path)
    root = tree.getroot()

    links: list[dict[str, Any]] = []
    for lk in root.findall("link"):
        name = lk.get("name", "")
        entry: dict[str, Any] = {"name": name, "stl_file": None, "stl_scale": 0.001}
        vis = lk.find("visual")
        if vis is not None:
            orig = vis.find("origin")
            if orig is not None:
                entry["visual_xyz"] = _parse_vec3(orig.get("xyz"))
                entry["visual_rpy"] = _parse_vec3(orig.get("rpy"))
            mesh = vis.find("geometry/mesh")
            if mesh is not None:
                fname = mesh.get("filename", "")
                base = os.path.basename(fname)
                if base.lower().endswith(".dae"):
                    base = base[:-4] + ".stl"
                entry["stl_file"] = base
                entry["stl_scale"] = 0.001
        links.append(entry)

    urdf_joints: list[dict[str, Any]] = []
    for j in root.findall("joint"):
        jname = j.get("name", "")
        jtype = j.get("type", "fixed")
        parent_el = j.find("parent")
        child_el = j.find("child")
        orig_el = j.find("origin")
        axis_el = j.find("axis")
        limit_el = j.find("limit")

        jentry: dict[str, Any] = {
            "name": jname,
            "type": jtype,
            "parent": parent_el.get("link", "") if parent_el is not None else "",
            "child": child_el.get("link", "") if child_el is not None else "",
            "xyz": _parse_vec3(orig_el.get("xyz") if orig_el is not None else None),
            "rpy": _parse_vec3(orig_el.get("rpy") if orig_el is not None else None),
        }
        if axis_el is not None:
            jentry["axis"] = _parse_vec3(axis_el.get("xyz"))
        if limit_el is not None:
            jentry["lower"] = float(limit_el.get("lower", "-1.57"))
            jentry["upper"] = float(limit_el.get("upper", "1.57"))
        urdf_joints.append(jentry)

    return {
        "robot_name": root.get("name", "gamelanku_dual_arm"),
        "links": links,
        "urdf_joints": urdf_joints,
    }
