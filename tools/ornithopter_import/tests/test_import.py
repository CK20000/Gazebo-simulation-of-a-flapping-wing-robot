"""Tests of the import tool (plain unittest, numpy only):

    python -m unittest discover -s tools/ornithopter_import/tests -v

1. bird2 (ros2/models/bird2/model.sdf + models/bird2/meshes): roles, sides, partners, flight frame, planform
   spans, drive/control signs against the hand-made airframes/bird2/airframe.json.
2. A synthetic URDF ornithopter (box body, plate wings on roll hinges, split tail on pitch hinges, a fin on
   a yaw hinge, a crank on a continuous joint), straight and turned 90 deg about z: classification and
   flight-frame detection; the generated airframe is read by ornithopter_cli when it is built.
"""
from __future__ import annotations

import json
import math
import os
import subprocess
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]

from tools.ornithopter_import.__main__ import main as import_main, make_mapping  # noqa: E402
from tools.ornithopter_import.airframe_writer import build_airframe  # noqa: E402
from tools.ornithopter_import.model_io import load_model  # noqa: E402

CLI = ROOT / "build" / "core" / ("ornithopter_cli.exe" if os.name == "nt" else "ornithopter_cli")


def synthetic_urdf(path: Path, yaw: float = 0.0) -> None:
    c, s = math.cos(yaw), math.sin(yaw)

    def xyz(x, y, z):
        return f"{c * x - s * y:.6f} {s * x + c * y:.6f} {z:.6f}"

    rpy = f"0 0 {yaw:.6f}"

    def box_link(name, size, offset, mass):
        return (f'<link name="{name}"><inertial><origin xyz="{offset[0]} {offset[1]} {offset[2]}"/><mass value="{mass}"/>'
                f'<inertia ixx="1e-5" iyy="1e-5" izz="1e-5" ixy="0" ixz="0" iyz="0"/></inertial>'
                f'<visual><origin xyz="{offset[0]} {offset[1]} {offset[2]}"/><geometry><box size="{size[0]} {size[1]} {size[2]}"/></geometry></visual></link>')

    parts = [f'<robot name="testbird">',
             '<link name="base"><inertial><mass value="0.25"/><inertia ixx="1e-4" iyy="1e-3" izz="1e-3" ixy="0" ixz="0" iyz="0"/></inertial>'
             f'<visual><origin xyz="0 0 0" rpy="{rpy}"/><geometry><box size="0.30 0.05 0.06"/></geometry></visual></link>',
             box_link("wing_l", (0.15, 0.50, 0.003), (0.0, 0.25, 0.0), 0.02),
             box_link("wing_r", (0.15, 0.50, 0.003), (0.0, -0.25, 0.0), 0.02),
             box_link("tail_l", (0.12, 0.10, 0.002), (-0.06, 0.05, 0.0), 0.004),
             box_link("tail_r", (0.12, 0.10, 0.002), (-0.06, -0.05, 0.0), 0.004),
             box_link("rudder", (0.10, 0.002, 0.08), (-0.05, 0.0, 0.04), 0.003),
             '<link name="crank"><inertial><mass value="0.005"/><inertia ixx="1e-7" iyy="1e-7" izz="1e-7" ixy="0" ixz="0" iyz="0"/></inertial>'
             '<visual><geometry><cylinder radius="0.01" length="0.012"/></geometry></visual></link>']
    joints = [("wing_l_joint", "revolute", "wing_l", (0.0, 0.03, 0.03), "1 0 0"),
              ("wing_r_joint", "revolute", "wing_r", (0.0, -0.03, 0.03), "1 0 0"),
              ("tail_l_joint", "revolute", "tail_l", (-0.20, 0.0, 0.02), "0 1 0"),
              ("tail_r_joint", "revolute", "tail_r", (-0.20, 0.0, 0.02), "0 1 0"),
              ("rudder_joint", "revolute", "rudder", (-0.20, 0.0, 0.03), "0 0 1"),
              ("crank_joint", "continuous", "crank", (0.05, 0.0, 0.0), "0 1 0")]
    for name, jtype, child, (x, y, z), axis in joints:
        parts.append(f'<joint name="{name}" type="{jtype}"><parent link="base"/><child link="{child}"/>'
                     f'<origin xyz="{xyz(x, y, z)}" rpy="{rpy}"/><axis xyz="{axis}"/>'
                     f'<limit lower="-0.6" upper="0.6" effort="5" velocity="50"/></joint>')
    parts.append("</robot>")
    path.write_text("\n".join(parts))


def roles(mapping):
    return {i["link"]: (i["role"], i["side"], i["partner"]) for i in mapping["items"]}


class Bird2Import(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = load_model(str(ROOT / "ros2/models/bird2/model.sdf"), [str(ROOT / "models")])
        cls.mapping = make_mapping(cls.model, "bird2")
        cls.airframe, _ = build_airframe(cls.model, cls.mapping)
        cls.reference = json.loads((ROOT / "airframes/bird2/airframe.json").read_text())

    def test_roles(self):
        r = roles(self.mapping)
        self.assertEqual(r["link_4"], ("wing", "left", "link_6"))
        self.assertEqual(r["link_6"], ("wing", "right", "link_4"))
        self.assertEqual(r["link_8"], ("tail", "left", "link_10"))
        self.assertEqual(r["link_10"], ("tail", "right", "link_8"))

    def test_frame(self):
        self.assertGreater(np.dot(self.mapping["frame"]["forward"], [1, 0, 0]), 0.99)
        self.assertGreater(np.dot(self.mapping["frame"]["up"], [0, 0, 1]), 0.99)

    def test_mass_and_planforms(self):
        self.assertAlmostEqual(sum(l["mass"] for l in self.airframe["links"]),
                               sum(l["mass"] for l in self.reference["links"]), places=4)
        imported = {s["name"]: s for s in self.airframe["surfaces"]}
        for s in self.reference["surfaces"]:
            span = imported[s["name"]]["planform"]["span_length"]
            self.assertAlmostEqual(span, s["planform"]["span_length"], delta=0.03 * s["planform"]["span_length"], msg=s["name"])
            self.assertGreater(np.dot(imported[s["name"]]["planform"]["span_axis"], s["planform"]["span_axis"]), 0.99)

    def test_drive_and_control_signs(self):
        self.assertEqual([(j["joint"], j["up_sign"]) for j in self.airframe["drive"]["joints"]],
                         [(j["joint"], j["up_sign"]) for j in self.reference["drive"]["joints"]])
        mine = {c["joint"]: (c["up_sign"], c["mix"]["pitch"], c["mix"]["roll"]) for c in self.airframe["controls"]}
        for c in self.reference["controls"]:
            self.assertEqual(mine[c["joint"]], (c["up_sign"], c["mix"]["pitch"], c["mix"]["roll"]))


class SyntheticImport(unittest.TestCase):
    def run_case(self, yaw):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "testbird.urdf"
            synthetic_urdf(path, yaw)
            model = load_model(str(path))
            mapping = make_mapping(model, "testbird")
            r = roles(mapping)
            self.assertEqual(r["wing_l"][:2], ("wing", "left"))
            self.assertEqual(r["wing_r"][:2], ("wing", "right"))
            self.assertEqual(r["wing_l"][2], "wing_r")
            self.assertEqual(r["tail_l"][:2], ("tail", "left"))
            self.assertEqual(r["tail_r"][:2], ("tail", "right"))
            self.assertEqual(r["rudder"][0], "fin")
            self.assertEqual(r["crank"][0], "mechanism")
            forward = np.array(mapping["frame"]["forward"])
            self.assertGreater(np.dot(forward, [math.cos(yaw), math.sin(yaw), 0.0]), 0.98)
            out = Path(tmp) / "out"
            self.assertEqual(import_main([str(path), "--out", str(out)]), 0)
            airframe = json.loads((out / "airframe.json").read_text())
            self.assertEqual(len(airframe["drive"]["joints"]), 2)
            self.assertEqual({c["joint"] for c in airframe["controls"]}, {"tail_l_joint", "tail_r_joint", "rudder_joint"})
            self.assertTrue((out / "gazebo" / "testbird" / "model.sdf").exists())
            if CLI.exists():
                env = dict(os.environ)
                if os.name == "nt":
                    env["PATH"] = r"D:\MYSYS2\ucrt64\bin;" + env.get("PATH", "")
                result = subprocess.run([str(CLI), "info", "--airframe", str(out / "airframe.json")], capture_output=True,
                                        text=True, env=env)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_straight(self):
        self.run_case(0.0)

    def test_turned(self):
        self.run_case(math.pi / 2)


if __name__ == "__main__":
    unittest.main()
