"""Static consistency checks for unified dual-map ROS 2 C++ nodes, presets, and CLI."""

from __future__ import annotations

import json
import pathlib
import re
import subprocess
import unittest

try:
    import yaml  # type: ignore
except ModuleNotFoundError:  # pragma: no cover
    yaml = None  # type: ignore


def _load_yaml(path: pathlib.Path) -> dict:
    if yaml is not None:
        return yaml.safe_load(path.read_text(encoding="utf-8"))
    raw = subprocess.check_output(
        ["ruby", "-ryaml", "-rjson", "-e", "puts JSON.generate(YAML.load_file(ARGV[0]))", str(path)],
        text=True,
    )
    return json.loads(raw)


REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
PKG_DIR = REPO_ROOT / "src" / "line_follow_ws" / "src" / "line_follower"
PRESETS_DIR = PKG_DIR / "config" / "parameter_presets"


def _strip_cpp_comments_and_strings(src: str) -> str:
    """Remove C/C++ comments and quoted literals before brace balance inspection."""
    pattern = re.compile(
        r'//.*?$|/\*.*?\*/|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'',
        re.DOTALL | re.MULTILINE,
    )
    return pattern.sub(" ", src)


def _infer_declared_cpp_types(cpp_text: str) -> dict[str, str]:
    """Parse ROS 2 `declare_parameter` calls (both template and untyped overloads)."""
    declared: dict[str, str] = {}

    typed_pat = re.compile(
        r'declare_parameter<\s*([^()]+?)\s*>\(\s*"([^"]+)"\s*,'
    )
    for ctype, name in typed_pat.findall(cpp_text):
        if "vector" in ctype:
            declared[name] = "list"
        elif "bool" in ctype:
            declared[name] = "bool"
        elif "int" in ctype:
            declared[name] = "int"
        elif "double" in ctype or "float" in ctype:
            declared[name] = "double"
        else:
            declared[name] = "string"

    untyped_pat = re.compile(
        r'declare_parameter\(\s*"([^"]+)"\s*,\s*([^)]+?)\s*\)\s*;'
    )
    for name, default_expr in untyped_pat.findall(cpp_text):
        expr = default_expr.strip()
        if expr in {"true", "false"}:
            declared[name] = "bool"
        elif expr.startswith('"'):
            declared[name] = "string"
        elif re.fullmatch(r"-?\d+", expr):
            declared[name] = "int"
        elif re.fullmatch(r"-?\d+(?:\.\d+)?", expr):
            declared[name] = "double"
        else:
            declared[name] = "double"
    return declared


def _is_yaml_value_compatible(val: object, cpp_type: str) -> bool:
    if cpp_type == "bool":
        return isinstance(val, bool)
    if cpp_type == "int":
        return isinstance(val, int) and not isinstance(val, bool)
    if cpp_type == "double":
        return isinstance(val, (int, float)) and not isinstance(val, bool)
    if cpp_type == "string":
        return isinstance(val, str)
    if cpp_type == "list":
        return isinstance(val, list)
    return False


class UnifiedNodeConsistencyTests(unittest.TestCase):
    def test_cpp_files_have_balanced_delimiters(self) -> None:
        files = [
            PKG_DIR / "include" / "line_follower" / "line_follower_node.hpp",
            PKG_DIR / "include" / "line_follower" / "fork_semifinal_line_follower_node.hpp",
            PKG_DIR / "include" / "line_follower" / "fork_map_memory.hpp",
            PKG_DIR / "include" / "line_follower" / "track_map_memory.hpp",
            PKG_DIR / "include" / "line_follower" / "ring_map_memory.hpp",
            PKG_DIR / "include" / "line_follower" / "finish_stop_controller.hpp",
            PKG_DIR / "include" / "line_follower" / "line_lost_recovery.hpp",
            PKG_DIR / "include" / "line_follower" / "dynamic_speed_planner.hpp",
            PKG_DIR / "include" / "line_follower" / "ground_cone_avoidance.hpp",
            PKG_DIR / "include" / "line_follower" / "ground_corridor_tracker.hpp",
            PKG_DIR / "include" / "line_follower" / "ground_cone_trajectory_planner.hpp",
            PKG_DIR / "include" / "line_follower" / "passable_gap_guidance.hpp",
            PKG_DIR / "include" / "line_follower" / "red_lat_accel_limiter.hpp",
            PKG_DIR / "include" / "line_follower" / "ring_digit_pass.hpp",
            PKG_DIR / "include" / "line_follower" / "track_digit_decision.hpp",
            PKG_DIR / "src" / "line_follower_node.cpp",
            PKG_DIR / "src" / "fork_semifinal_line_follower_node.cpp",
            PKG_DIR / "src" / "detection_turn_controller.cpp",
            PKG_DIR / "src" / "fork_semifinal_detection_turn_controller.cpp",
            PKG_DIR / "src" / "cmd_mux_node.cpp",
            PKG_DIR / "src" / "fork_semifinal_cmd_mux_node.cpp",
        ]
        pairs = {"(": ")", "{": "}", "[": "]"}
        closing = {v: k for k, v in pairs.items()}
        for path in files:
            stripped = _strip_cpp_comments_and_strings(path.read_text(encoding="utf-8"))
            stack: list[str] = []
            for ch in stripped:
                if ch in pairs:
                    stack.append(ch)
                elif ch in closing:
                    self.assertTrue(stack, f"{path.name}: unmatched closing '{ch}'")
                    self.assertEqual(stack.pop(), closing[ch], f"{path.name}: mismatched '{ch}'")
            self.assertEqual(stack, [], f"{path.name}: unclosed delimiters {stack}")

    def test_cmake_and_launch_wiring(self) -> None:
        cmake = (PKG_DIR / "CMakeLists.txt").read_text(encoding="utf-8")
        for target in ("detection_turn_controller", "fork_semifinal_detection_turn_controller"):
            m = re.search(
                rf"ament_target_dependencies\(\s*{target}(.*?)\)",
                cmake,
                re.DOTALL,
            )
            self.assertIsNotNone(m, f"Missing ament_target_dependencies for {target}")
            self.assertIn("std_msgs", m.group(1))

        for bin_name in (
            "fork_semifinal_line_follower_node",
            "fork_semifinal_detection_turn_controller",
            "fork_semifinal_cmd_mux_node",
        ):
            self.assertIn(bin_name, cmake)

        launch_txt = (
            PKG_DIR / "launch" / "line_follower_with_detection.launch.py"
        ).read_text(encoding="utf-8")
        self.assertIn("avoid_cmd_topic", launch_txt)
        self.assertIn("avoid_topic", launch_txt)

        fork_det_launch = (
            PKG_DIR / "launch" / "line_follower_fork_semifinal_with_detection.launch.py"
        ).read_text(encoding="utf-8")
        self.assertIn("fork_semifinal_line_follower_node", fork_det_launch)
        self.assertIn("fork_semifinal_detection_turn_controller", fork_det_launch)
        self.assertIn("fork_semifinal_cmd_mux_node", fork_det_launch)
        self.assertNotIn("avoid_cmd_topic", fork_det_launch)

        fork_launch = (
            PKG_DIR / "launch" / "line_follower_fork_semifinal.launch.py"
        ).read_text(encoding="utf-8")
        self.assertIn("fork_semifinal_line_follower_node", fork_launch)

    def test_line_follower_get_parameter_all_declared(self) -> None:
        for fname in ("line_follower_node.cpp", "fork_semifinal_line_follower_node.cpp"):
            lf_cpp = (PKG_DIR / "src" / fname).read_text(encoding="utf-8")
            declared = _infer_declared_cpp_types(lf_cpp)
            used = set(re.findall(r'this->get_parameter\(\s*"([^"]+)"\s*\)', lf_cpp))
            missing = sorted(used - set(declared))
            self.assertEqual(missing, [], f"{fname}: Undeclared get_parameter keys: {missing}")

        # Ensure regressive 5a6e8bb logic is permanently absent
        ring_cpp = (PKG_DIR / "src" / "line_follower_node.cpp").read_text(encoding="utf-8")
        self.assertNotIn("hold_clipped_cone", ring_cpp)
        self.assertNotIn("edge_clipped", ring_cpp)

    def test_all_active_presets_match_declared_node_parameters(self) -> None:
        ring_node_declared = {
            "line_follower_node": _infer_declared_cpp_types(
                (PKG_DIR / "src" / "line_follower_node.cpp").read_text(encoding="utf-8")
            ),
            "detection_turn_controller": _infer_declared_cpp_types(
                (PKG_DIR / "src" / "detection_turn_controller.cpp").read_text(encoding="utf-8")
            ),
            "cmd_mux_node": _infer_declared_cpp_types(
                (PKG_DIR / "src" / "cmd_mux_node.cpp").read_text(encoding="utf-8")
            ),
        }
        fork_node_declared = {
            "line_follower_node": _infer_declared_cpp_types(
                (PKG_DIR / "src" / "fork_semifinal_line_follower_node.cpp").read_text(encoding="utf-8")
            ),
            "detection_turn_controller": _infer_declared_cpp_types(
                (PKG_DIR / "src" / "fork_semifinal_detection_turn_controller.cpp").read_text(encoding="utf-8")
            ),
            "cmd_mux_node": _infer_declared_cpp_types(
                (PKG_DIR / "src" / "fork_semifinal_cmd_mux_node.cpp").read_text(encoding="utf-8")
            ),
        }

        ring_yamls = sorted(PRESETS_DIR.rglob("YOLO_RING_*.yaml"))
        self.assertGreaterEqual(len(ring_yamls), 11)
        fork_yamls = sorted(
            [p for p in PRESETS_DIR.rglob("YOLO_FORK_*.yaml")]
            + [p for p in PRESETS_DIR.glob("RB_S*.yaml")]
            + [p for p in PRESETS_DIR.glob("S_060*.yaml")]
        )
        self.assertGreaterEqual(len(fork_yamls), 6)

        for ypath in ring_yamls:
            with self.subTest(preset=str(ypath.relative_to(PRESETS_DIR))):
                data = _load_yaml(ypath)
                self.assertIn("line_follower_node", data)
                self.assertIn("detection_turn_controller", data)
                self.assertIn("cmd_mux_node", data)

                for node_name, decl_map in ring_node_declared.items():
                    params = data[node_name]["ros__parameters"]
                    for key, val in params.items():
                        self.assertIn(
                            key,
                            decl_map,
                            f"{ypath.name}: {node_name}.{key} is not declared in C++",
                        )
                        self.assertTrue(
                            _is_yaml_value_compatible(val, decl_map[key]),
                            f"{ypath.name}: {node_name}.{key}={val!r} incompatible with C++ {decl_map[key]}",
                        )

                lf = data["line_follower_node"]["ros__parameters"]
                self.assertFalse(lf.get("enable_tjunction_merge", False))
                self.assertFalse(lf.get("enable_passable_gap_red_avoid", False))

        for ypath in fork_yamls:
            with self.subTest(preset=str(ypath.relative_to(PRESETS_DIR))):
                data = _load_yaml(ypath)
                self.assertIn("line_follower_node", data)
                self.assertIn("detection_turn_controller", data)
                self.assertIn("cmd_mux_node", data)

                lf = data["line_follower_node"]["ros__parameters"]
                dtc = data["detection_turn_controller"]["ros__parameters"]
                is_unified_fork = (
                    "enable_tjunction_merge" in lf or "avoid_cmd_topic" in lf
                )
                target_declared = ring_node_declared if is_unified_fork else fork_node_declared
                target_label = "unified C++" if is_unified_fork else "fork_semifinal C++"

                for node_name, decl_map in target_declared.items():
                    params = data[node_name]["ros__parameters"]
                    for key, val in params.items():
                        self.assertIn(
                            key,
                            decl_map,
                            f"{ypath.name}: {node_name}.{key} is not declared in {target_label}",
                        )
                        self.assertTrue(
                            _is_yaml_value_compatible(val, decl_map[key]),
                            f"{ypath.name}: {node_name}.{key}={val!r} incompatible with C++ {decl_map[key]}",
                        )

                if not is_unified_fork:
                    for removed in (
                        "enable_tjunction_merge",
                        "enable_red_zone_cluster",
                        "enable_passable_gap_red_avoid",
                    ):
                        self.assertNotIn(removed, lf)
                    self.assertNotIn("dual_track_hold_time", dtc)

    def test_canonical_ring_and_fork_base_invariants(self) -> None:
        ring_base = _load_yaml(PRESETS_DIR / "YOLO_RING_BASE.yaml")
        lf_ring = ring_base["line_follower_node"]["ros__parameters"]
        self.assertAlmostEqual(lf_ring["target_speed"], 0.52)
        self.assertAlmostEqual(lf_ring["roi_top_ratio"], 0.58)
        self.assertAlmostEqual(lf_ring["red_roi_top_ratio"], 0.45)
        self.assertAlmostEqual(lf_ring["red_avoid_max_yaw_rate"], 1.25)
        self.assertTrue(lf_ring["enable_reverse_brake"])
        self.assertFalse(lf_ring["enable_tjunction_merge"])
        self.assertFalse(lf_ring["enable_passable_gap_red_avoid"])

        fork_base = _load_yaml(PRESETS_DIR / "YOLO_FORK_BASE.yaml")
        lf_fork = fork_base["line_follower_node"]["ros__parameters"]
        dtc_fork = fork_base["detection_turn_controller"]["ros__parameters"]
        self.assertAlmostEqual(lf_fork["target_speed"], 0.70)
        self.assertAlmostEqual(lf_fork["roi_top_ratio"], 0.62)
        self.assertAlmostEqual(lf_fork["kp"], 2.45)
        self.assertTrue(lf_fork["enable_curve_preview_steering"])
        self.assertTrue(lf_fork["enable_soft_red_avoidance"])
        self.assertTrue(lf_fork["enable_reverse_brake"])
        self.assertEqual(lf_fork["yellow_permanent_count"], 4)
        self.assertEqual(dtc_fork["frame_window"], 2)

    def test_launcher_lists_canonical_bases_first_and_discovers_models(self) -> None:
        ring_out = subprocess.check_output(
            ["bash", "src/scripts/start_line_following.sh", "--list-presets", "ring"],
            cwd=REPO_ROOT,
            text=True,
        )
        fork_out = subprocess.check_output(
            ["bash", "src/scripts/start_line_following.sh", "--list-presets", "fork"],
            cwd=REPO_ROOT,
            text=True,
        )
        models_out = subprocess.check_output(
            ["bash", "src/scripts/start_line_following.sh", "--list-models"],
            cwd=REPO_ROOT,
            text=True,
        )
        self.assertRegex(ring_out, r"1\)\s+\[默认推荐基线\]\s+YOLO_RING_BASE\.yaml")
        self.assertRegex(fork_out, r"1\)\s+\[默认推荐基线\]\s+YOLO_FORK_BASE\.yaml")
        self.assertIn("YOLO_RING_S060_HOLD060_DIGIT_PASS_CONE_K20_PRE038_Y020.yaml", ring_out)
        self.assertIn("YOLO_FORK_EXP_RINGSTYLE_S045.yaml", fork_out)
        self.assertIn("RB_S078_083_R040_P050_Y005_CURVE_PREVIEW_F050_RC026_NOCUT.yaml", fork_out)
        self.assertIn("RB_S070_070_R040_P050_Y005_CURVE_PREVIEW_F050_RC026.yaml", fork_out)
        self.assertIn("best_modified_yolov8.bin", models_out)
        self.assertIn("best_modified_yolov8_v3.bin", models_out)
        self.assertIn("best_modified_yolov8s_v5.bin", models_out)
        self.assertIn("best_modified_yolov8s_v7_frombase.bin", models_out)


if __name__ == "__main__":
    unittest.main()
