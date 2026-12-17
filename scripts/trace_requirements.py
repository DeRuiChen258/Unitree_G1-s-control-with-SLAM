"""Map every non-code source paragraph/list/table row to explicit partial evidence."""
import hashlib
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT.parent / "System/Prompt/Unitree_G1_Visual_MPC_WBC_CUDA_Codex.md"
LINKS = {
    0: ("PARTIAL", ["ARCHITECTURE.md", "TASK.md"], [], ["results/reports/acceptance_report.md"]),
    1: ("PARTIAL", ["scripts/audit_environment.py"], ["dependency_checksum_verification"], ["results/audit/environment_full_inventory.json", "docs/source_audit.md"]),
    2: ("PARTIAL", ["scripts/env.sh", "scripts/smoke_isaaclab.py"], ["physics_smoke", "camera_smoke"], ["results/audit/environment.json", "logs/camera_smoke.log", "results/audit/camera_smoke.json"]),
    3: ("PARTIAL", ["CMakeLists.txt", "include/visual/abi.h", "src/perception.cpp", "cuda/perception.cu", "bindings/module.cpp"], ["native_contracts", "tests/test_pipeline.py"], ["logs/ctest_final.log", "logs/cuda_memcheck_voxel.log", "results/profiling/perception_initial.json"]),
    4: ("PARTIAL", ["scripts/smoke_isaaclab.py", "python/visual_runtime/observations.py"], ["tests/test_observations.py"], ["results/videos/smoke/g1_rgbd_imu.json", "results/audit/privilege.json"]),
    5: ("PARTIAL", ["src/vo.cpp", "scripts/replay_rgbd.py"], ["tests/test_pipeline.py"], ["results/trajectories/tum_vo_initial/summary.json"]),
    6: ("PARTIAL", ["src/perception.cpp", "cuda/perception.cu"], ["tests/test_pipeline.py"], ["logs/test_pipeline_voxel.log"]),
    7: ("NOT_TESTED", [], [], ["docs/source_audit.md"]),
    8: ("NOT_TESTED", [], [], ["docs/source_audit.md"]),
    9: ("NOT_TESTED", [], [], ["docs/source_audit.md"]),
    10: ("NOT_TESTED", [], [], ["docs/source_audit.md"]),
    11: ("PARTIAL", ["scripts/audit_assets.py"], ["offline_usd_inventory"], ["results/audit/g1_asset_instances.json", "results/reports/physics_audit.md"]),
    12: ("PARTIAL", ["runtime/command_gate.c"], ["native_contracts"], ["logs/ctest_final.log"]),
    13: ("NOT_TESTED", [], [], ["results/reports/acceptance_report.md"]),
    14: ("PARTIAL", ["tests", "configs/acceptance.yaml"], ["native_contracts", "tests/test_pipeline.py", "tests/test_observations.py"], ["results/reports/acceptance_report.md"]),
    15: ("PARTIAL", ["benchmarks/perception.py"], ["numerical_benchmark"], ["results/profiling/perception_initial.json"]),
    16: ("PARTIAL", ["ARCHITECTURE.md"], [], ["TASK.md"]),
    17: ("PARTIAL", ["scripts/audit_videos.py"], ["ffprobe_and_full_decode"], ["results/videos/video_manifest.json"]),
    18: ("PARTIAL", ["TASK.md"], [], ["results/reports/acceptance_report.md"]),
    19: ("PARTIAL", ["README.md", "scripts/build.sh"], [], ["results/reports/acceptance_report.md"]),
    20: ("PARTIAL", ["docs/acceptance_status.md"], [], ["results/reports/acceptance_report.md"]),
    21: ("PARTIAL", ["TASK.md"], [], ["results/reports/acceptance_report.md"]),
}


def main():
    lines = SOURCE.read_text().splitlines()
    entries = [];section = "";number = 0;code = False
    for line_no, line in enumerate(lines, 1):
        if line.startswith(chr(96) * 3):
            code = not code
            continue
        if code or not line.strip():
            continue
        if line.startswith("#"):
            section = line.lstrip("# ")
            match = re.match(r"(\d+)\.", section)
            if match:
                number = int(match.group(1))
            if section.startswith("附录"):
                break
            continue
        if line.startswith("|") and set(line.replace("|", "").strip()) <= set("-: "):
            continue
        status, implementation, tests, evidence = LINKS.get(number, LINKS[0])
        entries.append({"id": f"REQ-{len(entries)+1:03d}", "source_line": line_no, "section": section,
                        "requirement": line, "status": status, "implementation": implementation,
                        "tests": tests, "evidence": evidence,
                        "scope": "Section-level partial evidence; does not imply this full requirement passed",
                        "remaining": "Apply original requirement literally; unresolved full-system gates remain in TASK.md and acceptance_status.md"})
    data = {"source": str(SOURCE), "source_sha256": hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
            "coverage": "Every non-code, non-heading, non-empty line before appendix. Code is illustrative, not claimed executable.",
            "requirements": entries}
    (ROOT / "requirements_traceability.json").write_text(json.dumps(data, ensure_ascii=False, indent=2))
    text = "# 需求追踪矩阵\n\n来源：" + str(SOURCE) + "\n\nSHA-256：" + data["source_sha256"] + "\n\n"
    text += "逐行覆盖正文段落、清单和表格。状态按所在章节的实际实现保守记录；PARTIAL只表示存在部分证据，不能据此认定该条完整通过。代码块为任务书示意，不冒充已实现命令。精确最终审查见docs/acceptance_status.md。\n\n"
    text += "| ID / 原文行 | 要求 | 状态 | 实现 / 测试 | 证据 |\n|---|---|---|---|---|\n"
    for e in entries:
        escape = lambda s: s.replace("|", "\\|").replace("\n", " ")
        text += f'| {e["id"]} / L{e["source_line"]} | {escape(e["requirement"])} | {e["status"]} | {escape("; ".join(e["implementation"] + e["tests"]))} | {escape("; ".join(e["evidence"]))} |\n'
    (ROOT / "requirements_traceability.md").write_text(text)
    print(f"{len(entries)} source lines mapped; source sha256={data['source_sha256']}")


if __name__ == "__main__":
    main()
