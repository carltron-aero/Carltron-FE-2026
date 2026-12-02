"""Check the recorded controller profile and behaviours from a clean extraction."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
from tempfile import TemporaryDirectory

from check_b53_campaign import ROOT, package_files


CASES = (
    "competition_international_simulation.InternationalCases.test_two_obstacle_start_modes",
    "competition_international_simulation.InternationalCases.test_modified_sign_color_and_ambiguous_height",
    "competition_international_simulation.InternationalCases.test_open_layout_requires_three_fresh_distinct_sweeps_and_revokes_on_conflict",
    "competition_parking_simulation.ParkingSimulation.test_close_sign_retreat_checks_the_other_obstacles_and_its_actual_motion",
    "competition_parking_simulation.ParkingSimulation.test_stalled_sign_retreat_retries_only_the_remaining_displacement",
    "competition_parking_simulation.ParkingSimulation.test_recent_turn_suppresses_older_near_field_hit_but_a_fresh_confirmed_hit_brakes",
    "competition_parking_simulation.ParkingSimulation.test_motion_authority_expiry_stop_generation_and_parking_steer",
    "test_combined_competition.BayLaunchTests.test_wide_join_brake_releases_only_after_settling_and_fresh_clear_sweeps",
    "test_combined_competition.BayLaunchTests.test_unresolved_close_gate_retraces_then_can_recover_from_a_late_vote",
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--candidate", choices=("53", "55"), default="53")
    candidate = parser.parse_args().candidate
    package = json.loads((ROOT / "inventory.json").read_bytes())["packages"][candidate]
    package_files(ROOT, package)
    with TemporaryDirectory(prefix=".carltron-release-check-", dir=ROOT.parents[2]) as temporary:
        extracted = Path(temporary)
        with tarfile.open(ROOT / package["file"], "r:gz") as archive:
            archive.extractall(extracted, filter="data")
        manifest = json.loads((extracted / "combined-manifest.json").read_bytes())
        open_ledger = json.loads((ROOT.parent / "data/open-field-qualification.json").read_bytes())
        if (manifest["open_base"], manifest["open_base_sha256"]) != (
            open_ledger["final_open_release"], open_ledger["release_archive_sha256"]
        ):
            raise SystemExit("The archive's Open controller base differs from the Open field record")
        print("The package's Open controller base matches the archived six-placement field record.", flush=True)
        env = os.environ.copy()
        paths = [str(extracted / suffix) for suffix in
                 ("src/tests", "src/prod", "tools/measurement", "tools/localization", "tools/measurement/obstacle_bench",
                  "tools/depth_bench")]
        if env.get("PYTHONPATH"):
            paths.append(env["PYTHONPATH"])
        env["PYTHONPATH"] = os.pathsep.join(paths)
        python = [sys.executable, "-B"]
        command = python + [
            "tools/measurement/run_combined_competition.py", "--check", "--obstacle-fast-straights",
            "--obstacle-short-seat-rgb", "--obstacle-volume-clearance", "--obstacle-rolling-observation",
            "--obstacle-rolling-preview", "--obstacle-record-mib", "2048", "--qualification-speed-cap", "1.4",
        ]
        if candidate == "55":
            command.append("--obstacle-short-seat-resolution")
        report = subprocess.run(command, cwd=extracted, env=env, check=True, stdout=subprocess.PIPE, text=True)
        if json.loads(report.stdout) != package["pi_dry_check"]:
            raise SystemExit("The clean launch check differs from the field profile")
        print(f"Candidate {candidate} matches the recorded automatic mode, direction and physical-button profile.", flush=True)
        subprocess.run(python + ["-m", "unittest", "-v", *CASES], cwd=extracted, env=env, check=True)
        if candidate == "55":
            scripted_evidence = Path(__file__).with_name("check_candidate55_short_seat.py").resolve()
            subprocess.run(python + [str(scripted_evidence)], cwd=extracted, env=env, check=True)


if __name__ == "__main__":
    main()
