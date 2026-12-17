# Task05 cup wall grip increase — V198, seed 702

## Changes

- The open cup wall collision meshes use USD static friction `1.8` and dynamic friction `1.5`. The base remains at the default material. The imported MuJoCo swept model confirms wall friction `[1.5, 0.005, 0.0001]`; the base and right rubber hand each report `[1.0, 0.005, 0.0001]`.
- `CupSupport` adds a 45 mm inward right-wrist reference offset, ramped over 0.75 s after lift begins and before the under-cup transfer. This is a motion-reference offset, not a calibrated force command.

## Physical evidence

The independent contact audit measured peak right-hand force on the cup wall at **20.18 N** in V198, compared with **5.42 N** in V197 before the early right-hand preload. The measured peak increased by about 3.7×. V198 lifted the cup to **90.7 mm** peak bottom clearance. The cup was not held stably for one second: its longest continuous qualifying lift interval was **0.3725 s**.

The requested one-hand-on-wall / one-hand-under-base grasp is **not yet verified**. The left hand produced **0 N** of upward underside force; there were **0** physics samples with simultaneous qualifying wall and underside support. The controller ended at 39.2 s with MPC `primal infeasible`, and it did not declare Task05 complete. This run is development evidence, not a task pass.

V199–V204 tried alternate transfer paths, faster left-arm tracking, torso lean, and a closer approach. None produced verified underside contact; the closer-approach variant also stopped before grasping. V205 tested a 20 cm higher table after offline IK suggested that this would bring the palm target into reach, but the online mission repeatedly switched between approach and grasp and made no hand contact (0 N right wall force). V206 at a 40 mm closer stand-off also made no hand contact. V207 combined the normal stand-off with earlier transfer and extra torso lean: wall force reached 35.61 N, but peak cup clearance fell to 64.2 mm, underside force stayed at 0 N, and the run stopped when localized double support was lost. These variants were reverted. The working tree keeps the V198 grip and material settings as the measured baseline while the under-cup reach issue remains open.

V208 tried a rear-edge under-cup route, but the MPC became infeasible after 0.49 s of qualifying lift. V209 moved the left hand behind the cup before lowering; peak clearance was 15.0 mm and underside support remained 0 N. V210 waited for a measured 75 mm cup clearance before lowering, but the right hand only lifted the cup 17.2 mm and the mission timed out at 42 s. These results show that the early transfer stage must remain outside the cup until the right hand has established sustained upward load and cup rise. The latest hand trajectory is retained as the current experiment; it has not passed physical support criteria.

## Reproduction and evidence

- Seeded Isaac Lab run: `results/runs/pick_v198_702/`
- Side view: `results/runs/pick_v198_702/body.mp4`
- Onboard view: `results/runs/pick_v198_702/ego.mp4`
- Synchronized two-view video: `results/runs/pick_v198_702/dual_view.mp4`
- Process frames: `results/figures/pick_v198_702/`
- Higher-table rejected comparison: `results/runs/pick_v205_702/dual_view.mp4` and `results/figures/pick_v205_702/`
- Recent transfer trials: `results/runs/pick_v208_702/dual_view.mp4`, `results/runs/pick_v209_702/dual_view.mp4`, `results/runs/pick_v210_702/dual_view.mp4`
- Independent checks: `cup_support.json`, `object_lift_v1.json`, `summary.json`, and `physics_audit/contacts.jsonl` in the run directory
- Targeted software tests: 21 passed.
