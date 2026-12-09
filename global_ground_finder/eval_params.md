# Ground Finder / Global Ground Finder — Validation Test Matrix

This checklist covers every validation-method combination to be run per dataset, for both
the **ground finder** (`gf_*` params) and the **global ground finder** (unprefixed params).

## Naming scheme
`{dataset}_[adaptive_radius_]enable_scoring_and_angle[_eigen][_hull][_z_mean]_validation`

- `angle` is always present (angle validation is always active).
- `eigen`, `hull`, `z_mean` are appended, in that fixed order, only if that validation is turned on.
- `adaptive_radius` is inserted only for global-ground-finder runs with `use_adaptive_extraction_radius:=true`.
- The `file:=` / `gf_file:=` value becomes the results CSV name; `timing_csv_file:=` (prefixed `timings_`) becomes the timing CSV name.

## Adaptive radius logic
- **Adaptive radius OFF:** both ground finder (`gf_*`) and global ground finder are logged (same file name used for `gf_file` and `file`) — 8 runs/dataset.
- **Adaptive radius ON:** only the global ground finder is logged (`use_adaptive_extraction_radius` doesn't exist for the plain ground finder), so no `gf_*` logging params are set — 8 runs/dataset.
- → **16 runs per dataset, 64 runs total.**

## Notes / assumptions made while generating this file
- Launch file for Huegel: your templates used `offline_global_hueel.launch` in two places but `offline_global_huegel.launch` in the adaptive-radius example. I used **`offline_global_huegel.launch`** (correct spelling) below — please correct if the actual file is the typo'd version.
- Both ramp datasets share `offline_global_rampe.launch`, distinguished via `gf_file`/`file`.
- Validation-flag order inside each command is normalized to `z_mean → hull → eigen` (as in your most complete template); this is order-independent for `roslaunch` and doesn't affect the resulting filenames.
- `gf_quiet:=true` / `gf_enable_scoring:=true` are kept even in adaptive-radius-only runs, matching your own examples, even though nothing is logged for the plain ground finder in that case.


---

## Huegel

static, angle only

```bash
roslaunch tim_global.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=onboard_huegel_angle_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=onboard_huegel_angle_validation \
    quiet:=true \
    enable_scoring:=true \
    file:=onboard_huegel_angle_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=onboard_huegel_angle_validation
```

static, all

```bash
roslaunch tim_global.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=onboard_huegel_all_validations \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=onboard_huegel_all_validations \
    gf_enable_z_mean_validation:=true \
    gf_enable_convex_hull_validation:=true \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=onboard_huegel_all_validations \
    timing_csv_enabled:=true \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true \
    timing_csv_file:=onboard_huegel_all_validations
```

adaptive, angle

```bash
roslaunch tim_global.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=onboard_huegel_adaptive_radius_angle_validation \
    timing_csv_enabled:=true \
    use_adaptive_extraction_radius:=true \
    timing_csv_file:=onboard_huegel_adaptive_radius_angle_validation
```

adaptive, all

```bash
roslaunch tim_global.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=onboard_huegel_adaptive_radius_all_validations \
    timing_csv_enabled:=true \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true \

    timing_csv_file:=onboard_huegel_adaptive_radius_all_validations
```


### Adaptive Radius OFF — GF + GGF logged

- [X] **Angle only** — `huegel_2_enable_scoring_and_angle_validation`

```bash
roslaunch offline_global_huegel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=huegel_2_enable_scoring_and_angle_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_huegel_2_enable_scoring_and_angle_validation \
    quiet:=true \
    enable_scoring:=true \
    file:=huegel_2_enable_scoring_and_angle_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_huegel_2_enable_scoring_and_angle_validation
```

- [X] **Angle + Eigen** — `huegel_2_enable_scoring_and_angle_eigen_validation`

```bash
roslaunch offline_global_huegel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=huegel_2_enable_scoring_and_angle_eigen_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_huegel_2_enable_scoring_and_angle_eigen_validation \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=huegel_2_enable_scoring_and_angle_eigen_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_huegel_2_enable_scoring_and_angle_eigen_validation \
    enable_eigenvalue_validation:=true
```

- [X] **Angle + Hull** — `huegel_2_enable_scoring_and_angle_hull_validation`

```bash
roslaunch offline_global_huegel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=huegel_2_enable_scoring_and_angle_hull_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_huegel_2_enable_scoring_and_angle_hull_validation \
    gf_enable_convex_hull_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=huegel_2_enable_scoring_and_angle_hull_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_huegel_2_enable_scoring_and_angle_hull_validation \
    enable_convex_hull_validation:=true
```

- [X] **Angle + Z-Mean** — `huegel_2_enable_scoring_and_angle_z_mean_validation`

```bash
roslaunch offline_global_huegel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=huegel_2_enable_scoring_and_angle_z_mean_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_huegel_2_enable_scoring_and_angle_z_mean_validation \
    gf_enable_z_mean_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=huegel_2_enable_scoring_and_angle_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_huegel_2_enable_scoring_and_angle_z_mean_validation \
    enable_z_mean_validation:=true
```

- [X] **Angle + Eigen + Hull** — `huegel_2_enable_scoring_and_angle_eigen_hull_validation`

```bash
roslaunch offline_global_huegel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=huegel_2_enable_scoring_and_angle_eigen_hull_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_huegel_2_enable_scoring_and_angle_eigen_hull_validation \
    gf_enable_convex_hull_validation:=true \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=huegel_2_enable_scoring_and_angle_eigen_hull_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_huegel_2_enable_scoring_and_angle_eigen_hull_validation \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true
```

- [X] **Angle + Eigen + Z-Mean** — `huegel_2_enable_scoring_and_angle_eigen_z_mean_validation`

```bash
roslaunch offline_global_huegel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=huegel_2_enable_scoring_and_angle_eigen_z_mean_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_huegel_2_enable_scoring_and_angle_eigen_z_mean_validation \
    gf_enable_z_mean_validation:=true \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=huegel_2_enable_scoring_and_angle_eigen_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_huegel_2_enable_scoring_and_angle_eigen_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_eigenvalue_validation:=true
```

- [X] **Angle + Hull + Z-Mean** — `huegel_2_enable_scoring_and_angle_hull_z_mean_validation`

```bash
roslaunch offline_global_huegel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=huegel_2_enable_scoring_and_angle_hull_z_mean_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_huegel_2_enable_scoring_and_angle_hull_z_mean_validation \
    gf_enable_z_mean_validation:=true \
    gf_enable_convex_hull_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=huegel_2_enable_scoring_and_angle_hull_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_huegel_2_enable_scoring_and_angle_hull_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true
```

- [X] **Angle + Eigen + Hull + Z-Mean (all)** — `huegel_2_enable_scoring_and_angle_eigen_hull_z_mean_validation`

```bash
roslaunch offline_global_huegel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=huegel_2_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_huegel_2_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    gf_enable_z_mean_validation:=true \
    gf_enable_convex_hull_validation:=true \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=huegel_2_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_huegel_2_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true
```


### Adaptive Radius ON — GGF only logged

- [X] **Angle only** — `huegel_2_adaptive_radius_enable_scoring_and_angle_validation`

```bash
roslaunch offline_global_huegel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=huegel_2_adaptive_radius_enable_scoring_and_angle_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_huegel_2_adaptive_radius_enable_scoring_and_angle_validation \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Eigen** — `huegel_2_adaptive_radius_enable_scoring_and_angle_eigen_validation`

```bash
roslaunch offline_global_huegel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=huegel_2_adaptive_radius_enable_scoring_and_angle_eigen_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_huegel_2_adaptive_radius_enable_scoring_and_angle_eigen_validation \
    enable_eigenvalue_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Hull** — `huegel_2_adaptive_radius_enable_scoring_and_angle_hull_validation`

```bash
roslaunch offline_global_huegel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=huegel_2_adaptive_radius_enable_scoring_and_angle_hull_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_huegel_2_adaptive_radius_enable_scoring_and_angle_hull_validation \
    enable_convex_hull_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Z-Mean** — `huegel_2_adaptive_radius_enable_scoring_and_angle_z_mean_validation`

```bash
roslaunch offline_global_huegel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=huegel_2_adaptive_radius_enable_scoring_and_angle_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_huegel_2_adaptive_radius_enable_scoring_and_angle_z_mean_validation \
    enable_z_mean_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Eigen + Hull** — `huegel_2_adaptive_radius_enable_scoring_and_angle_eigen_hull_validation`

```bash
roslaunch offline_global_huegel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=huegel_2_adaptive_radius_enable_scoring_and_angle_eigen_hull_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_huegel_2_adaptive_radius_enable_scoring_and_angle_eigen_hull_validation \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Eigen + Z-Mean** — `huegel_2_adaptive_radius_enable_scoring_and_angle_eigen_z_mean_validation`

```bash
roslaunch offline_global_huegel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=huegel_2_adaptive_radius_enable_scoring_and_angle_eigen_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_huegel_2_adaptive_radius_enable_scoring_and_angle_eigen_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_eigenvalue_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Hull + Z-Mean** — `huegel_2_adaptive_radius_enable_scoring_and_angle_hull_z_mean_validation`

```bash
roslaunch offline_global_huegel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=huegel_2_adaptive_radius_enable_scoring_and_angle_hull_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_huegel_2_adaptive_radius_enable_scoring_and_angle_hull_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Eigen + Hull + Z-Mean (all)** — `huegel_2_adaptive_radius_enable_scoring_and_angle_eigen_hull_z_mean_validation`

```bash
roslaunch offline_global_huegel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=huegel_2_adaptive_radius_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_huegel_2_adaptive_radius_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true \
    use_adaptive_extraction_radius:=true
```


---

## Rampe Hoch → Runter

### Adaptive Radius OFF — GF + GGF logged

- [X] **Angle only** — `rampe_hoch_runter_enable_scoring_and_angle_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=rampe_hoch_runter_enable_scoring_and_angle_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_rampe_hoch_runter_enable_scoring_and_angle_validation \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_hoch_runter_enable_scoring_and_angle_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_hoch_runter_enable_scoring_and_angle_validation
```

- [X] **Angle + Eigen** — `rampe_hoch_runter_enable_scoring_and_angle_eigen_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=rampe_hoch_runter_enable_scoring_and_angle_eigen_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_rampe_hoch_runter_enable_scoring_and_angle_eigen_validation \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_hoch_runter_enable_scoring_and_angle_eigen_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_hoch_runter_enable_scoring_and_angle_eigen_validation \
    enable_eigenvalue_validation:=true
```

- [X] **Angle + Hull** — `rampe_hoch_runter_enable_scoring_and_angle_hull_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=rampe_hoch_runter_enable_scoring_and_angle_hull_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_rampe_hoch_runter_enable_scoring_and_angle_hull_validation \
    gf_enable_convex_hull_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_hoch_runter_enable_scoring_and_angle_hull_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_hoch_runter_enable_scoring_and_angle_hull_validation \
    enable_convex_hull_validation:=true
```

- [X] **Angle + Z-Mean** — `rampe_hoch_runter_enable_scoring_and_angle_z_mean_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=rampe_hoch_runter_enable_scoring_and_angle_z_mean_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_rampe_hoch_runter_enable_scoring_and_angle_z_mean_validation \
    gf_enable_z_mean_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_hoch_runter_enable_scoring_and_angle_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_hoch_runter_enable_scoring_and_angle_z_mean_validation \
    enable_z_mean_validation:=true
```

- [X] **Angle + Eigen + Hull** — `rampe_hoch_runter_enable_scoring_and_angle_eigen_hull_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=rampe_hoch_runter_enable_scoring_and_angle_eigen_hull_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_rampe_hoch_runter_enable_scoring_and_angle_eigen_hull_validation \
    gf_enable_convex_hull_validation:=true \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_hoch_runter_enable_scoring_and_angle_eigen_hull_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_hoch_runter_enable_scoring_and_angle_eigen_hull_validation \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true
```

- [X] **Angle + Eigen + Z-Mean** — `rampe_hoch_runter_enable_scoring_and_angle_eigen_z_mean_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=rampe_hoch_runter_enable_scoring_and_angle_eigen_z_mean_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_rampe_hoch_runter_enable_scoring_and_angle_eigen_z_mean_validation \
    gf_enable_z_mean_validation:=true \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_hoch_runter_enable_scoring_and_angle_eigen_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_hoch_runter_enable_scoring_and_angle_eigen_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_eigenvalue_validation:=true
```

- [X] **Angle + Hull + Z-Mean** — `rampe_hoch_runter_enable_scoring_and_angle_hull_z_mean_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=rampe_hoch_runter_enable_scoring_and_angle_hull_z_mean_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_rampe_hoch_runter_enable_scoring_and_angle_hull_z_mean_validation \
    gf_enable_z_mean_validation:=true \
    gf_enable_convex_hull_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_hoch_runter_enable_scoring_and_angle_hull_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_hoch_runter_enable_scoring_and_angle_hull_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true
```

- [X] **Angle + Eigen + Hull + Z-Mean (all)** — `rampe_hoch_runter_enable_scoring_and_angle_eigen_hull_z_mean_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=rampe_hoch_runter_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_rampe_hoch_runter_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    gf_enable_z_mean_validation:=true \
    gf_enable_convex_hull_validation:=true \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_hoch_runter_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_hoch_runter_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true
```


### Adaptive Radius ON — GGF only logged

- [X] **Angle only** — `rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_validation \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Eigen** — `rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_eigen_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_eigen_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_eigen_validation \
    enable_eigenvalue_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Hull** — `rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_hull_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_hull_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_hull_validation \
    enable_convex_hull_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Z-Mean** — `rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_z_mean_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_z_mean_validation \
    enable_z_mean_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Eigen + Hull** — `rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_eigen_hull_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_eigen_hull_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_eigen_hull_validation \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Eigen + Z-Mean** — `rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_eigen_z_mean_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_eigen_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_eigen_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_eigenvalue_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Hull + Z-Mean** — `rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_hull_z_mean_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_hull_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_hull_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Eigen + Hull + Z-Mean (all)** — `rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_eigen_hull_z_mean_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_hoch_runter_adaptive_radius_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true \
    use_adaptive_extraction_radius:=true
```


---

## Rampe Runter → Hoch

### Adaptive Radius OFF — GF + GGF logged

- [X] **Angle only** — `rampe_runter_hoch_enable_scoring_and_angle_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=rampe_runter_hoch_enable_scoring_and_angle_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_rampe_runter_hoch_enable_scoring_and_angle_validation \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_runter_hoch_enable_scoring_and_angle_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_runter_hoch_enable_scoring_and_angle_validation
```

- [X] **Angle + Eigen** — `rampe_runter_hoch_enable_scoring_and_angle_eigen_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=rampe_runter_hoch_enable_scoring_and_angle_eigen_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_rampe_runter_hoch_enable_scoring_and_angle_eigen_validation \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_runter_hoch_enable_scoring_and_angle_eigen_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_runter_hoch_enable_scoring_and_angle_eigen_validation \
    enable_eigenvalue_validation:=true
```

- [X] **Angle + Hull** — `rampe_runter_hoch_enable_scoring_and_angle_hull_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=rampe_runter_hoch_enable_scoring_and_angle_hull_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_rampe_runter_hoch_enable_scoring_and_angle_hull_validation \
    gf_enable_convex_hull_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_runter_hoch_enable_scoring_and_angle_hull_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_runter_hoch_enable_scoring_and_angle_hull_validation \
    enable_convex_hull_validation:=true
```

- [X] **Angle + Z-Mean** — `rampe_runter_hoch_enable_scoring_and_angle_z_mean_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=rampe_runter_hoch_enable_scoring_and_angle_z_mean_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_rampe_runter_hoch_enable_scoring_and_angle_z_mean_validation \
    gf_enable_z_mean_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_runter_hoch_enable_scoring_and_angle_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_runter_hoch_enable_scoring_and_angle_z_mean_validation \
    enable_z_mean_validation:=true
```

- [X] **Angle + Eigen + Hull** — `rampe_runter_hoch_enable_scoring_and_angle_eigen_hull_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=rampe_runter_hoch_enable_scoring_and_angle_eigen_hull_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_rampe_runter_hoch_enable_scoring_and_angle_eigen_hull_validation \
    gf_enable_convex_hull_validation:=true \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_runter_hoch_enable_scoring_and_angle_eigen_hull_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_runter_hoch_enable_scoring_and_angle_eigen_hull_validation \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true
```

- [X] **Angle + Eigen + Z-Mean** — `rampe_runter_hoch_enable_scoring_and_angle_eigen_z_mean_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=rampe_runter_hoch_enable_scoring_and_angle_eigen_z_mean_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_rampe_runter_hoch_enable_scoring_and_angle_eigen_z_mean_validation \
    gf_enable_z_mean_validation:=true \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_runter_hoch_enable_scoring_and_angle_eigen_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_runter_hoch_enable_scoring_and_angle_eigen_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_eigenvalue_validation:=true
```

- [X] **Angle + Hull + Z-Mean** — `rampe_runter_hoch_enable_scoring_and_angle_hull_z_mean_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=rampe_runter_hoch_enable_scoring_and_angle_hull_z_mean_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_rampe_runter_hoch_enable_scoring_and_angle_hull_z_mean_validation \
    gf_enable_z_mean_validation:=true \
    gf_enable_convex_hull_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_runter_hoch_enable_scoring_and_angle_hull_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_runter_hoch_enable_scoring_and_angle_hull_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true
```

- [X] **Angle + Eigen + Hull + Z-Mean (all)** — `rampe_runter_hoch_enable_scoring_and_angle_eigen_hull_z_mean_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=rampe_runter_hoch_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_rampe_runter_hoch_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    gf_enable_z_mean_validation:=true \
    gf_enable_convex_hull_validation:=true \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_runter_hoch_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_runter_hoch_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true
```


### Adaptive Radius ON — GGF only logged

- [X] **Angle only** — `rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_validation \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Eigen** — `rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_eigen_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_eigen_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_eigen_validation \
    enable_eigenvalue_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Hull** — `rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_hull_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_hull_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_hull_validation \
    enable_convex_hull_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Z-Mean** — `rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_z_mean_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_z_mean_validation \
    enable_z_mean_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Eigen + Hull** — `rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_eigen_hull_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_eigen_hull_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_eigen_hull_validation \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Eigen + Z-Mean** — `rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_eigen_z_mean_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_eigen_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_eigen_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_eigenvalue_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Hull + Z-Mean** — `rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_hull_z_mean_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_hull_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_hull_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Eigen + Hull + Z-Mean (all)** — `rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_eigen_hull_z_mean_validation`

```bash
roslaunch offline_global_rampe.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_rampe_runter_hoch_adaptive_radius_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true \
    use_adaptive_extraction_radius:=true
```


---

## Tunnel

### Adaptive Radius OFF — GF + GGF logged

- [X] **Angle only** — `tunnel_enable_scoring_and_angle_validation`

```bash
roslaunch offline_global_tunnel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=tunnel_enable_scoring_and_angle_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_tunnel_enable_scoring_and_angle_validation \
    quiet:=true \
    enable_scoring:=true \
    file:=tunnel_enable_scoring_and_angle_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_tunnel_enable_scoring_and_angle_validation
```

- [X] **Angle + Eigen** — `tunnel_enable_scoring_and_angle_eigen_validation`

```bash
roslaunch offline_global_tunnel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=tunnel_enable_scoring_and_angle_eigen_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_tunnel_enable_scoring_and_angle_eigen_validation \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=tunnel_enable_scoring_and_angle_eigen_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_tunnel_enable_scoring_and_angle_eigen_validation \
    enable_eigenvalue_validation:=true
```

- [X] **Angle + Hull** — `tunnel_enable_scoring_and_angle_hull_validation`

```bash
roslaunch offline_global_tunnel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=tunnel_enable_scoring_and_angle_hull_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_tunnel_enable_scoring_and_angle_hull_validation \
    gf_enable_convex_hull_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=tunnel_enable_scoring_and_angle_hull_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_tunnel_enable_scoring_and_angle_hull_validation \
    enable_convex_hull_validation:=true
```

- [X] **Angle + Z-Mean** — `tunnel_enable_scoring_and_angle_z_mean_validation`

```bash
roslaunch offline_global_tunnel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=tunnel_enable_scoring_and_angle_z_mean_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_tunnel_enable_scoring_and_angle_z_mean_validation \
    gf_enable_z_mean_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=tunnel_enable_scoring_and_angle_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_tunnel_enable_scoring_and_angle_z_mean_validation \
    enable_z_mean_validation:=true
```

- [X] **Angle + Eigen + Hull** — `tunnel_enable_scoring_and_angle_eigen_hull_validation`

```bash
roslaunch offline_global_tunnel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=tunnel_enable_scoring_and_angle_eigen_hull_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_tunnel_enable_scoring_and_angle_eigen_hull_validation \
    gf_enable_convex_hull_validation:=true \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=tunnel_enable_scoring_and_angle_eigen_hull_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_tunnel_enable_scoring_and_angle_eigen_hull_validation \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true
```

- [X] **Angle + Eigen + Z-Mean** — `tunnel_enable_scoring_and_angle_eigen_z_mean_validation`

```bash
roslaunch offline_global_tunnel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=tunnel_enable_scoring_and_angle_eigen_z_mean_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_tunnel_enable_scoring_and_angle_eigen_z_mean_validation \
    gf_enable_z_mean_validation:=true \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=tunnel_enable_scoring_and_angle_eigen_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_tunnel_enable_scoring_and_angle_eigen_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_eigenvalue_validation:=true
```

- [X] **Angle + Hull + Z-Mean** — `tunnel_enable_scoring_and_angle_hull_z_mean_validation`

```bash
roslaunch offline_global_tunnel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=tunnel_enable_scoring_and_angle_hull_z_mean_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_tunnel_enable_scoring_and_angle_hull_z_mean_validation \
    gf_enable_z_mean_validation:=true \
    gf_enable_convex_hull_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=tunnel_enable_scoring_and_angle_hull_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_tunnel_enable_scoring_and_angle_hull_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true
```

- [X] **Angle + Eigen + Hull + Z-Mean (all)** — `tunnel_enable_scoring_and_angle_eigen_hull_z_mean_validation`

```bash
roslaunch offline_global_tunnel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    gf_file:=tunnel_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    gf_timing_csv_enabled:=true \
    gf_timing_csv_file:=timings_tunnel_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    gf_enable_z_mean_validation:=true \
    gf_enable_convex_hull_validation:=true \
    gf_enable_eigenvalue_validation:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=tunnel_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_tunnel_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true
```


### Adaptive Radius ON — GGF only logged

- [X] **Angle only** — `tunnel_adaptive_radius_enable_scoring_and_angle_validation`

```bash
roslaunch offline_global_tunnel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=tunnel_adaptive_radius_enable_scoring_and_angle_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_tunnel_adaptive_radius_enable_scoring_and_angle_validation \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Eigen** — `tunnel_adaptive_radius_enable_scoring_and_angle_eigen_validation`

```bash
roslaunch offline_global_tunnel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=tunnel_adaptive_radius_enable_scoring_and_angle_eigen_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_tunnel_adaptive_radius_enable_scoring_and_angle_eigen_validation \
    enable_eigenvalue_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Hull** — `tunnel_adaptive_radius_enable_scoring_and_angle_hull_validation`

```bash
roslaunch offline_global_tunnel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=tunnel_adaptive_radius_enable_scoring_and_angle_hull_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_tunnel_adaptive_radius_enable_scoring_and_angle_hull_validation \
    enable_convex_hull_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Z-Mean** — `tunnel_adaptive_radius_enable_scoring_and_angle_z_mean_validation`

```bash
roslaunch offline_global_tunnel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=tunnel_adaptive_radius_enable_scoring_and_angle_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_tunnel_adaptive_radius_enable_scoring_and_angle_z_mean_validation \
    enable_z_mean_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Eigen + Hull** — `tunnel_adaptive_radius_enable_scoring_and_angle_eigen_hull_validation`

```bash
roslaunch offline_global_tunnel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=tunnel_adaptive_radius_enable_scoring_and_angle_eigen_hull_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_tunnel_adaptive_radius_enable_scoring_and_angle_eigen_hull_validation \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Eigen + Z-Mean** — `tunnel_adaptive_radius_enable_scoring_and_angle_eigen_z_mean_validation`

```bash
roslaunch offline_global_tunnel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=tunnel_adaptive_radius_enable_scoring_and_angle_eigen_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_tunnel_adaptive_radius_enable_scoring_and_angle_eigen_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_eigenvalue_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Hull + Z-Mean** — `tunnel_adaptive_radius_enable_scoring_and_angle_hull_z_mean_validation`

```bash
roslaunch offline_global_tunnel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=tunnel_adaptive_radius_enable_scoring_and_angle_hull_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_tunnel_adaptive_radius_enable_scoring_and_angle_hull_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true \
    use_adaptive_extraction_radius:=true
```

- [X] **Angle + Eigen + Hull + Z-Mean (all)** — `tunnel_adaptive_radius_enable_scoring_and_angle_eigen_hull_z_mean_validation`

```bash
roslaunch offline_global_tunnel.launch \
    gf_quiet:=true \
    gf_enable_scoring:=true \
    quiet:=true \
    enable_scoring:=true \
    file:=tunnel_adaptive_radius_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    timing_csv_enabled:=true \
    timing_csv_file:=timings_tunnel_adaptive_radius_enable_scoring_and_angle_eigen_hull_z_mean_validation \
    enable_z_mean_validation:=true \
    enable_convex_hull_validation:=true \
    enable_eigenvalue_validation:=true \
    use_adaptive_extraction_radius:=true
```