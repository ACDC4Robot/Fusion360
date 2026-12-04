# Changelog

## 1.2.1 - 2026-12-05

### Fixed

- **Browse Robot Library** in the Fusion export dialog now opens the
  homepage with previews and Fusion downloads for all 33 models.
  [RobotLibrary homepage](https://github.com/ACDC4Robot/RobotLibrary)

## 1.2.0 - 2026-12-05

### Added

- **Browse Robot Library** in the export dialog opens the
  [Fusion model catalog](RobotLibrary.md) in the default browser.
- Simplified Chinese localization for the command panel, selection prompts,
  completion dialogs, actionable export errors, and the MJCF preflight summary.
- A [read-only Fusion diagnostic script](docs/JOINT_DIAGNOSTICS.md) that writes
  a local JSON report of joint enumeration and occurrence context.
- An optional [standalone CoACD tool](docs/COLLISION_MESHES.md) that processes
  existing URDF mesh collisions into separate convex pieces in a new bundle.
  It runs outside Fusion and preserves the original export.

### Fixed

- Discover links from joint endpoint occurrences and include their rigid
  subtrees. Keep repeated component instances distinct, deduplicate repeated
  references to the same joint, and reject overlapping or unowned visible
  geometry before mesh export. Ignore hidden bodies when discovering links.
- Stop export with a specific diagnostic when Fusion cannot enumerate standard
  or as-built joints, including failures while reading the collection. Keep
  the underlying error in Fusion Text Commands.
- Align root-link inertials and the joints directly below the root with the
  root visual origin in Fusion's world frame in both URDF writers.
- Serialize finite URDF numbers in decimal notation without rounding away
  small mass or inertia values. Reject non-finite values before writing URDF.
- Reject duplicate emitted link or joint names before writing URDF, URDF+, or
  SDF XML. Normalize spaces to underscores in exported names while retaining
  occurrence instance and hierarchy suffixes.

### Compatibility and validation

- Localized option labels resolve to stable export values such as `MJCF` and
  `MuJoCo`. Unsupported UI languages and untranslated messages fall back to
  English. Machine-readable export reports remain in English.
- MJCF preflight continues to reject nested assemblies. URDF and SDF link
  discovery handles the supported rigid-subtree cases described in the
  [nested assembly review](docs/PR17_REVIEW.md).
- CI runs exporter and archive tests on Python 3.11 and 3.12, exercises native
  CoACD, and checks both URDF writers' fixtures and a multi-piece collision
  fixture with the [isolated Isaac Sim 6.2 asset importer](docs/ISAAC_IMPORT_VALIDATION.md).
  The Isaac Sim checks validate asset conversion.
- Live Autodesk Fusion 2707.1.23 checks on macOS covered flat MJCF with repeated
  component instances and a hidden reference body, nested rigid-subtree URDF
  geometry and inertials, and rejection of nested MJCF before writing files.
  The flat MJCF compiled in MuJoCo 3.12.0. The export dialog's **Browse Robot
  Library** link opened the catalog in the default browser.

### Attribution

Thanks to MermaidFAR for the localization design and tests in pull request #14,
and NmDongQ for the link discovery and root inertial fixes in #17 and #20.
The URDF compatibility changes in #19 build on the findings from #11.

## 1.1.1 - 2026-08-23

### Fixed

- Correctly distinguish and unwrap Fusion `JointOrigin` objects when resolving
  a joint frame. The previous instance-to-class comparison could never be true.
- Reject moving joints with missing or broken origin geometry before export.
- Replace undefined-variable crashes for cylindrical, pin-slot, planar, ball,
  and unknown joint types with errors that name the joint and supported types.
- Replace grounded/root-joint attribute failures with an explanation of how to
  create a component-to-component joint, such as against `base_link`.
- Guarantee that joint-axis accessors return a stable two-value tuple.
- Preserve the failing link, joint, or assembly name when lower-level writers
  raise an unexpected exception.

### Changed

- Sanitize the Fusion document name for the export directory/model name and use
  `robot` if sanitization produces an empty name.
- Show expected validation failures as concise Fusion dialogs while retaining
  full tracebacks in Text Commands for diagnosis.

### Attribution and scope

This release reconciles the joint-origin, grounded-joint, unsupported-type,
axis-return, and error-context findings contributed in pull request #13. It
does not merge that pull request's conflicting occurrence-name registry or its
broader URDF/SDF validation redesign; v1.1.0 occurrence-preserving names and
the MJCF-specific fail-closed preflight remain authoritative.

## 1.1.0 - 2026-08-23

### Fixed

- Preserve Fusion occurrence instance and hierarchy suffixes in exported link,
  mesh, and body names. Repeated components no longer overwrite one another's
  STL files.
- Support both iterable Fusion vectors and legacy `count`/`item` collections in
  MJCF preflight checks.
- Include both standard joints and as-built joints in the MJCF assembly graph.
- Use `time.sleep` in the MJCF completion path; the App Store 1.0.0 build used
  the invalid `time.stop` call.
- Stop generating a floor at the Fusion world origin, which could intersect an
  exported assembly.
- Avoid mutating Fusion occurrence transforms while calculating relative body
  frames, adopting the defect analysis from pull request #13.
- Reject surface BRep and mesh-only occurrences during MJCF preflight instead
  of failing later with Fusion's `invalid geometry` STL error.
- Remove a committed developer-specific Fusion Python path.

### Added

- A fail-closed MJCF preflight for duplicate names, nested occurrences,
  unsupported joints, missing endpoints, multiple parents, cycles,
  disconnected links, and multiple roots.
- `acdc4robot-export-report.json`, recording Fusion units, occurrence paths,
  transforms, joints, referenced-component status, warnings, and plugin version.
- A versioned Fusion add-in manifest and regression tests for the MJCF fixes.

### Changed

- Exported CAD meshes are visual-only (`contype=0`, `conaffinity=0`) by default.
  Collision geometry must be deliberately added downstream.
- MJCF explicitly preserves CAD inertials (`inertiafromgeom=false`) and uses a
  2 ms `implicitfast` integration default.

### Scope

This release exports structure, transforms, meshes, inertials, and supported
joint kinematics. It intentionally does not infer actuators, sensors, control
gains, `armature`, `damping`, `frictionloss`, effort limits, or task-specific
collision geometry from CAD.
