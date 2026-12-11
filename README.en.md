# Unity Bullet-compatible physics engine (MMD/PMX physics)

[日本語](README.md) | **English**

> This file is an English translation. If it ever disagrees with the Japanese original ([README.md](README.md)), the Japanese original takes precedence.

<!-- mmd2gltf-ecosystem:start -->
> **The mmd2gltf ecosystem** — Convert an MMD model (PMX/VMD) to `.glb` once, and bring it into **Unity, Unreal Engine 5, or Blender** as is, with physics (secondary motion) and materials (toon/sphere). MMD-specific data that glTF cannot express is kept under `extras.mmd` as the original values, and each importer reads it to rebuild the model on the engine side.
>
> ```
> PMX / VMD
>    │  convert (mmd2gltf-gui or mmd2gltf-cs)
>    ▼
> .glb + extras.mmd   ← converted only once
>    │
>    ├─▶ Unity   … mmd2gltf-unity-physics-importer
>    ├─▶ UE5     … mmd2gltf-ue5-physics-importer
>    └─▶ Blender … mmd2gltf-blender-physics-importer
> ```
>
> | Goal | Use |
> |---|---|
> | Convert first (Windows EXE available) | [mmd2gltf-gui](https://github.com/masaka1024/mmd2gltf-gui) — Python. GUI / CLI |
> | Convert (C#, with built-in physics bake) | [mmd2gltf-cs](https://github.com/masaka1024/mmd2gltf-cs) — same output format as gui; bakes secondary motion with the in-house engine |
> | Run it in Unity | [mmd2gltf-unity-physics-importer](https://github.com/masaka1024/mmd2gltf-unity-physics-importer) — Editor extension. Bundled Bullet-compatible engine (no PhysX) |
> | Run it in Unreal Engine 5 | [mmd2gltf-ue5-physics-importer](https://github.com/masaka1024/mmd2gltf-ue5-physics-importer) — C++ plugin. C++ port of the same engine (no Chaos) |
> | Run it in Blender | [mmd2gltf-blender-physics-importer](https://github.com/masaka1024/mmd2gltf-blender-physics-importer) — Add-on. Ships a C++ build of the same engine (Blender's built-in Bullet is also selectable) |
> | View it in a browser / on the desktop | [FacetGL](https://github.com/masaka1024/facetgl) — Viewer (web version available). Opens `.glb` files with `extras.mmd` in MMD shading, and runs physics (experimental) on the same engine |
> | (Library) the physics engine itself | [mmd2gltf-cs-physics](https://github.com/masaka1024/mmd2gltf-cs-physics) — Bullet 2.75-compatible engine used by cs / Unity (UE5, Blender and FacetGL use ports of it). Not used directly |
>
> Secondary-motion behavior matches across Unity, UE5 and Blender (default in-house engine) because they share the same engine. In Blender, the in-house engine is available only on Windows x64 and macOS arm64; elsewhere (Intel Mac, Linux, etc.) it falls back to Blender's built-in Bullet automatically. In Bullet mode the motion is close but not identical.
>
> Full picture (data flow, how the physics engine is ported, which schema version each repository supports): [ECOSYSTEM.en.md](https://github.com/masaka1024/mmd2gltf-gui/blob/main/ECOSYSTEM.en.md)
>
> **This repository**: **The physics engine itself (a library).** It is used inside mmd2gltf-cs and the Unity / UE5 importers; users do not need to touch it directly.
<!-- mmd2gltf-ecosystem:end -->

A reimplementation in Unity C# of the physics described in the **PMX 2.1 specification**
of PmxEditor (by Kyokuhoku-P), matched to the behavior of **Bullet 2.75**. Its purpose is to run
the rigid bodies, joints and soft bodies of MMD models without any external native library
(BulletSharp and the like).

> **This is an unofficial, independent personal project.**
> It has no affiliation with, endorsement from, or support from MikuMikuDance (Yu Higuchi),
> PmxEditor (Kyokuhoku-P), Bullet Physics, or the authors of any model or motion.
> Names such as "MMD" and "PMX" are used only to refer to the specifications and to what is being
> compared against. Matching their behavior is a goal, not a guarantee.

## Features

- Pure C# with zero dependencies (Unity standard assemblies only)
- Follows Bullet's Sequential-Impulse solver
- Two input paths that drive the same physics: **GLB (`extras.mmd`)** and **direct PMX binary reading**
- MMD ↔ Unity bone synchronization (the conversion is a unit scale only; see below)

## Current status

On the Model A model, the skirt behavior is compared against a VMD baked by MMD, both by numbers and by eye.
**Verification is limited to this one model, and fidelity on MMD models in general is unknown**
(see "About verification coverage" below).

| Metric | This engine | MMD |
|---|---|---|
| Tilt outside turns, median | **10.41°** | 11.39° |
| Ratio of max tilt over 12 turn windows (median) | **1.061** | 1.0 |
| Penetration (steady state, skirt × leg) | **~0.0002** | 0.002–0.004 |
| Performance (Model A, 300 steps) | **0.65 ms/step** | — |

> ⚠ The table above was measured **before the Euler order fix of 2026-08-10 (ZYX → YXZ)**. That fix changed
> the physics output for Model A as well (the user confirmed no visible change on a real device). Because the
> test `.pmx` is not at hand and `bonecheck` is SKIPped, **the numbers have not been re-measured yet**.

**In terms of the size and timing of motion, it now looks close to MMD by eye.**
It is not, however, "equivalent to MMD". **The small vibration at rest is clearly larger than in MMD**
(see "Jitter at rest" below), and the numbers above are measurements from Model A alone, taken before
the most recent fix.

For design decisions and the record of "things tried that failed", see [docs/DESIGN.md](docs/DESIGN.md) (Japanese).
A summary of the key points for other implementers is in [docs/IMPLEMENTERS_NOTES.en.md](docs/IMPLEMENTERS_NOTES.en.md).

### About verification coverage (important)

Fidelity was verified for a long time on **Model A alone**. As a result, on 2026-08-10 four defects were hit
at once in features that Model A "happened not to use" (spring constant 0 / zero mode-2 bodies /
small compound rotations / no curves on the physics bones). Details:
[docs/investigations/2026-08-10-multi-model-defects.md](docs/investigations/2026-08-10-multi-model-defects.md) (Japanese).

**Always run a new fix on other models too — ones that have spring constants, mode 2, compound rotations,
and curves on the physics bones.**

## Required external data (bring your own)

MMD models such as Model A are **not redistributed, so they are not included in this repository**.
Prepare them yourself and point to them in one of the following ways (common to the verification harness,
the diagnostic tools and `BonePoseCsvPlayer`).

- **Recommended**: create `testdata/` at the repository root and place the following there
  (`testdata/` is already in `.gitignore`):
  - `testdata/modelA.pmx` — the model itself
  - `testdata/modelA_bone_world_pose.csv` — bone world-pose CSV of the MMD bake (30 fps)
  - `testdata/ia.csv` — structure export from PMX Editor (for checking rigid bodies / joints / bones; pmxverify)
  - `testdata/modelA.glb` — glTF binary (with `extras.mmd`; for verifying the GLB input path; glbverify)
- Or specify them with environment variables: `MMD_TEST_PMX` / `MMD_TEST_BONECSV` / `MMD_TEST_PMXCSV` / `MMD_TEST_GLB`.
- If neither is present, the model-dependent checks are automatically **SKIPped** (everything else still runs).

### How to make a GLB (with extras.mmd)

The GLB physics input path (`Assets/MmdPhysics/Pmx/GlbPhysicsReader.cs`) needs a GLB that contains `extras.mmd`.
You can generate one from a PMX with the [mmd2gltf-gui](https://github.com/masaka1024/mmd2gltf-gui) converter
(standard library only, no dependencies):

```bash
python -m mmd2gltf path/to/modelA.pmx -o testdata/modelA.glb
```

`extras.mmd` is written by default. It holds the rigid bodies and joints as raw PMX values and the bones as glTF nodes.
`glbverify` confirms that this path matches the direct PMX path bit for bit, on every field and on 300 steps of physics.

## Target environment / language version (C# 9)

- **Intended Unity: Unity 6 (6000.0 LTS)**. Unity's C# version is fixed by Unity itself
  (**C# 9** from 2021.2 onward; Unity 6 is also in the C# 9 family), and the workaround of raising
  `LangVersion` in the `.csproj` is **not supported by Unity**. The engine code is therefore written
  using **C# 9 features only**.
- C# 10+ features that are not used: parameterless struct constructors, struct instance field initializers,
  `record` / `record struct`, file-scoped namespaces, `with` expressions, `required`, raw string literals,
  collection expressions `[...]`, the `field` keyword, and so on.
  - Example: where a unit quaternion or identity matrix is needed, do not rely on `new Quat()` / `new Matrix4x4()`;
    always use `Quat.Identity` / `Matrix4x4.Identity` (the default `new()` in C# 9 is all zeros).
- **Verification**: every `.csproj` under `tools` sets `<LangVersion>9.0</LangVersion>` and compiles
  `Assets/MmdPhysics/**` with the same language version as Unity.

## File layout (`Assets/MmdPhysics/`)

| File | Bullet / PMX counterpart | Contents |
|---|---|---|
| `Core/MathTypes.cs` | btVector3 / btQuaternion / btMatrix3x3 | Vec3, Quat, Matrix4x4, Aabb, Plane |
| `Core/Transform.cs` | btTransform | RigidTransform, Matrix3x3 |
| `Core/CollisionShape.cs` | btSphere/Box/CapsuleShape | Shapes 0: sphere, 1: box, 2: capsule + inertia |
| `Core/RigidBody.cs` | btRigidBody | Mass / damping / restitution / friction, static/dynamic/kinematic, sleep state |
| `Core/Collision.cs` | btGjkEpa | GJK + EPA narrow phase + persistent manifold |
| `Core/Constraints.cs` | btGeneric6Dof… and 6 other kinds | Solves every joint kind with row-based SI + springs |
| `Core/PhysicsWorld.cs` | btDiscreteDynamicsWorld | Integrated step for gravity / integration / contacts / joints + sleeping |
| `Core/SoftBody.cs` | btSoftBody | Mass-spring (Rope / TriMesh), B-Link, Anchor, Pin. **A standalone part, not used by `PhysicsWorld` / `PmxPhysicsBuilder`** (see "Known limitations" below) |
| `Pmx/PmxPhysicsData.cs` | — | Structs for PMX physics records |
| `Pmx/PmxReader.cs` | — | PMX binary parser (all sections) |
| `Pmx/GlbPhysicsReader.cs` | — | Builds the same model from a GLB's `extras.mmd` |
| `Pmx/MiniJson.cs` | — | Minimal zero-dependency JSON parser (for reading GLB) |
| `Pmx/PmxPhysicsBuilder.cs` | — | PMX → PhysicsWorld conversion + bone binding + aligned poses |
| `Unity/MmdPhysicsBehaviour.cs` | — | Unity MonoBehaviour bridge |
| `Unity/MmdPhysicsBackendSwitch.cs` | — | Exclusive switch against PhysX (Unity built-in) |
| `DevTools/BonePoseCsvSource.cs` | — | Bone-pose CSV loader (Unity-independent) |
| `DevTools/BonePoseCsvPlayer.cs` | — | Plays the MMD bake CSV and overlays a ghost of MMD's skirt (for visual checks) |

## Joint support (as in the PMX specification's table)

| PMX joint kind | Bullet | Implementation |
|---|---|---|
| 0 6DOF with spring | btGeneric6DofSpringConstraint | 6DOF + linear/angular springs |
| 1 6DOF | btGeneric6DofConstraint | 6DOF (springs disabled) |
| 2 P2P | btPoint2PointConstraint | Translation fixed, rotation free |
| 3 ConeTwist | btConeTwistConstraint | Translation fixed, rotation limited |
| 4 Slider | btSliderConstraint | Translation/rotation on the X axis only |
| 5 Hinge | btHingeConstraint | Rotation on the X axis only |

All of them are unified in the `Joint` class (a row-based 6DOF solver), and the limits are configured per kind.
The vast majority of MMD models use kind 0 (6DOF with spring).

### How a "free" angular limit is expressed

Following the PMX/Bullet convention, **an axis whose lower limit is greater than its upper limit is treated
as "unlimited (free)"** (`IsFree(lo, hi) => lo > hi`). Model authors sometimes specify this on purpose.

### Stabilizing clamp on springs (2026-08-10)

Bullet's 6DOF spring is explicit (forward Euler), and it always diverges once `k·dt²/m > 1`.
Real models exist with `spring = 100000` against a mass of 0.01 (= `k·dt²/m` of 2778); these overflowed
float and became NaN in 25 steps.

The spring impulse is therefore **capped at `|err| · mEff / dt` (deadbeat = the stability limit)**.
`mEff` is obtained with the same effective-mass formula as the solver itself, so **within the healthy range
(`k·dt²/m < 1`) the clamp never fires and nothing changes by even one bit**.

## How PMX physics modes are handled

| mode | Meaning in PMX | Implementation |
|---|---|---|
| 0 | Follow bone | Kinematic. Driven toward the bone pose |
| 1 | Physics | Fully dynamic |
| 2 | Physics + bone position alignment | **Simulated** dynamically; **only when writing to the bone** is the position rebuilt from the parent chain (rotation comes from physics) |

Mode 2 is **a specification of the write-back side**; it does not constrain the simulation
(if the rigid body itself is pinned, it also loses the translational velocity that carries centrifugal force
in a turn, and the hair collapses onto the axis).
It can be toggled with `MmdPhysicsBehaviour.EnableBoneMergeMode` (ON by default). For models with no mode-2
rigid bodies, the alignment computation is skipped entirely, so there is no cost.

## Usage (Unity)

Attach `MmdPhysicsBehaviour` to the root of the model and configure it in the Inspector. The default input is **GLB**.

```csharp
// Source    = Glb                     (default)
// GlbPath   = "path/to/model.glb"     (with extras.mmd)
// ModelRoot = root Transform of the bone hierarchy
// → the physics result is applied to the bones in LateUpdate
```

To use it directly from code:

```csharp
var model   = BulletPhysics.Pmx.GlbPhysicsReader.LoadFile("model.glb", out float unitScale);
// or BulletPhysics.Pmx.PmxReader.LoadFile("model.pmx");
var builder = BulletPhysics.Pmx.PmxPhysicsBuilder.Build(model);
builder.World.Gravity = new Vec3(0, -98f, 0);   // MMD scale

// every frame
builder.World.StepSimulation(Time.fixedDeltaTime);
```

## Processing order within one frame (Unity)

**Default (`StepInLateUpdate = true`, since 2026-10-13)**: the physics step runs in `LateUpdate`, after the animation is final.

```
FixedUpdate : only counts how many times it was called this frame
Update      : (the Animator writes poses after this)
LateUpdate  : pass target poses from bones to kinematic bodies → physics step → write back to bones
```

This removes the lag in which physics sees "legs that are one step old", so the skirt is less likely to pass
through the legs in fast motion (Issue #8 in the importer repository: the deepest penetration in the displayed
pose drops to about 1/2–1/3 at the median, and frames above 1.6 cm drop to zero).
The solver's time step and order of operations do not change. If the bones are updated in Fixed mode, the engine
advances by the number of `FixedUpdate` calls × the fixed step; in Normal mode it is given `Time.deltaTime`
and the engine's fixed-step accumulator takes care of it.

Setting `StepInLateUpdate = false` returns to the previous order (stepping in `FixedUpdate`):

```
FixedUpdate : pass target poses from bones to kinematic bodies → physics step
Update      : (the Animator writes poses after this)
LateUpdate  : FK-rest reset right after startup → physics → write back to bones
```

**The write-back is always done in `LateUpdate`.** If it is written in `FixedUpdate`, an AnimationClip that has
curves on the physics bones lets the Animator overwrite them every frame, and the physics becomes completely
invisible (this happens even with only constant rest-pose keys). Body bones (mode 0) are not written back,
so the dance motion remains as it is.

## Time step

**The default is `FixedTimeStep = 1/60`, `SubSteps = 1` (effective step 1/60)**
(the default of `MmdPhysicsBehaviour`; `PhysicsWorld` alone defaults to 1/30 × 2, which is the same effective step).

The original assumption was that "MMD runs at 30 fps with one physics step per drawn frame", but **this turned out
to be wrong**. The finer the step, the better the match with MMD's skirt behavior (median of the 12-window ratio:
1/30: 1.133 → 1/60: 1.030 → 1/120: 0.978), and external MMD-compatible implementations also use fine steps
(Saba = 1/120, libmmd = 1/60).

`1/60 × 1` has the same effective step as `1/30 × 2` and matches it in fidelity down to the numbers, but
**because it matches Unity's `Time.fixedDeltaTime`, exactly one step advances per FixedUpdate and the update
interval becomes uniform** (the dropped-frame look of hair and skirts disappears). `AlignUnityFixedTimestep`
(ON by default) aligns `Time.fixedDeltaTime` automatically at startup.

## Coordinate system

The engine computes in PMX-native coordinates and converts to Unity at the boundary (`MmdPhysicsBehaviour`).
When the model is imported with UniGLTF (the default assumption), **the conversion is a unit scale only, with no
axis flip** (a true isometry).

```
MmdToUnityPos(v) = (v.x, v.y, v.z) * UnitScale
MmdToUnityRot(q) = (q.x, q.y, q.z, q.w)      // identity
```

The ReverseZ of mmd2gltf (PMX → glTF) and that of UniGLTF (glTF → Unity) **are applied twice and cancel out**,
so the bones on the Unity side already hold PMX-native coordinate values. There used to be a third Z flip here,
which made it a mirror (det = -1), with the symptom that hair flipped to the front and went through the body.
It has been removed.

`UnitScale` is overwritten automatically with the value in `extras.mmd` (0.08 by default) when a GLB is loaded.

### Axis convention of the import path (importers other than UniGLTF)

The cancellation above applies to UniGLTF. Unity's standard glTF importer (glTFast) **flips X** rather than Z,
so it does not cancel, and the skeleton ends up rotated 180° about the Y axis relative to PMX. The boundary used
to be fixed to identity, so with glTFast the hair and skirt came out in front of the body (neither Unity nor the
importer reports an error).

The boundary conversion is now switched by the axis convention `MmdPhysicsBehaviour.ImportAxis`
(`ImportAxisConvention`); the implementation is in `Unity/MmdImportAxis.cs`.

| Convention | Position (x,y,z) | Rotation (x,y,z,w) |
|---|---|---|
| Match `Identity` (UniGLTF) | unchanged | unchanged |
| 180° about Y `RotateY180` (glTFast) | (−x, y, −z) | (−x, y, −z, w) |
| Z mirror `MirrorZ` | (x, y, −z) | (−x, −y, z, w) |
| X mirror `MirrorX` | (−x, y, z) | (x, −y, −z, w) |

- The axis conversion S applied at import acts on a pose in the form S·T·S (a conjugation), so the boundary
  applies the same conjugation by S. All of them are their own inverse, so the same formula is used both ways.
- All four candidates keep the Y axis, so neither gravity nor the simulation changes within PMX space:
  **the physics result is unchanged**.
- The convention is determined from the bone layout and saved by step [1] "wire up physics" of the importer
  (importer repository). If it is left as `Auto`, it is determined at startup. `CheckImportConvention`
  (ON by default) is a guard that warns when the saved value disagrees.
  The determination does not depend on how the model is placed in the scene (translation, rotation, scale),
  because the comparison is made after bringing the bones into the local space of `ModelRoot` and subtracting the centroid.
- Bones are resolved through `SkinnedMeshRenderer.bones` (= the order of `skins[0].joints`), with name matching
  as a fallback (glTFast appends serial numbers to duplicate node names).

### Euler angle order

Rigid body and joint rotations in PMX are in **YXZ order (R = Ry·Rx·Rz)**
(the same form as Bullet's `btQuaternion(yaw, pitch, roll)`). Use `Quat.FromEulerYxz`.
`Quat.FromEuler` is ZYX order, so **do not use it for PMX data**.

## Jitter at rest (unresolved)

Even when almost at rest, residual motion remains in the dynamic bodies, and they tremble more finely than in MMD
(Model A: mean `|v|` 0.79 / mean `|w|` 1.37). The cause is that the positional error of constraints (Baumgarte)
is cancelled as **real velocity**, so kinetic energy keeps being supplied every step.
**Raising the solver iterations from 10 to 40 does not improve it** (it is not a lack of convergence).

Candidate countermeasures are exposed in the Inspector. All are OFF by default because **their effect depends on the model**.

| Setting | What it does | Measured |
|---|---|---|
| `JointSplitImpulse` / `ContactSplitImpulse` | Separates the position correction into pseudo-velocity | About 30% less on Model A. **10 times worse on Model B** |
| `EnableSleeping` | Bullet-equivalent deactivation (linear < 0.8 and angular < 1.0 for 2 seconds) | **Almost never fires** because the residual exceeds the thresholds (2 of 101 bodies) |

Sleeping is implemented per island (dynamic bodies are connected through joints and contacts, and they are put
to sleep together only when all of them want to sleep). **An island touching a moving kinematic body is not put
to sleep**, so the physics bones do not freeze during a dance (confirmed on Model A's hair that the swing amplitude
matches exactly with it ON and OFF).

## Checking by eye in Unity (setup steps)

### 1. Main settings of `MmdPhysicsBehaviour`

| Item | Default / recommended | Description |
|---|---|---|
| `Source` | `Glb` | Unity operation goes through GLB. `Pmx` is direct reading (for verification) |
| `GlbPath` / `PmxPath` | Path to the `.glb` / `.pmx` | See "Required external data" |
| `ModelRoot` | Root `Transform` of the bone hierarchy | GameObject names under it are resolved against PMX bone names |
| `UnitScale` | `0.08` | Overwritten automatically with the value in `extras.mmd` when a GLB is loaded. Position conversion only (rotation is unaffected) |
| `Gravity` | `98` | MMD scale (≈ 9.8 × 10) |
| `FixedTimeStep` / `SubSteps` | `1/60` / `1` | Effective step 1/60. See "Time step" |
| `AlignUnityFixedTimestep` | `true` | Aligns `Time.fixedDeltaTime` to 1/60 automatically |
| `SolverIterations` | `10` | Same as Bullet's default |
| `PoseResetDelayFrames` | `2` | Re-aligns physics after the Animator applies frame 0 (against initial penetration) |
| `EnableBoneMergeMode` | `true` | Reproduces PMX mode 2 |
| `DrawGizmos` | `false` | Rigid body gizmos. Turn ON only when debugging (there are over 100 bodies, so it is heavy) |

`UnitScale` corresponds to "the actual size of the model placed in the Unity scene ÷ its PMX-native size".
If hair or skirt is drawn offset from the torso, suspect this first.

### 2. Symptoms and checks when bone name resolution fails

GameObject names under `ModelRoot` are put in a `t.name → Transform` dictionary and looked up by PMX bone name
(`ResolveBones`). An **exact match** is required; if the importer has romanized or renamed the bones, they will not match.

- **Symptom A (ModelRoot not set, or nothing matched)**: bone-following (kinematic) bodies get no target and are
  pulled to the origin (0,0,0). With gizmos on, **cyan boxes/capsules clump at the origin**.
- **Symptom B (partial mismatch)**: only the matched parts move; the unmatched parts jump to the origin or stay in
  the bind pose. The physics result of dynamic bones is not written back, so **the mesh does not deform**.
- **A shortcut for isolating the cause**: `BonePoseCsvPlayer`, described below, does not need `ModelRoot` and is
  driven directly by the bone names in the CSV, so you can separate "is the physics broken, or is the name resolution broken".

### 3. Visualizing rigid bodies with gizmos

Set `MmdPhysicsBehaviour.DrawGizmos = true` and turn **ON the Gizmos toggle** at the top right of the Scene view
(it is OFF by default). `OnDrawGizmos` draws every rigid body as a wireframe:

- **Cyan** = mode 0, follow bone (kinematic)
- **Green** = mode 1, physics (dynamic)
- **Yellow** = mode 2, physics + bone position alignment ← not an error; it shows the PMX physics mode

If bodies clump at the origin or are offset from the model, review §2 (name resolution) and `UnitScale`.

### 4. Playing the MMD bake CSV with `BonePoseCsvPlayer` and overlaying MMD's skirt

A component that plays the bone-pose CSV baked in MMD with **the same input and the same logic** as the headless
verification (`HeadlessDriver`), and overlays **MMD's skirt bodies as a magenta ghost** on this engine's bodies (green)
(`Assets/MmdPhysics/DevTools/BonePoseCsvPlayer.cs`).
`ModelRoot` is not needed (it does not write back to Unity bones; it only draws gizmos, for visual checks).

| Item | Recommended value |
|---|---|
| `PmxPath` | Path to modelA.pmx (default is an empty string = does nothing) |
| `BoneCsvPath` | Path to `modelA_bone_world_pose.csv` (if empty or missing, physics only, without the ghost) |
| `Gravity`/`FixedTimeStep`/`SubSteps`/`SolverIterations`/`WarmupSteps` | `98`/`1/30`/`1`/`10`/`60` (same as headless) |
| `UnitScale` | Match the model placement (`1.0` is fine if you only look at it on its own) |
| `DrawReferenceGhost` / `SkirtOnlyGhost` | `true` / `true` (ghost for MMD's skirt only) |

Operate it from the Inspector by **right-clicking the component name → ContextMenu** (no Input/GUI is used):

- **Play / Pause** … real-time playback (same speed at `PlaybackFps=30`)
- **Step Forward (+1) / Step Back (-1)** … frame stepping
- **Jump to Frame / Window Start / Window End** … `WindowStart=2440`, `WindowEnd=2470`

**Frame stepping**: `Jump to Window Start`, then press `Step Forward` repeatedly. You can compare how far the skirt
opens, frame by frame, between this engine (green) and MMD (magenta). Physics cannot be played backward, so stepping
back or jumping re-simulates internally from frame 0 (instant even for 7000 frames).

## GLB → in-house engine integration in Unity (side by side with PhysX, with a toggle)

This is the workflow of importing into Unity a GLB (with `extras.mmd`) exported by
[mmd2gltf-gui](https://github.com/masaka1024/mmd2gltf-gui) and replacing only the physics with the in-house engine.
**Meshes, materials (lilToon), skinning and baked playback stay with the existing mmd2gltf importer**; only the
physics backend is switched.

### Steps
1. **Import the GLB** and restore materials (lilToon) and so on with the existing mmd2gltf importer (as before).
2. Attach **`MmdPhysicsBehaviour`** to the root of the model and, in the Inspector:
   - `Source = Glb` (default); `GlbPath` is the path of the `.glb` it was imported from.
   - `ModelRoot` is the root Transform of the imported skeleton (resolved by bone name).
   - `UnitScale` is **overwritten automatically with the value in extras.mmd**, so leave it alone.
   - **The FK-rest physics reset is always called at startup** (it prevents the initial sinking and thrashing of the skirt).
     With `PoseResetDelayFrames` (2 by default), it is re-aligned after the Animator has applied frame 0.
3. Attach **`MmdPhysicsBackendSwitch`** to the same root. Switch `Mode = Custom` (in-house) / `PhysX` (existing)
   in the Inspector or from the right-click ContextMenu (`Use Custom` / `Use PhysX`).
   - `Custom` parks the PhysX rigid bodies (kinematic, collisions disabled) and disables ConfigurableJoints, making the two exclusive.
   - `EnforceExclusive` (ON by default) **re-asserts the parking every FixedUpdate**. The other side sometimes sets
     `isKinematic` back at run time, so initializing once cannot guarantee exclusivity.

> Note: the importer side (`mmd2gltf-unity-physics-importer`) removed its PhysX path on 2026-08-10, and physics
> was unified on this engine. `MmdPhysicsBackendSwitch` remains as insurance in case Rigidbodies brought in from
> outside get mixed in (with nothing to act on, it does nothing).

### What to look for by eye
- That **the skirt does not thrash or sink into the legs right after startup** (if the FK-rest reset is working, it starts quietly).
- That how far it opens in a turn is comparable to MMD.
- That the physics bones **do not stutter** (with `AlignUnityFixedTimestep` ON, updates are evenly spaced).
- Whether it **trembles finely in a still pose** (at present it trembles more than MMD; see "Jitter at rest").

### Things to check when it does not work
- **Skirt/hair is pulled to the origin, or the mesh does not deform** → bone name resolution failed. Check that the
  GameObject names under `ModelRoot` match the GLB node names (= the bone names in extras.mmd = the PMX bone names).
- **Zero rigid bodies/joints, with a warning** → that GLB has no `extras.mmd` (an old exporter, or `--no-extras`).
- **Physics bones are stuck in the rest pose from the first frame of playback** → the AnimationClip has curves on
  the physics bones. This engine writes back in `LateUpdate`, so it normally wins, but it will conflict with any
  other script that writes Transforms.
- **A flood of NaN errors** → the physics diverged. The NaN guard in `LateUpdate` issues a `LogError` with the bone
  name only the first time and stops writing back. Making `FixedTimeStep` smaller or increasing `SubSteps` sometimes helps.

## Known limitations

- **SoftBody is not wired into the pipeline.** `Core/SoftBody.cs` is a mass-spring (PBD) part that works on its own,
  but `PhysicsWorld` neither holds nor updates it (zero references), and `PmxPhysicsBuilder` does not create it.
  `PmxReader` reads PMX 2.1 SoftBody records into `PmxPhysicsData.SoftBodies`, but nothing consumes them.
  To use it you have to call `SoftBody.Step(dt)` yourself. Collision with rigid bodies and self-collision are not
  implemented (`Group` / `CollisionMask` are declared only), anchors are a one-way projection with no reaction on
  the rigid body, clusters / AeroModel / `DF` / `MT` are unused, and gravity is its own field, not linked to `PhysicsWorld`.
  Why it is not wired: MMD itself does not support PMX 2.1, so real models hardly exist
  (every test model at hand is PMX 2.0, which has no SoftBody section at all). It is outside the scope of fidelity verification.
- **On long chains (physics bones with many segments) the solver iterations do not reach the end, and the distance
  to the parent stretches and shrinks.** Gauss-Seidel propagates information by only one joint per iteration, so on
  a chain with more segments than the iteration count (`SolverIterations` = 10), the constraint at the root does not
  reach the tip. Measured (Model M's tail = 13 segments, a 233-second dance, effective step 1/120): maximum chain
  ratio 3.16× (mainly the waist belt). The per-window trend is not monotonic, so it is a transient slack rather than
  a ratchet that accumulates error. Coarsening the effective step to 1/30 opens "tail 3" up to 5.19×.
  The mitigation is `PhysicsWorld.JointVelocityIterations` (default 0 = exactly the same as before).
  It has a cost, so the default has not been changed → see "Trade-off between solver iterations and pass-through".
- Motors for ConeTwist / Slider / Hinge are not supported (the specification itself says "provisional support").
- Jitter at rest is larger than in MMD (see "Jitter at rest" above; unresolved).
- The numbers do not match Bullet 2.75 exactly; the goal is behavioral compatibility.

### Trade-off between solver iterations and pass-through

`JointVelocityIterations` is "the number of extra passes over the joints alone in the velocity solve"
(contacts stay at `SolverIterations`, because raising the contact iterations makes the sway during idle sections worse).
It was introduced in the UE5 port as a countermeasure for a breakdown in which a 13-segment tail kept stretching,
and was brought back here.

The slack in the chain does disappear, but **hair sinks further into the body**. Because the joints are solved
30 more times at the end, they push back the contact impulses. Measured:

| `JointVelocityIterations` | Max chain ratio (Model M, 233 s) | Deep-penetration (> 0.5) events (Model A, 7001 f) | Angle difference in quiet sections, median |
|---:|---:|---:|---:|
| 0 (default, as before) | 3.16 | **0** | 19.84° |
| 12 | 1.26 | 15 | 19.48° |
| 15 | 1.19 | 102 | 20.76° |
| 20 | 1.12 | 277 | 19.35° |
| 40 | 1.07 | 643 | 21.34° |

MMD's own deep penetrations (geometric) number 66 on the same denominator, so up to 12 there are fewer than in MMD,
and at 20 and above there are more. The median of the `bonecheck` 12-window ratio goes 0.9867 → 1.0033 (at 40),
which is actually closer to 1.0, so the direction is **the fidelity metric improves while collisions get worse**.

`JointMaxCorrectionVel` (the cap on the position-correction velocity) was essential on the UE5 side, but it has
no effect here (1.07 → 1.09 at 40+30). There, the error accumulated monotonically and the correction stayed pinned
at the cap; this engine does not enter that state.

**The default stays 0 (exactly the same as before).** The policy is not to move a default on the measurement of a
single model (there is a real case where a recommended value decided on one model was overturned on re-checking).
When a model with a long chain actually suffers, raise it from around 12 while looking at the table above.

## Verification (how to run the harness)

`tools` contains a **Unity-independent verification harness** built on a minimal shim of UnityEngine.

```bash
cd tools/compilecheck
dotnet run -c Release
```

- Every `.csproj` is built with `<LangVersion>9.0</LangVersion>` (the same as Unity = C# 9), so if a C# 10+ feature
  slips in, **the build fails already at the harness**.
- Prepare the Model A model/CSV yourself (see "Required external data"). **If they are not specified, the items
  that depend on Model A are SKIPped** and only the Unity-independent items run (it does not fail).
- Each `tools/<name>/` is a **diagnostic tool**. Run them individually with `cd <name> && dotnet run -c Release`.

| Tool | Purpose | Needs PMX |
|---|---|---|
| `compilecheck` | C# 9 compile check + synthetic scenarios | No |
| `chainbug` | Minimal reproduction with a synthetic chain (sweeps of step / mass distribution) | No |
| `restsim` | Skirt penetration at rest (gravity only) | **Yes** |
| `bonecheck` | Tilt comparison against the MMD bake CSV (the core of fidelity) | **Yes** |
| `hairfid` | Frame-by-frame comparison of hair against MMD | **Yes** |
| `perf` | Per-phase profile | No |
| `chainstab` | Whether a chain of physics bones stretches and shrinks (distance to the parent as a ratio of the bind length) | **Yes** |

> ⚠ `testdata/modelA.pmx` is not included in the repository (to avoid redistribution). Without it,
> `restsim` / `bonecheck` / `hairfid` / `chainstab` report `[SKIP]`.
> Pointing `MMD_TEST_PMX` at a model you have lets you run the numerical fidelity regression (see "Required external data").
