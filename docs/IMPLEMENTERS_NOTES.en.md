# What we learned reproducing MMD physics (a summary for implementers)

[日本語](IMPLEMENTERS_NOTES.md) | **English**

> This file is an English translation. If it ever disagrees with the Japanese original
> ([IMPLEMENTERS_NOTES.md](IMPLEMENTERS_NOTES.md)), the Japanese original takes precedence.

A short summary, for people trying to reproduce MMD (PMX) physics in their own engine, of what was
measured and confirmed in this repository. The evidence and history are in [DESIGN.md](DESIGN.md) and
[NORTH_STAR.md](../NORTH_STAR.md) (both Japanese). DESIGN.md is a dated working log, in which later entries
override earlier ones. Where this summary disagrees with it, the newer entry in DESIGN.md takes precedence.

> Only a limited set of models was used for verification. The numbers here are measurements on specific
> models, not a guarantee for MMD models in general. Matching the behavior is a goal, not a guarantee.

---

## 1. Reading the data

**1-1. The Euler angle order is YXZ**
Rigid body and joint rotations in PMX are in YXZ order (R = Ry·Rx·Rz), the same form as Bullet's
`btQuaternion(yaw, pitch, roll)`. Reading them as ZYX misorients bodies that have compound rotations
(on 402 hair capsules, the median orientation error went from 2.3° to 0.0°).

**1-2. In the 16-bit "non-collision group" field, a set bit means the bodies collide**
Contrary to the field's name, bit = 1 means "collides with that group". As with Bullet's collision filter,
the test is made in both directions: `(1<<A.group & B.mask) && (1<<B.group & A.mask)`.

**1-3. "Free" and "locked" angular limits**
An axis whose lower limit is greater than its upper limit is unlimited. An axis whose lower and upper limits
are both 0 is locked (no degree of freedom).

**1-4. Physics mode 2 (physics + bone position alignment) is a specification of the write-back side**
The rigid body is simulated dynamically as usual; only when writing back to the bone is the position rebuilt
from the chain of parent bones (the rotation stays as physics produced it). If the rigid body itself is pinned,
it also loses the translational velocity that carries centrifugal force in a turn, and the hair collapses toward the axis.

**1-5. Friction coefficients are combined by multiplication**
The contact friction made from the coefficients f0 and f1 of two bodies was the product `f0·f1` in PMX Editor
as well (the same as Bullet 2.75). This was checked by observing whether a box on a tilted plate slides, for
three pairs of coefficients (only the product fits all three pairs, with a maximum error of 0.3%).

## 2. Time and coordinates

**2-1. The physics step is 1/60 second**
The assumption "30 fps, one physics step per drawn frame" was wrong. On the reference side (PMX Editor) we
measured a step of 1/60 second, an effective 60 Hz, and gravity 98.1. The finer the step, the closer the skirt
behavior came to the reference (median of the 12-window ratio: 1.133 at 1/30, 1.030 at 1/60, 0.978 at 1/120).

**2-2. When a 30 fps motion is used with a finer step, interpolate the bones' target poses evenly within the frame**
If the target is instead reached in the first internal step, without interpolation, the result changes a lot
even at the same effective step (a difference of 1.233 versus 1.030 in the 12-window ratio).

**2-3. Axis directions when going through glTF**
mmd2gltf (PMX → glTF) and UniGLTF (glTF → Unity) both flip Z, so the two cancel out and the bones on the Unity
side keep their PMX coordinate values. glTFast flips X, which does not cancel, and the skeleton ends up rotated
180° about the Y axis. Adding a third flip at the boundary makes it a mirror image: the hair comes out in front
and goes through the body.

## 3. Where to match Bullet 2.75

**3-1. Check default values in the 2.75 source**
The defaults differ from later versions of Bullet. In 2.75, Split Impulse is disabled by default, `m_erp` = 0.2,
`m_erp2` = 0.1, and the iteration count is 10 (in later versions Split Impulse is enabled by default).
Taking a feature that exists only in later versions as the 2.75 specification leads to errors.

**3-2. Solve springs as solver rows**
Bullet 2.75's 6DOF spring converts the spring force into "a target velocity and maximum force of a limit motor"
and solves it as a row inside the solver iterations. This is structurally different from applying the spring
impulse directly from outside (explicitly), and as of 2026-08 it was the largest implementation difference that remained. The explicit method always diverges when `k·dt²/m > 1` (real models exist with a spring constant of
100000 and a mass of 0.01). Note that the 6DOF spring has no viscous term.

**3-3. Capsule inertia is the approximation "the box that bounds the spheres at both ends"**
Bullet's `btCapsuleShape` uses this approximation rather than a physically exact formula. With the exact
cylinder + hemispheres formula, the inertia about the transverse axes becomes less than half, and capsule
bodies such as hair rotate too readily.

**3-4. Damping is `pow(1 - d, dt)` per second, and its range is 0 to 1**
Capping it at 0.999 turned out to be a cause of row-level mismatch with the reference.
22 of 43 models had damping values affected by that cap.

**3-5. Make the order in which contacts are solved deterministic**
If the set of contacts is solved in the enumeration order of a dictionary, adding or removing unrelated bodies
changes the order and the result fluctuates (Gauss-Seidel depends on order). Contacts are now sorted by
ascending pair of body indices before solving.

## 4. Startup and per-frame processing

**4-1. When physics starts, place every rigid body at "the bind pose computed from its parents"**
Every body, dynamic ones included, is placed at the pose computed from the bone's parent chain, and velocities
and accumulated contact impulses are cleared (the equivalent of MMD's physics reset). Without this, when the legs
are bent in the first frame, the skirt is left behind at the bind position and settles into an equilibrium while
still sunk into the legs. A longer warm-up does not resolve it.
Placing the poses of an already-baked physics result on all bodies at once diverged (a skirt is connected all the
way round into a loop by lateral joints, so a tiny error over-constrains it).

**4-2. Write back to the bones after the animation**
If the animation has keys on the physics bones, the physics result is overwritten every frame and becomes
invisible (this happens even with only constant rest-pose keys). Body bones (mode 0) are not written back.

**4-3. Run the physics step after the animation is final, too**
Stepping first means physics sees "legs that are one step old", and in fast motion the skirt passes through
the legs more easily.

## 5. What to match against

**5-1. The target is PMX Editor's physics bake, with its correction turned off**
MMD itself has no function for baking physics, so no reference can be taken from it. PMX Editor's output follows
a completely different trajectory from the frame after the first one, depending on whether the correction is on.
The correction is not a post-process that rewrites the baked result; it feeds back into the physics of the next
frame. With the correction on, the swing is about three times larger.
Solver fidelity is judged against the output with the correction off.

**5-2. Only for the fine sway at rest, do not follow the reference**
PMX Editor's skirt at rest sways about ten times more than plain Bullet. This was found to be noise from the
back-and-forth of the correction, so for this one area plain Bullet and visual inspection are taken as correct.

**5-3. "Coming to a stop" is not the right answer**
The reference sways too. A metric in which smaller residual velocity is better is implicitly comparing against
zero, and reports "improvement" even when the result is quieter than the reference. Changes are accepted or
rejected on metrics that can be expressed as a ratio to the reference (1.00 is the right answer).

**5-4. Matching output does not mean the reason is right**
While friction was being combined by geometric mean, the output matched the reference. In fact this engine
slid more than it should at the same friction coefficient, and doubling the coefficient was merely cancelling that out.

**5-5. Do not decide on a method from a single model**
After a long period of verifying on one model, four defects in features that model happened not to use (springs,
mode 2, compound rotations and so on) had all been overlooked. Solving springs as solver rows was also abandoned
once as "no effect", on a model that does not use springs.

## 6. Where this engine deliberately differs from Bullet

These are places left different because following the Bullet 2.75 implementation makes the output worse or
makes it diverge. The table below was checked against the default values in the code as of 2026-12. The history
is in the "two-layer classification" section of DESIGN.md.

| Item | This engine | Bullet 2.75 |
|---|---|---|
| Order of solving within one iteration | contacts → joints | joints → contacts |
| Allowed penetration | 0.005 | 0 |
| Discarding contact points that have slid and gone stale | yes | no |
| Cap on a joint's position-correction velocity | 10 | none |
| Rows where a joint's lever arm has grown abnormally long | arm dropped to the shorter side (arm-length ratio above 5) | none |

## 7. Unresolved

- On a long chain with more segments than the solver iteration count (10), the distance to the parent
  temporarily stretches and shrinks. Extra iterations over the joints alone settle it, but hair then sinks
  further into the body.
- The README states that "the fine sway at rest is larger than in MMD".
- Motors for ConeTwist / Slider / Hinge, and SoftBody, are not supported.

## 8. Relationship to the standard glTF extensions

A rigid-body physics extension for glTF, `KHR_physics_rigid_bodies`, has been proposed (not yet ratified as
of late 2026). What an extension of this kind defines is **how rigid bodies and joints are written as data**;
**how they are solved** is left to the engine. With the same data, a different way of solving gives different motion.

mmd2gltf keeps the original PMX values as they are in `extras.mmd`, and this engine is bundled with each
importer, so that the data and the solver travel together. Because the original values are kept, converting
them into the form of a standard extension remains possible later.
