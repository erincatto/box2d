# Known Limitations {#known-limitations}

Box2D makes trade-offs for performance and stability. The behaviors on this page are known and
intentional. Many problems can be fixed by adjusting the setup. Those are covered in
[Best Practices](@ref best-practices).

## Symptom index

| Symptom | See |
| --- | --- |
| Fast bodies pass through each other | [Tunneling between dynamic bodies](@ref tunneling) |
| Fast rotation clips | [Approximate continuous collision](@ref approximate-ccd) |
| Joint separation from collision | [Approximate continuous collision](@ref approximate-ccd) |
| Shapes overlap slightly while resting | [Resting overlap](@ref resting-overlap) |
| Joints stretch, sag, or flex | [Soft joints and mass ratios](@ref soft-joints) |
| A heavy body makes a joint rig jitter or explode | [Soft joints and mass ratios](@ref soft-joints) |
| Bounces are smaller or less consistent than expected | [Approximate restitution](@ref approximate-restitution) |
| A projectile doesn't follow an exact parabola | [Integration accuracy](@ref integration-accuracy) |
| A begin touch event arrives a step late or has zero impulse | [Contact event timing](@ref contact-event-timing) |
| A sensor misses a fast object | [Sensors are not swept](@ref sensors-not-swept) |
| Shapes pass through a chain from one side | [Chains are one-sided](@ref one-sided-chains) |
| A thin polygon or short capsule is not created | [Minimum shape size](@ref minimum-shape-size) |
| A kinematic body passes through static bodies | [Kinematic bodies don't collide with static bodies](@ref kinematic-static) |
| A pile of bodies never falls asleep | [Sleep and waking](@ref sleep-and-waking) |
| A ragdoll jitters or crawls on the ground | [Ragdolls](@ref ragdolls) |
| A snapshot is too large to send over the network | [Snapshots cover the whole world](@ref snapshot-limits) |
| A body is pushed out the wrong side of a wall | [Resting overlap](@ref resting-overlap) |
| Stacks sag at a low frame rate | [Time step](@ref time-step) |
| A shape cast reports a hit at zero distance | [Shape casts that start touching](@ref shape-cast-start) |
| Bodies with many shapes or joints are slow | [Performance](@ref performance-practice) |
| Character movers pass through each other | [Geometric movers don't collide with each other](@ref mover-collision) |
| Cargo drifts on a rotating platform | [Contact recycling drifts on slowly rotating platforms](@ref recycling-drift) |
| Shapes snag on seams in flat ground | [Terrain and level geometry](@ref terrain) |
| Everything looks slow and floaty | [Units and scale](@ref units-and-scale) |
| A body stays asleep after you move it or change a joint | [Sleep and waking](@ref sleep-and-waking) |
| The simulation is slow | [Performance](@ref performance-practice) |

## Tunneling between dynamic bodies {#tunneling}

Continuous collision prevents dynamic bodies from tunneling through static bodies. It is not used
between two dynamic bodies because it is too expensive to do for every pair. A small, fast dynamic
body can pass through another dynamic body in a single step.

Mark the fast bodies that matter as bullets. Bullets use continuous collision against all body
types, but _not against other bullets_. Use bullets sparingly.

Bullets are not a general fix for tunneling. They cost a time of impact computation against every
nearby body, so many bullets make the step slow. A bullet only stops at its first impact and loses
the rest of its motion for that step, so it can look like it hits an invisible wall. Two bullets can
still pass through each other. Before reaching for bullets, try making the thin shapes thicker,
lowering `b2WorldDef::maximumLinearSpeed`, or using a smaller time step. For gunfire and other
projectiles that only need a hit result, a ray cast or shape cast is cheaper and more reliable. You
can simulate a traveling bullet with multiple ray casts following a parabola with a straight segment
for each time step in your game code.

See also: [Bullets](@ref bullets).

## Approximate continuous collision {#approximate-ccd}

Continuous collision does not account for joints. A fast body attached to a joint may stretch
the joint for a few steps before it recovers. This is commonly seen in fast vehicles that use rigid
bodies for wheels. The wheel may hit a curb at high speed while the chassis continues. For fast
vehicles it is better to use a ray cast suspension to simulate wheels.

![Stretched Wheel Joint](images/joint_stretch.svg)

Continuous collision is not exact. The main goal of continuous collision is to prevent tunneling and
clipping may still happen. Clipping can happen when a fast rotating body rotates through a static
shape in one time step.

![Thin Spinning Shape](images/tunneling_spin.svg)

## Resting overlap {#resting-overlap}

Resting shapes may overlap slightly due to the soft constraint system. This is a stability
trade-off. You can make contacts stiffer by using a smaller time step and more sub-steps. If you
try that then you can increase `b2WorldDef::contactHertz` to reduce the softness.

Deeper overlap is pushed apart at a limited speed, set by `b2WorldDef::contactSpeed`, so bodies
that start out overlapping separate over several steps instead of exploding. In large stacks some
overlap can persist, because the weight has to pass down through every contact and the solver
converges slowly. More sub-steps help. You should normally not need to tune the contact softness
settings in `b2WorldDef`. If overlap recovers too slowly, a lower `contactDampingRatio` resolves it
faster at the cost of a more energetic push.

Deep overlap is resolved along the shortest way out. If a body starts more than halfway through a
thin wall, it is pushed out the far side. Check the spot with `b2World_OverlapShape()` before you
create a body there. To drag a body, use a motor joint instead of setting its position or velocity
every step.

![Pushed Out the Far Side](images/far_side_push.svg)

## Soft joints and mass ratios {#soft-joints}

Box2D solves constraints with an approximate iterative method and uses soft constraints for
robustness. Joints and contacts are not perfectly rigid. Long chains sag, weld joints flex, and
contacts can compress under heavy loads.

Extreme mass ratios make this worse. A heavy body hanging from light bodies stretches the joints
between them, and several joints holding a heavy body can fight each other until the rig becomes
unstable. The bad case is a heavy body supported by light bodies, and the reverse is fine. Contacts
have the same problem, so a heavy box on a light box compresses it. Keep the mass ratio between
connected bodies below about 10 to 1.

![Mass Ratio](images/mass_ratio.svg)

![Light Pelvis Supporting a Ragdoll](images/ragdoll_light_support.svg){html: width=50%}

What helps:

- More sub-steps make joints stiffer.
- If you use more sub-steps and a small time step you can safely increase
  `b2JointDef::constraintHertz` to make a joint stiffer.
- Shapes on the same body are perfectly rigid, so use a compound body instead of weld joints where
  you can.
- For an unstable rig, lower `b2JointDef::constraintHertz` to around 30.

See also: [Compound bodies](@ref compound-bodies), [Joints](@ref joint-practice).

## Approximate restitution {#approximate-restitution}

Restitution works well for a single contact. When a shape has several contacts, such as a box
landing on a resting box, Box2D solves them in sequence and the bounce is approximate. A box may
bounce less off a resting box than off the ground.

![Bounce Off a Resting Box](images/restitution.svg)

Collisions slower than `b2WorldDef::restitutionThreshold` (1 meter per second by default) don't
bounce at all. This prevents jitter in resting contact.

More restitution iterations, set with `b2WorldDef::restitutionIterations`, can improve accuracy.
Note that the default restitution is zero, so set it on the shape material if you want a bounce.

Restitution is applied in a separate pass after the main solver. This pass has some limits:

- Contacts without restitution are skipped. When a bouncy box lands on a box with zero
  restitution resting on the ground, the contact between the bottom box and the ground is not part
  of the pass. The bounce pushes the bottom box down instead of reflecting off the ground, so the
  top box bounces less. Giving the bottom box restitution brings that contact into the pass.
  `b2WorldDef::enableRestitutionPropagation` includes every contact in the pass whatever its
  restitution. It is experimental and expensive.
- Joints are not part of the pass. A bounce can pull against a joint and the joint removes
  part of it on the next step. A body attached to a joint bounces less than a free body.
- Bounces lose energy in most cases. Box2D never adds energy with restitution, so a restitution of
  one does not give a perfectly elastic bounce in a pile or a chain of bodies. Expect bounces to
  fade.

See also: [Restitution](@ref restitution).

## Integration accuracy {#integration-accuracy}

Box2D integrates motion with the [semi-implicit Euler
method](https://en.wikipedia.org/wiki/Semi-implicit_Euler_method). It is fast and stable, but only
first-order accurate. A thrown body doesn't follow the exact parabola you would compute by hand, so
don't use an analytic formula to predict where the simulation will land. Simulate the trajectory with
the same time step instead.

![Integration Accuracy](images/integration.svg)

## Contact event timing {#contact-event-timing}

Contacts are updated at the beginning of each step, before bodies move. This keeps objects from
sinking into each other. A contact begins touching when its shapes come within a small speculative
distance, so slow shapes report begin touch about when they meet. A fast shape can go from out of
range to impact within a single step, and then its begin touch event arrives after the next step.

![Contact Event Timing](images/contact_timing.svg)

Begin touch events are also recorded before the solver runs, so they carry no impulses. Use hit
events for impacts, or read `b2Shape_GetContactData()` after the step.

Sensor events work differently. Sensors are processed at the end of the step, so their events have
no delay.

See also: [Contact events](@ref contact-events), [Events](@ref events-practice).

## Sensors are not swept {#sensors-not-swept}

Sensors test overlap at the end of each step and the sensor itself doesn't sweep. Continuous
collision does sweep fast shapes against static sensors, and bullets against sensors on any body
that isn't a bullet, so a fast shape passing through still gets a begin event. Both shapes need
sensor events enabled.

A fast moving sensor can skip over a shape without an event, as can a sensor on a kinematic or
dynamic body visited by a fast shape that isn't a bullet. A thin sensor can also miss a shape that
moves too slowly to engage continuous collision.

![Sensor Misses](images/sensor_skip.svg)

Generally better to use a ray cast or shape cast instead of a fast sensor. You can march a query
along a path looking for hits. If both objects are moving fast then you will need to put the motion
into a relative frame.

See also: [Sensors](@ref sensors).

## Chains are one-sided {#one-sided-chains}

Chain shapes collide on one side only. This is what lets them remove ghost collisions. Smooth
collision needs to know which side to push a shape toward, and with two sides there is no robust way
to decide this where segments meet. Shapes coming
from the back side pass through, and ray casts and shape casts from the back side miss. Placing two
chains back to back does not make a reliable two-sided wall.

![One-Sided Chain](images/one_sided_chain.svg)

For two-sided collision, use segment shapes and accept the ghost collisions, or use polygons.

See also: [Chain shapes](@ref chain-shapes).

## Minimum shape size {#minimum-shape-size}

Box2D needs shapes larger than its tolerances.

`b2ComputeHull()` welds points that are very close and removes points that are nearly collinear.
A polygon thinner than about a centimeter collapses and the hull comes back empty. Use
`b2MakeBox()` for thin boxes, since it doesn't build a hull. Better still, make thin objects
thicker. A capsule whose centers are closer than the linear slop is rejected and
`b2CreateCapsuleShape()` returns a null shape id. Use a circle instead.

In meters, keep moving shapes larger than a centimeter. If you changed the length units, these
limits scale with them.

See also: [Polygons](@ref polygons).

## Kinematic bodies don't collide with static bodies {#kinematic-static}

Kinematic bodies don't collide with static bodies or other kinematic bodies, and generate no contact
events with them. A kinematic body has infinite mass, so nothing could push it back. If a moving
platform or enemy must be stopped by walls, use a dynamic body, perhaps driven by a motor joint, or
use a shape cast to find the walls yourself.

See also: [Body type](@ref body-types).

## Geometric movers don't collide with each other {#mover-collision}

The geometric character mover is not part of the simulation world. It doesn't collide with other
movers and generates no contact or sensor events. Handle character versus character yourself, for
example by keeping the movers in your own dynamic tree and querying it. If you need full physical
interaction, use the dynamic mover, which is a rigid body.

See also: [Character Mover](@ref character).

## Snapshots cover the whole world {#snapshot-limits}

A snapshot always captures the whole world. You can't snapshot part of it. A snapshot of a large
world is large and takes time to make, so sending one over the network is only practical for small
worlds.

Rollback with snapshots is deterministic only if your game code is deterministic too. Restoring a
snapshot can remove bodies your game still refers to and bring back bodies it no longer tracks. Check
ids with `b2Body_IsValid()` after a restore and rebuild your own mappings.

Partial rollback isn't possible with warm starting and other caches. Restoring a single body would
leave the contacts it made since the snapshot hanging and change the solve order.

See also: [Snapshots](@ref snapshots).

## Shape casts that start touching {#shape-cast-start}

A shape cast that starts touching another shape, or very close to it, reports a hit at fraction zero
in every direction, even when moving away. A character built on raw shape casts then looks stuck.
The [character mover](@ref character) handles this case.

![Shape Cast Starting in Contact](images/shape_cast_start.svg)

## Contact recycling drifts on slowly rotating platforms {#recycling-drift}

Dynamic bodies stacked on a large rotating platform can drift. One example is crates on the deck
of a ship. You can prevent this by disabling recycling on the platform.

```c
platformBodyDef.enableContactRecycling = false;
```

See also: [Contact recycling](@ref contact-recycling).
