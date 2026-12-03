# World {#world}

The Box2D world contains the bodies and joints. It manages all aspects of the simulation and allows
for asynchronous queries (like AABB queries and ray-casts). Many of your interactions with Box2D
will be with a world object, using `b2WorldId`.

## World definition

Worlds are created using a *definition* structure. This is a temporary structure that you can use to
configure options for world creation. You **must** initialize the world definition using
`b2DefaultWorldDef()`.

```c
b2WorldDef worldDef = b2DefaultWorldDef();
```

The world definition has lots of options, but for most you will use the defaults. You may want to
set the gravity:

```c
worldDef.gravity = (b2Vec2){0.0f, -10.0f};
```

If your game doesn't need sleep, you can get a performance boost by completely disabling sleep:

```c
worldDef.enableSleep = false;
```

You can also enable multithreading to improve performance:

```c
worldDef.workerCount = 4;
```

Multithreading is not required but it can improve performance substantially. Read more [here](@ref multi).

## World lifetime

Creating a world is done using a world definition.

```c
b2WorldId myWorldId = b2CreateWorld(&worldDef);

// ... do stuff ...

b2DestroyWorld(myWorldId);

// Nullify id for safety
myWorldId = b2_nullWorldId;
```

You can create up to 128 worlds. These worlds do not interact and may be simulated in parallel.

When you destroy a world, every body, shape, and joint is also destroyed. This is much faster than
destroying individual objects.

## Stepping the world {#world-step}

The world is used to drive the simulation. You specify a time step and a sub-step count. For
example:

```c
float timeStep = 1.0f / 60.f;
int32_t subSteps = 4;
b2World_Step(myWorldId, timeStep, subSteps);
```

After the time step you can examine your bodies and joints for information. Most likely you will
grab the position off the bodies so that you can update your game objects and render them. Or more
optimally, you will use `b2World_GetBodyEvents()`.

You can perform the time step anywhere in your game loop, but you should be aware of the order of
things. For example, you must create bodies before the time step if you want to get collision
results for the new bodies in that frame.

As I discussed in the [HelloWorld tutorial](@ref hello), you should use a fixed time step. A time
step of 1/60 seconds (60Hz) will usually deliver a high quality simulation. Avoid larger time steps.
Contact stiffness is capped relative to the sub-step rate, so a large time step makes contacts soft.
If your game runs at a lower frame rate, take several steps per frame. See
[Time step](@ref time-step).

The sub-step count is used to increase accuracy. By sub-stepping the solver divides up time into
small increments and the bodies move by a small amount. This allows joints and contacts to respond
with finer detail. The recommended sub-step count is 4. However, increasing the sub-step count may
improve accuracy. For example, long joint chains will stretch less with more sub-steps.

The **Joints : Scissor Lift** sample works better with more sub-steps and is
configured to use 8 sub-steps. With a primary time step of 1/60 seconds, the scissor lift is taking
sub-steps at 480Hz!

## Debug drawing {#debug-draw}

You can implement the function pointers in the `b2DebugDraw` struct to get detailed drawing of the
Box2D world. Initialize the struct with `b2DefaultDebugDraw()`. This fills every callback with an
empty function, so you only need to implement the ones you use. It also sets the drawing bounds to
cover the whole world. A zero initialized `b2DebugDraw` draws nothing because its drawing bounds are
empty.

Set the options for what you want to draw, then call `b2World_Draw()` after the world step.

```c
b2DebugDraw debugDraw = b2DefaultDebugDraw();
debugDraw.DrawSolidPolygonFcn = MyDrawSolidPolygon;
debugDraw.DrawSolidCircleFcn = MyDrawSolidCircle;
debugDraw.DrawSolidCapsuleFcn = MyDrawSolidCapsule;
debugDraw.DrawLineFcn = MyDrawLine;
debugDraw.context = myRenderer;
debugDraw.drawJoints = true;

b2World_Draw(myWorldId, &debugDraw);
```

Shape drawing is on by default. Debug draw can also show:

- joints
- broad-phase axis-aligned bounding boxes (AABBs)
- center of mass
- contact points, normals, and forces
- islands and graph coloring

Only shapes that overlap `b2DebugDraw::drawingBounds` are drawn, so you can set the bounds to your
camera view to reduce the cost. The callbacks receive world coordinates. With
[double-precision](@ref large-worlds), positions are double-precision, so shift them into your
camera frame inside the callbacks.

This is the preferred method of drawing the Box2D simulation, rather than accessing the data
directly. The reason is that much of the necessary data is internal and subject to change.

The samples application draws the Box2D world using `b2DebugDraw`.

## Simulation loop

![Simulation Loop](images/simulation_loop.svg)

The Box2D simulation loop can be useful to understand when you process results.

Multithreading is represented in the diagram.

- rectangles are parallel-for work
- rounded rectangles are single-threaded work, but may be in parallel with other work

Let's review each of these stages.

### time step

The game starts the simulation by calling `b2World_Step` supplying the time step.

### find pairs

Box2D flags a portion of the broad-phase collision tree for every shape that has moved. Each step
these portions of the tree are collided to detect new overlaps. New overlaps are recorded for
processing in the next stage. I avoid recording existing overlaps by using a hash table that records
all existing shape pairs. This operation is a parallel-for.

### create contacts

This takes the pair results and creates the internal contact pair structure (`b2Contact`). This
structure is persistent across time steps. It is used for the island graph and holding contact
manifolds. This operation is single-threaded but most of the work is done in `find pairs`.

### rebuild BVH

After the new shape pairs are known the BVH is not considered until later in the time step.
Therefore the BVH for dynamic and kinematic shapes may be optimized. This involves identifying the
part of the collision tree that is stale from refitting and then performing a rebuild of that
sub-tree. This is a single threaded operation that is done concurrently with other work.

### narrow phase

This is where the contact manifolds and points are computed. Each active contact pair is confirmed
as touching or non-touching. If the touching state changes then contact begin and end events are
generated. This is a parallel-for operation.

Notice that contact points are computed at the beginning of the time step, before bodies have moved
and before impulses are known. This is necessary for obtaining good simulation results efficiently.
If contacts were computed at the end of the time step then new contact points would not be known to
the constraint solver and shapes would sink into each other.

The `b2PreSolveCallbackFcn` is called within the parallel-for so it should be efficient and
thread-safe. This is only called for shapes that have `enablePreSolveEvents == true`.

### merge islands

Simulation islands are merged when shapes begin touching. Existing islands that have shapes that
stop touching are flagged as candidates for splitting. This stage is single-threaded.

### split island

A split island task may be generated if:

- there is an island that has shapes that stopped touching
- this island has a body that is moving slow enough to sleep

Splitting an island may result in several new islands being created. Only a single island will be
split per time step because it is expensive. Delaying the split may delay some bodies from sleeping.
This is a single threaded operation that is done concurrently with other work.

### solve constraints

This solves contact and joint constraints and applies restitution. This is a parallel-for with
multiple internal stages.

### update transforms

This stage does several tasks:

- updates body transforms
- updates the body sleeping status
- generates body move events
- generates island splitting candidates
- resets forces and torques
- updates shape bounding boxes
- performs continuous collision between dynamic and static bodies

This stage is parallel-for.

Note that continuous collision does not generate contact events. Instead they are generated the next
time step. However, continuous collision will issue a `b2PreContinuousCallbackFcn` callback.

### hit events

Active contacts are scanned for fast approach velocities and added to a buffer. This considers
contact points that have an impulse. This includes touching contacts and speculative contacts that
generated an impulse (they are confirmed). So you may get hit events for contact points that have a
positive separation. This is a single-threaded operation.

### refit BVH

This updates the BVH for shapes that have moved significantly. This is done by enlarging the shape's
bounding box and all ancestor bounding boxes in the BVH. This is a single-threaded operation.
However, it is done very efficiently by keeping the tree in depth first order, so it is a linear
backwards node walk.

This can result in an inefficient BVH. This is the reason for the `rebuild BVH` stage. Refitting is
faster than rebuilding the BVH but is necessary to ensure the BVH is valid for subsequent queries,
such as ray casts.

### bullets

This is where bullets are processed. Note that this comes after hit events because continuous
collision in Box2D does not generate contact events until the next time step.

### island sleep

When an island goes to sleep the simulation data associated with that island is moved to separate
storage. This keeps the active simulation data contiguous and cache friendly.

### sensors

Sensor overlaps are checked in the final stage. The overlap state reflects the final body transform.
Sensors do not consider sleep so they may react to the user setting a body transform or creating a
sleeping body. This is a parallel-for operation. The cost is roughly proportional to the number of
sensors.

## Determinism {#determinism}

Box2D is designed to be deterministic across thread counts and platforms. I believe this is
important for debugging and game design.

Multithreaded determinism is achieved by basing simulation order on creation order. This includes
bodies, shapes, and joint creation order. Determinism includes results reported to users (events).
These events must be in deterministic order.

Cross-platform determinism is achieved on 64-bit platforms by using compiler flags and by avoiding
non-deterministic library functions.

- precise math is used on MSVC
- floating point contraction is disabled on clang and GCC
- Box2D has custom implementations of atan2, cosine, and sine.

Determinism is on by default and there is no explicit option to disable it. However, you can break
determinism by choosing different compiler flags. Box2D was designed to provide determinism with
minimal cost. So there is no advantage to attempting to disable determinism.

I maintain a unit test for determinism that is run for every pull request. Determinism is easy to
break, so it is important to have regular validation.

> [!note]
> Box2D determinism does not mean your application will be deterministic. Consider using
> similar strategies to make your application deterministic as I have used for Box2D.
