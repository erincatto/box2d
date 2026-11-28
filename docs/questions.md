# FAQ

## What is Box2D?

Box2D is a feature rich 2D rigid body physics engine, written in C17 by Erin Catto. It has been used
in many games and in many game engines.

Box2D uses the [MIT license](https://en.wikipedia.org/wiki/MIT_License) and can be used free of
charge. Credit should be included if possible. Support is
[appreciated](https://github.com/sponsors/erincatto). You may use the Box2D
[logo](https://box2d.org/images/logo.svg).

## Platforms support

Box2D is developed using C. Ports and bindings are likely available for most languages and
platforms.

Erin Catto maintains the C version, but provides no support for other languages. Other languages are
supported by the community and possibly by the authors of those ports.

## Who makes it?

Erin Catto is the creator and sole contributor of the C version of Box2D, with various others
supporting the ports. Box2D is an open source project, and accepts community feedback.

## How do I get help?

You should read the documentation and the rest of this FAQ first. Also, you should study the
examples included in the source distribution. Then you can visit the
[Discord](https://discord.gg/NKYgCBP) to ask any remaining questions.

Please do not message or email Erin Catto directly for support. It is best to ask questions on the
Discord server so that everyone can benefit from the discussion.

## Documentation

### Why isn't a feature documented?

If you grab the latest code from the git main branch you will likely find features that are not
documented in the manual. New features are added to the manual after they are mature and a new point
release is imminent. However, all major features added to Box2D are accompanied by example code in
the samples application to test the feature and show the intended usage.

## Prerequisites

### Programming

You should have a working knowledge of C before you use Box2D. You should understand functions,
structures, and pointers. There are plenty of resources on the web for learning C. You should also
understand your development environment: compilation, linking, and debugging.

### Math and physics

You should have a basic knowledge of rigid bodies, force, torque, and impulses. If you come across a
math or physics concept you don't understand, please read about it on Wikipedia. Visit this
[page](http://box2d.org/publications/) if you want a deeper knowledge of the algorithms used in
Box2D.

## API

### What units does Box2D use?

Box2D is tuned for meters-kilograms-seconds (MKS). This is recommended as the units for your game.
However, you may use different units if you are careful.

### How do I convert pixels to meters?

Suppose you have a sprite for a character that is 100x100 pixels. You decide to use a scaling factor
that is 0.01. This will make the character physics box 1m x 1m. So go make a physics box that is
1x1. Now suppose the character starts out at pixel coordinate (345,679). So position the physics box
at (3.45,6.79). Now simulate the physics world. Suppose the character physics box moves to
(2.31,4.98), so move your character sprite to pixel coordinates (231,498).

Now the only tricky part is choosing a scaling factor. This really depends on your game. You should
try to get your moving objects in the range 0.1 - 10 meters, with 1 meter being the sweet spot.

This [repo](https://github.com/erincatto/box2d-raylib) shows how to convert meters to pixels.

### Why don't you use this awesome language?

Box2D is designed to be portable and easy to wrap with other languages, so I decided to use C17. I
used C17 to get support for atomics. But that didn't work out because MSVC is behind.

### Can I use Box2D in a DLL?

Yes. See the CMake option `BUILD_SHARED_LIBS`.

### Is there an infinite ground plane?

No. Use a chain shape or a large static box. Split very long ground across several bodies. See
[Units and scale](@ref units-and-scale).

### Can I add other shape types?

Box2D has circles, capsules, segments, polygons, and chains, and there are no plans for more.
Approximate other shapes, such as an ellipse, with a polygon, a rounded polygon, or several shapes on one body.

### How many worlds can I create?

Up to `B2_MAX_WORLDS`, which is 128 by default. It is a compile-time constant, so define it when building the library to change it.

### Is Box2D thread-safe?

No. Box2D will likely never be thread-safe. Box2D has a large API and trying to make such an API
thread-safe would have a large performance and complexity impact. However, you can call read only
functions from multiple threads. For example, all the [spatial query](@ref spatial) functions are
read only.

## Build issues

### Why doesn't my code compile and/or link?

There are many reasons why a build can go bad. Here are a few that have come up:

* Using old Box2D headers with new code
* Not linking the Box2D library with your application
* Using old project files that don't include some new source files

### Can I compile Box2D as C++?

No. Box2D is written in C17 and must be compiled with a C compiler. The headers work in C++, so
build the library as C and link it to your C++ code.

## Rendering

### What are Box2D's rendering capabilities?

Box2D is only a physics engine. How you draw stuff is up to you.

### But the samples application draws stuff

Visualization is very important for debugging collision and physics. I wrote the samples application
to help me test Box2D and give you examples of how to use Box2D. The samples are not part of the
Box2D library.

### How do I draw shapes?

Implement the `b2DebugDraw` interface and call `b2World_Draw()`.

## Accuracy

Box2D uses approximate methods for a few reasons.

* Performance
* Some differential equations don't have exact solutions
* Some constraints cannot be determined uniquely

What this means is that constraints are not perfectly rigid and sometimes you will see some bounce
even when the restitution is zero. Box2D uses
[Gauss-Seidel](https://en.wikipedia.org/wiki/Gauss%E2%80%93Seidel_method) to approximately solve
constraints. Box2D also uses [Semi-implicit
Euler](https://en.wikipedia.org/wiki/Semi-implicit_Euler_method) to approximately solve the
differential equations. Box2D also does not have exact collision. There is no continuous collision
between dynamic shapes (bullets approximate this). Slow moving shapes may have small overlap for a
few time steps. In extreme stacking scenarios, shapes may have sustained overlap.

## Making games

### Worms clones

Making a worms clone requires arbitrarily destructible terrain. This is beyond the scope of Box2D,
so you will have to figure out how to do this on your own.

### Tile based environment

Using many boxes for your terrain may not work well because box-like characters can get snagged on
internal corners. Box2D provides chain shapes for smooth collision, see `b2ChainDef`. In general you
should avoid using a rectangular character because collision tolerances will still lead to
undesirable snagging. Box2D provides capsules and rounded polygons that may work better for
characters. See the character mover samples for guidance. Also consider using `b2ComputeChains()` to
convert tiles to optimized chain shapes automatically.

### Asteroid type coordinate systems

Box2D does not have any support for coordinate frame wrapping. You would likely need to customize
Box2D for this purpose. You may need to use a different broad-phase for this to work.

## Determinism

### Is Box2D deterministic?

For the same input Box2D will reproduce any simulation. Box2D does not use any random numbers nor
base any computation on random events (such as timers).

Box2D is also deterministic under multithreading. A simulation using two threads will give the same
result as eight threads.

Box2D has cross-platform determinism as of version 3.1. This is heavily tested and a first class
feature of Box2D. This assumes precision is not mixed (single versus double precision).

Some developers want rollback determinism. You can achieve this using the [snapshot](@ref snapshot)
system. Your game code must be deterministic too. See [Known Limitations](@ref snapshot-limits).

### What breaks determinism?

Cross-platform determinism holds when:

* Every platform runs the same Box2D version and game code, and makes the same calls in the same order.
* Box2D is built without fast-math and without fused multiply-add. The Box2D CMake build sets
  `-ffp-contract=off` for GCC and Clang. If you compile Box2D in your own build system, set it
  yourself.
* Simulation inputs are computed with Box2D's math functions, such as `b2MakeRot()` and `b2Atan2()`.
  The standard `sinf`, `cosf` and `atan2f` give different results on different platforms.

Determinism is brittle. A compiler upgrade or a small code change can break it. Test it regularly by
comparing `b2World_GetStateHash()` across your platforms.

### Can I do lockstep multiplayer?

Sending only inputs works if you don't support joining a game in progress. Every input has to reach every client and be applied at the same step, which adds latency. Joining in progress and client prediction need [snapshots](@ref snapshot) and rollback.
