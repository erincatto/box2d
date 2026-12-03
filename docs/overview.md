# Overview

Box2D is a 2D rigid body simulation library for games. Programmers can use it in their games to make
objects move in realistic ways and make the game world more interactive. From the game engine's
point of view, a physics engine is a system for procedural animation.

Box2D also provides many collision routines that can be used even when rigid body simulation is not
used. There are functions for overlap and cast queries. There is also a bounding volume hierarchy
(dynamic tree) that can be used for game specific spatial sorting needs.

Box2D is written in portable C17. Most of the types defined in the engine begin with the b2 prefix.
Hopefully this is sufficient to avoid name clashing with your application.

## Prerequisites {#prerequisites}

In this manual I'll assume you are familiar with basic physics concepts, such as mass, force,
torque, and impulses. If not, please first consult Google search and Wikipedia.

Box2D was created as part of a physics tutorial at the Game Developer Conference. For further reading:

- [Erin Catto's Publications](https://box2d.org/publications/)
- [Erin Catto's Blog Posts](https://box2d.org/posts/)
- Collision Detection in Interactive 3D Environments, Gino van den Bergen, 2004
- Real-Time Collision Detection, Christer Ericson, 2005

Since Box2D is written in C, you should have a working knowledge of C. You should understand functions, structures, and pointers.

> [!important]
> Box2D should not be your first C project. Please learn C programming, compiling,
> linking, and debugging before working with Box2D. There are many resources for this online.

## Scope

This manual covers the majority of the Box2D API. However, not every aspect is covered. Please look
at the Reference section and samples application included with Box2D to learn more.

> [!note]
> This manual applies to the associated release and not necessarily the latest version on
> the main branch.

## Feedback and bugs

Please file bugs and feature requests here: [Box2D
Issues](https://github.com/erincatto/box2d/issues)

You can help to ensure your issue gets fixed if you provide sufficient detail. A [sample](@ref samples_app)
that reproduces the problem is ideal. A [recording](@ref recording) is even better in
some cases.

There is also a [Discord server](https://discord.gg/NKYgCBP) and a
[subreddit](https://reddit.com/r/box2d) for Box2D. You may also use [GitHub
Discussions](https://github.com/erincatto/box2d/discussions).

## Core concepts

Box2D works with several fundamental concepts and objects. I briefly define these objects here and
more details are given later in this document.

### rigid body

A chunk of matter that is so strong that the distance between any two bits of matter on the chunk is
constant. They are hard like a diamond. In the following discussion I use *body* interchangeably
with rigid body.

### shape

A shape binds collision geometry to a body and adds material properties such as density, friction,
and restitution. A shape puts collision geometry into the collision system (broad-phase) so that it
can collide with other shapes.

### contact

A contact tracks the collision state between two shapes. These exist only when the shape bounding
boxes overlap.

### manifold

A contact manifold holds the contact points and normal vector between colliding shapes. Owned by the
contact structure.

### contact recycling

Contact recycling allows the touching bodies to move relative to each other without recomputing the
manifold. This improves performance and stacking stability.

### constraint

A constraint is a physical connection that removes degrees of freedom from bodies. A 2D body has 3
degrees of freedom (two translation coordinates and one rotation coordinate). If I take a body and
pin it to the wall (like a pendulum) I have constrained the body to the wall. At this point the body
can only rotate about the pin, so the constraint has removed 2 degrees of freedom.

### contact constraint

A special constraint designed to prevent penetration of rigid bodies and to simulate friction and
restitution. You do not create contact constraints; they are created automatically by Box2D.

### joint constraint

This is a constraint used to hold two bodies together. Box2D supports several joint types: revolute,
prismatic, distance, and more. Joints may have limits, motors, and/or springs.

### joint frames

Joints are attached to bodies using local joint frames. The frame determines the position and
orientation of the joints within the body.

### joint limit

A joint limit restricts the range of motion of a joint. For example, the human elbow only allows a
certain range of angles.

### joint motor

A joint motor drives the motion of the connected bodies according to the joint's degrees of freedom.
For example, you can use a motor to drive the rotation of an elbow. Motors have a target speed and a
maximum force or torque. The simulation will apply the force or torque required to achieve the
desired speed.

### joint spring

A joint spring has a stiffness and damping. In Box2D spring stiffness is expressed in terms of Hertz
or cycles per second. This lets you configure how quickly a spring reacts regardless of the body
masses. Joint springs also have a damping ratio to let you specify how quickly the spring will come
to rest.

### world

A physics world is a collection of bodies, shapes, joints, and contacts that interact together.
Box2D supports the creation of multiple worlds which are completely independent.

### solver

The physics world has a solver that is used to advance time and to resolve contact and joint
constraints. The Box2D solver is a high performance sequential solver that operates in order N time,
where N is the number of constraints.

### continuous collision

The solver advances bodies in time using discrete time steps. Without intervention this can lead to
tunneling.

![Tunneling Effect](images/tunneling1.svg)

Box2D contains specialized algorithms to deal with tunneling. First, the collision algorithms can
interpolate the motion of two bodies to find the first time of impact (TOI). Second, speculative
collision is used to create contact constraints between bodies before they touch.

### events

World simulation leads to the creation of events that are available at the end of the time step:

- body movement events
- contact begin and end events
- sensor begin and end events
- contact hit events
- joint force and torque threshold events

These events allow your application to react to changes in the simulation. See [Events](@ref events).

## Modules

Box2D's primary purpose is to provide rigid body simulation. However, there are math and collision
features that may be useful apart from the rigid body simulation. These are provided in the
`include` directory. Anything in the `include` directory is considered public, while everything in
the `src` directory is considered internal.

Public features are supported and you can get help with these on the Discord server. Using internal
code directly is not supported. However, feel free to study the code and ask questions. I'm happy to
share all the details of how Box2D works internally.

## Units {#units}

Box2D works with floating point numbers and tolerances have to be used to make Box2D perform well.
These tolerances have been tuned to work well with meters-kilogram-second (MKS) units.

Since Box2D is a 2D physics engine, it is tempting to use pixels as your units. Unfortunately this
will lead to a poor simulation and possibly weird behavior. An object of length 200 pixels would be
seen by Box2D as the size of a 45-story building.

> [!important]
> Box2D is tuned for MKS units. Keep the size of moving objects larger than 1cm. You'll
> need to use some scaling system when you render your environment and actors. Do not use pixel
> units unless you understand the implications.

It is best to think of Box2D bodies as moving billboards upon which you attach your artwork. The
billboard may move in a unit system of meters, but you can convert that to pixel coordinates with a
simple scaling factor. You can then use those pixel coordinates to place your sprites, etc. You can
also account for flipped coordinate axes.

The samples application keeps the whole *game* world in meters and uses a projection transformation
in the shader to scale the world into screen space. Read this
[article](https://www.songho.ca/opengl/gl_projectionmatrix.html) for details on projection matrices.

Box2D uses radians for angles. The body rotation is stored as a complex number, so when you access
the angle of a body, it will be between \f$-\pi\f$ and \f$\pi\f$ radians.

> [!important]
> Box2D uses radians, not degrees.

## Changing the length units

Advanced users may change the length unit by calling `b2SetLengthUnitsPerMeter()` at application
startup. If you keep Box2D in a shared library, you will need to call this if the shared library is
reloaded.

If you change the length units to pixels you will need to decide how many pixels represent a meter.

```c
float pixelsPerMeter = 32.0f;
b2SetLengthUnitsPerMeter(pixelsPerMeter);
```

You will also need to figure out reasonable values for gravity, density, force, and torque. One of
the benefits of using MKS units for physics simulation is that you can use real world values to get
reasonable results.

For example, if you are working in Unreal with centimeters for units you should make this call
before creating any Box2D world:

```c
b2SetLengthUnitsPerMeter(100.0f);
```

## Ids and definitions {#ids}

Box2D has a C interface. Typically in a C/C++ library when you create an object with a long lifetime
you will keep a pointer (or smart pointer) to the object.

Box2D works differently. Instead of pointers, you are given an *id* when you create an object. This
*id* acts as a [handle](https://en.wikipedia.org/wiki/Handle_(computing)) which helps avoid problems
with [dangling pointers](https://en.wikipedia.org/wiki/Dangling_pointer).

Fast memory management plays a central role in the design of the Box2D interface. Ids allow Box2D to
use [data-oriented design](https://en.wikipedia.org/wiki/Data-oriented_design) internally. This
helps to reduce cache misses drastically and also allows for
[SIMD](https://en.wikipedia.org/wiki/Single_instruction,_multiple_data) optimizations.

So you will be dealing with `b2WorldId`, `b2BodyId`, etc. These are small opaque structures that you
will pass around by value, just like pointers. Box2D creation functions return an id. Functions that
operate on Box2D objects take ids.

These ids provide some safety. If you use an id after it has been freed you will usually get an
assertion. This makes debugging easier than using dangling pointers. All ids support 64k generations
of safety. All ids also have a corresponding function you can call to check if it is valid.

```c
if (b2Body_IsValid(myBodyId) == false)
{
    // oops
}
```

When you create a world, body, shape, or joint, you need to provide a definition structure. These
definitions contain all the information needed to build the Box2D object. By using this approach I
can prevent construction errors, keep the number of function parameters small, provide sensible
defaults, and reduce the number of accessors.

Here is an example of body creation:

```c
b2BodyDef bodyDef = b2DefaultBodyDef();
bodyDef.position = (b2Pos){10.0f, 5.0f};
b2BodyId myBodyId = b2CreateBody(myWorldId, &bodyDef);
```

Notice the body definition is initialized by calling `b2DefaultBodyDef()`. This is needed because C
does not have constructors and zero initialization is generally not suitable for the definitions
used in Box2D.

Also notice that the body definition is a temporary object that is fully copied into the internal
body data structures. Definitions should usually be created on the stack as temporaries.

This is how a body is destroyed:

```c
b2DestroyBody(myBodyId);
myBodyId = b2_nullBodyId;
```

Notice that the body id is set to null using the constant `b2_nullBodyId`. You should treat ids as
opaque data, however you may zero initialize all Box2D ids and they will be considered *null*.

```c
b2BodyId myNullBodyId = b2_nullBodyId;
b2BodyId otherNullBodyId = {0};
```

Shapes are created in a similar way. For example, here is how a box shape is created:

```c
b2ShapeDef shapeDef = b2DefaultShapeDef();
shapeDef.material.friction = 0.42f;
b2Polygon box = b2MakeBox(0.5f, 0.25f);
b2ShapeId myShapeId = b2CreatePolygonShape(myBodyId, &shapeDef, &box);
```

And the shape may be destroyed as follows:

```c
bool updateBodyMass = false;
b2DestroyShape(myShapeId, updateBodyMass);
myShapeId = b2_nullShapeId;
```

For convenience, Box2D will destroy all shapes on a body when the body is destroyed. You don't need
to store the shape id.

There are some macros to assist using ids in logical operations.

```c
bool isNull = B2_IS_NULL(myBodyId);
bool isNonNull = B2_IS_NON_NULL(myJointId);
bool areEqual = B2_ID_EQUALS(myShapeIdA, myShapeIdB);
```

You can also interact with contacts through `b2ContactId`. Contacts are created and destroyed by
Box2D automatically, but you can access them in a few ways. There are contact events that provide
the ids. You can also get the contact ids on the shapes and bodies. See `b2ContactBeginTouchEvent`,
`b2ContactEndTouchEvent`, `b2ContactHitEvent`, `b2Shape_GetContactData`, and
`b2Body_GetContactData`.

It is important to check contact ids before using them because Box2D will destroy them with no
notification.

```c
if (b2Contact_IsValid(myContactId))
{
    // do stuff with myContactId
}
```
