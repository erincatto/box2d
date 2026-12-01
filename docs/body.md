# Rigid Bodies {#bodies}

Rigid bodies, or just *bodies*, have position and velocity. You can apply forces, torques, and
impulses to bodies. Bodies can be static, kinematic, or dynamic. Here are the body type definitions:

## Body types {#body-types}

`b2_staticBody`: A static body does not move under simulation and behaves as if it has infinite
mass. Internally, Box2D stores zero for the mass and the inverse mass. A static body has zero
velocity. Static bodies do not collide with other static or kinematic bodies.

`b2_kinematicBody`: A kinematic body moves under simulation according to its velocity. Kinematic
bodies do not respond to forces. A kinematic body is moved by setting its velocity. A kinematic body
behaves as if it has infinite mass, however, Box2D stores zero for the mass and the inverse mass.
Kinematic bodies do not collide with other kinematic or static bodies. Generally you should use a
kinematic body if you want a shape to be animated and not affected by forces or collisions.

`b2_dynamicBody`: A dynamic body is fully simulated and moves according to forces and torques. A
dynamic body can collide with all body types. A dynamic body should always have finite, non-zero
mass.

> [!important]
> Avoid setting the transform on bodies after creation. Box2D treats this as a teleport
> and may result in undesirable behavior and/or performance problems.

Bodies carry shapes and move them around in the world. Bodies are always rigid bodies in Box2D. That
means that two shapes attached to the same rigid body never move relative to each other and shapes
attached to the same body don't collide.

Shapes have collision geometry and density. Normally, bodies acquire their mass properties from the
shapes. However, you can override the mass properties after a body is constructed.

You usually keep ids to all the bodies you create. This way you can query the body positions to
update the positions of your graphical entities. You should also keep body ids so you can destroy
them when you are done with them.

## Body definition

Before a body is created you must create a body definition (`b2BodyDef`). The body definition holds
the data needed to create and initialize a body correctly.

Because Box2D uses a C API, a function is provided to create a default body definition.

```c
b2BodyDef myBodyDef = b2DefaultBodyDef();
```

This ensures the body definition is valid and this initialization is **mandatory**.

Box2D copies the data out of the body definition; it does not keep a pointer to the body definition.
This means you can recycle a body definition to create multiple bodies.

Let's go over some of the key members of the body definition.

## Body type

As discussed previously, there are three different body types: static, kinematic, and dynamic.
b2_staticBody is the default. You should establish the body type at creation because changing the
body type later is expensive.

```c
b2BodyDef bodyDef = b2DefaultBodyDef();
bodyDef.type = b2_dynamicBody;
```

## Position and angle {#body-position}

You can initialize the body position and angle in the body definition. This has far better
performance than creating the body at the world origin and then moving the body.

> [!warning]
> Do not create a body at the origin and then move it. If you create several bodies at
> the origin, then performance will suffer.

A body has two main points of interest. The first point is the body's origin. Shapes and joints are
attached relative to the body's origin. The second point of interest is the center of mass. The
center of mass is determined from the mass distribution of the attached shapes or is explicitly set
using `b2MassData`. Many of Box2D's internal computations use the center of mass position. For
example the body stores the linear velocity for the center of mass, not the body origin.

![Body Origin and Center of Mass](images/center_of_mass.svg)

When you are building the body definition, you may not know where the center of mass is located.
Therefore you specify the position of the body's origin. You may also specify the body's rotation.
If you later change the mass properties of the body, then the center of mass may move on the body,
but the origin position and body rotation do not change and the attached shapes and joints do not
move.

```c
b2BodyDef bodyDef = b2DefaultBodyDef();
bodyDef.position = b2ToPos((b2Vec2){0.0f, 2.0f});
bodyDef.rotation = b2MakeRot(0.25f * B2_PI);
```

A rigid body is a frame of reference. You can define shapes and joints in that frame. Those shapes
and joint anchors never move in the local frame of the body.

## Damping

Damping is used to reduce the world velocity of bodies. Damping is different than friction because
friction only occurs with contact. Damping is not a replacement for friction and the two effects are
used together.

Damping parameters are non-negative. Normally you will use a damping value between 0 and 1. I
generally do not use linear damping because it makes bodies look like they are floating.

```c
bodyDef.linearDamping = 0.0f;
bodyDef.angularDamping = 0.1f;
```

Damping is approximated to improve performance. At small damping values the damping effect is mostly
independent of the time step. At larger damping values, the damping effect will vary with the time
step. This is not an issue if you use a fixed time step (recommended).

Here's some math for the curious. A first-order differential equation for velocity damping is:

\f[ \frac{dv}{dt} + c v = 0 \f]

The solution with initial velocity \f$v_0\f$ is \f[ v = v_0 e^{-c t} \f]

Across a single time step \f$h\f$ the velocity evolves like so \f[ v(t + h) = v_0 e^{-c (t + h)} =
v_0 e^{-c t} e^{-c h} = v(t) e^{-c h} \f]

Using the [Pade approximation](https://en.wikipedia.org/wiki/Pad%C3%A9_table) for the exponential
function gives the update formula: \f[ v(t + h) \approx \frac{1}{1 + c h} v(t) \f]

This is the formula used in the Box2D solver.

## Gravity scale

You can use the gravity scale to adjust the gravity on a single body. Be careful though, a large
gravity magnitude can decrease stability.

```c
// Set the gravity scale to zero so this body will float
bodyDef.gravityScale = 0.0f;
```

## Sleep parameters {#sleep}

What does sleep mean? Well it is expensive to simulate bodies, so the less we have to simulate the
better. When a body comes to rest we would like to stop simulating it.

When Box2D determines that a body (or group of bodies) has come to rest, the body enters a sleep
state which has very little CPU overhead. If a body is awake and collides with a sleeping body, then
the sleeping body wakes up. Bodies will also wake up if a joint or contact attached to them is
destroyed. You can also wake a body manually.

The body definition lets you specify whether a body can sleep and whether a body is created
sleeping.

```c
bodyDef.enableSleep = true;
bodyDef.isAwake = true;
```

The `isAwake` flag is ignored if `enableSleep` is false.

## Fixed rotation {#fixed-rotation}

You may want a body that translates but never rotates, such as a character. Set `fixedRotation` on
the body definition:

```c
bodyDef.fixedRotation = true;
```

Fixed rotation gives the body zero inverse rotational inertia, so contacts and joints cannot spin
it. The body still has its full mass and rotational inertia, so turning fixed rotation off later
restores the original behavior.

To restrict a body to a point or a line, use a [motion lock joint](@ref motion-lock-joint).

## Bullets {#bullets}

Game simulation usually generates a sequence of transforms that are played at some frame rate. This
is called discrete simulation. In discrete simulation, rigid bodies can move by a large amount in
one time step. If a physics engine doesn't account for the large motion, you may see some objects
incorrectly pass through each other. This effect is called *tunneling*.

By default, Box2D uses continuous collision detection (CCD) to prevent dynamic bodies from tunneling
through static bodies. This is done by sweeping shapes from their old position to their new
positions. The engine looks for new collisions during the sweep and computes the time of impact
(TOI) for these collisions. Bodies are moved to their first TOI at the end of the time step.

Normally CCD is not used between dynamic bodies. This is done to keep performance reasonable. In
some game scenarios you need dynamic bodies to use CCD. For example, you may want to shoot a high
speed bullet at a stack of dynamic bricks. Without CCD, the bullet might tunnel through the bricks.

Fast moving objects in Box2D can be configured as *bullets*. Bullets will perform CCD with all body
types, but **not** other bullets. You should decide what bodies should be bullets based on your game
design. If you decide a body should be treated as a bullet, use the following setting.

```c
bodyDef.isBullet = true;
```

The bullet flag only affects dynamic bodies. I recommend using bullets sparingly.

## Safety factor

Box2D speeds up continuous collision detection (CCD) by skipping expensive work when shapes are
moving slowly and have no risk of tunneling. In some cases you may wish a body to use CCD even when
moving slowly. Or perhaps you want a body to never use CCD. You can achieve both of these using the
non-dimensional safety factor:

```c
// Engage CCD when movement is a hundred times slower than the tunneling speed.
bodyDef.safetyFactor = 0.01f;

// Effectively disable CCD using a large safety factor.
bodyDef.safetyFactor = 1000.0f;
```

## Disabling

You may wish a body to be created but not participate in collision or simulation. This state is
similar to sleeping except the body will not be woken by other bodies and the body's shapes will not
collide with anything. This means the body will not participate in collisions, ray casts, etc.

You can create a body as disabled and later enable it.

```c
bodyDef.isEnabled = false;

// Later ...
b2Body_Enable(myBodyId);
```

Joints may be connected to disabled bodies. These joints will not be simulated. You should be
careful when you enable a body that its joints are not distorted.

Note that enabling a body is almost as expensive as creating the body from scratch. So you should
not use body disabling for streaming worlds. Instead, use creation/destruction for streaming worlds
to save memory.

Body disabling is a convenience and is generally not good for performance.

## User data {#user-data}

Bodies, shapes, and joints allow you to attach user data as a `void*`. This is handy when you are
examining Box2D data structures and you want to determine how they relate to the objects in your
game engine.

For example, it is typical to attach an entity pointer to the rigid body on that entity. This sets
up a circular reference. If you have the entity, you can get the body. If you have the body, you can
get the entity.

```c
GameEntity* entity = GameCreateEntity();
b2BodyDef bodyDef = b2DefaultBodyDef();
bodyDef.userData = entity;
entity->bodyId = b2CreateBody(myWorldId, &bodyDef);
```

This is useful when you receive results from a query such as a ray-cast or event and you want to get
back to your game object. You can acquire the user data from a body using `b2Body_GetUserData()`.
Here are some examples of cases where you would need the user data:

- Applying damage to an entity using a collision result.
- Playing a scripted event if the player is inside an axis-aligned box.
- Accessing a game structure from a body movement event.

Keep in mind that user data is optional and you can put anything in it. However, you should be
consistent. For example, if you want to store an entity pointer on one body, you should keep an
entity pointer on all bodies. Don't store a `GameEntity` pointer on one body, and a `ParticleSystem`
pointer on another body. Casting a `GameEntity` to a `ParticleSystem` pointer may lead to a crash.

## Body lifetime

Bodies are created and destroyed using a world id. This lets the world create the body with an
efficient allocator and add the body to the world data structure.

```c
b2BodyId myBodyId = b2CreateBody(myWorldId, &bodyDef);

// ... do stuff ...

b2DestroyBody(myBodyId);

// Nullify body id for safety
myBodyId = b2_nullBodyId;
```

Box2D does not keep a reference to the body definition or any of the data it holds (except user data
pointers). So you can create temporary body definitions and reuse the same body definitions.

Box2D allows you to avoid destroying bodies by destroying the world directly using
`b2DestroyWorld()`, which does all the cleanup work for you. However, you should be mindful to
nullify body ids that you keep in your application.

When you destroy a body, the attached shapes and joints are automatically destroyed. This has
important implications for how you manage shape and joint ids. You should nullify these ids after
destroying a body.

## Using a body

After creating a body, there are many operations you can perform on the body. These include setting
mass properties, accessing position and velocity, applying forces, and transforming points and
vectors.

## Mass data {#mass-data}

A body has mass (scalar), center of mass (2-vector), and rotational inertia (scalar). For static
bodies, the mass and rotational inertia are set to zero.

Normally the mass properties of a body are established automatically when shapes are added to the
body. You can also adjust the mass of a body at run-time. This is usually done when you have special
game scenarios that require altering the mass.

```c
b2MassData myMassData;
myMassData.mass = 10.0f;
myMassData.center = (b2Vec2){0.0f, 0.0f};
myMassData.rotationalInertia = 100.0f;
b2Body_SetMassData(myBodyId, myMassData);
```

After setting a body's mass directly, you may wish to revert to the mass determined by the shapes.
You can do this with:

```c
b2Body_UpdateMassFromShapes(myBodyId);
```

The body's mass data is available through the following functions:

```c
float mass = b2Body_GetMass(myBodyId);
float inertia = b2Body_GetRotationalInertia(myBodyId);
b2Vec2 localCenter = b2Body_GetLocalCenter(myBodyId);
b2MassData massData = b2Body_GetMassData(myBodyId);
```

Computing the mass data can become expensive if a body has many shapes. In that case you can defer
mass computation so it is done all at once after all shapes have been created:

```c
b2ShapeDef shapeDef = b2DefaultShapeDef();
shapeDef.updateBodyMass = false;
for (int i = 0; i < 100; ++i)
{
    b2Circle circle = {.center = {2.0f * i, 0.0f}, .radius = 0.5f};
    b2CreateCircleShape(myBodyId, &shapeDef, &circle);
}
b2Body_UpdateMassFromShapes(myBodyId);
```

This turns an O(N^2) computation into an O(N) computation.

## State information

There are many aspects to the body's state. You can access this state data through the following
functions:

```c
b2Body_SetType(myBodyId, b2_kinematicBody);
b2BodyType bodyType = b2Body_GetType(myBodyId);
b2Body_SetBullet(myBodyId, true);
bool isBullet = b2Body_IsBullet(myBodyId);
b2Body_EnableSleeping(myBodyId, false);
bool isSleepingEnabled = b2Body_IsSleepingEnabled(myBodyId);
b2Body_SetAwake(myBodyId, true);
bool isAwake = b2Body_IsAwake(myBodyId);
b2Body_Disable(myBodyId);
b2Body_Enable(myBodyId);
bool isEnabled = b2Body_IsEnabled(myBodyId);
b2Body_SetFixedRotation(myBodyId, true);
bool isFixedRotation = b2Body_IsFixedRotation(myBodyId);
```

Please see the comments on these functions for more details.

## Position and velocity

You can access the position and rotation of a body. This is common when rendering your associated
game object. You can also set the position and angle, although this is less common since you will
normally use Box2D to simulate movement.

Keep in mind that the Box2D interface uses *radians*.

```c
b2Body_SetTransform(myBodyId, position, rotation);
b2WorldTransform transform = b2Body_GetTransform(myBodyId);
b2Pos position = b2Body_GetPosition(myBodyId);
b2Rot rotation = b2Body_GetRotation(myBodyId);
float angleInRadians = b2Rot_GetAngle(rotation);
```

World positions use `b2Pos` and world transforms use `b2WorldTransform`. In the default build these
are aliases for `b2Vec2` and `b2Transform`. They become double precision types in [large world
mode](@ref large-worlds).

You can access the center of mass position in local and world coordinates. Much of the internal
simulation in Box2D uses the center of mass. However, you should normally not need to access it.
Instead you will usually work with the body transform. For example, you may have a body that is
square. The body origin might be a corner of the square, while the center of mass is located at the
center of the square.

```c
b2Pos worldCenter = b2Body_GetWorldCenter(myBodyId);
b2Vec2 localCenter = b2Body_GetLocalCenter(myBodyId);
```

You can access the linear and angular velocity. The linear velocity is for the center of mass.
Therefore, the linear velocity may change if the mass properties change. Since Box2D uses radians,
the angular velocity is in radians per second.

```c
b2Vec2 linearVelocity = b2Body_GetLinearVelocity(myBodyId);
float angularVelocity = b2Body_GetAngularVelocity(myBodyId);
```

You can drive a body to a specific transform. This is useful for kinematic bodies.

```c
b2Pos targetPosition = b2ToPos((b2Vec2){42.0f, -100.0f});
b2Rot targetRotation = b2MakeRot(B2_PI);
b2WorldTransform target = {targetPosition, targetRotation};
float timeStep = 1.0f / 60.0f;
b2Body_SetTargetTransform(myBodyId, target, timeStep, true);
```

## Forces and impulses

You can apply forces, torques, and impulses to a body. When you apply a force or an impulse, you can
provide a world point where the load is applied. This often results in a torque about the center of
mass.

```c
b2Body_ApplyForce(myBodyId, force, worldPoint, wake);
b2Body_ApplyTorque(myBodyId, torque, wake);
b2Body_ApplyLinearImpulse(myBodyId, linearImpulse, worldPoint, wake);
b2Body_ApplyAngularImpulse(myBodyId, angularImpulse, wake);
```

Applying a force, torque, or impulse optionally wakes the body. If you don't wake the body and it is
asleep, then the force or impulse will be ignored.

You can also apply a force and linear impulse to the center of mass to avoid rotation.

```c
b2Body_ApplyForceToCenter(myBodyId, force, wake);
b2Body_ApplyLinearImpulseToCenter(myBodyId, linearImpulse, wake);
```

> [!warning]:
> Since Box2D uses sub-stepping, you should not apply a steady impulse for several
> frames. Instead you should apply a force which Box2D will spread out evenly across the sub-steps,
> resulting in smoother movement.

You can also apply wind using `b2Shape_ApplyWind()`. This considers the geometry of the shape, such
as the projected area. It also generates a lift force for flutter.

`b2World_Explode()` efficiently applies an explosion in a circular area and also uses the shape's
projected area.

## Coordinate transformations

The body has some utility functions to help you transform points and vectors between local and world
space. If you don't understand these concepts, I recommend reading \"Essential Mathematics for Games
and Interactive Applications\" by Jim Van Verth and Lars Bishop.

```c
b2Pos worldPoint = b2Body_GetWorldPoint(myBodyId, localPoint);
b2Vec2 worldVector = b2Body_GetWorldVector(myBodyId, localVector);
b2Vec2 localPoint = b2Body_GetLocalPoint(myBodyId, worldPoint);
b2Vec2 localVector = b2Body_GetLocalVector(myBodyId, worldVector);
```

## Accessing shapes and joints

You can access the shapes on a body. You can get the number of shapes first.

```c
int shapeCount = b2Body_GetShapeCount(myBodyId);
```

If you have bodies with many shapes, you can allocate an array or if you know the number is limited
you can use a fixed size array.

```c
b2ShapeId shapeIds[10];
int returnCount = b2Body_GetShapes(myBodyId, shapeIds, 10);

for (int i = 0; i < returnCount; ++i)
{
    b2ShapeId shapeId = shapeIds[i];

    // do something with shapeId
}
```

You can similarly get an array of the joints on a body.

## Body events

While you can gather transforms from all your bodies after every time step, this is inefficient.
Many bodies may not have moved because they are sleeping. Also iterating across many bodies will
have lots of cache misses.

Box2D provides `b2BodyEvents` that you can access after every call to `b2World_Step()` to get an
array of body movement events. Since this data is contiguous, it is cache friendly.

```c
b2BodyEvents events = b2World_GetBodyEvents(myWorldId);
for (int i = 0; i < events.moveCount; ++i)
{
    const b2BodyMoveEvent* event = events.moveEvents + i;
    MyGameObject* gameObject = event->userData;
    MoveGameObject(gameObject, event->transform);
    if (event->fellAsleep)
    {
        SleepGameObject(gameObject);
    }
}
```

The body event also indicates if the body fell asleep this time step. This might be useful to
optimize your application.
