# Joints {#joints}

Joints are used to constrain bodies to the world or to each other. Typical examples in games include
ragdolls, teeters, and pulleys. Joints can be combined in many different ways to create interesting
motions.

Some joints provide limits so you can control the range of motion. Some joints provide motors which
can be used to drive the joint at a prescribed speed until a prescribed force/torque is exceeded.
And some joints provide springs with damping.

Joint motors can be used in many ways. You can use motors to control position by specifying a joint
velocity that is proportional to the difference between the actual and desired position. You can
also use motors to simulate joint friction: set the joint velocity to zero and provide a small, but
significant maximum motor force/torque. Then the motor will attempt to keep the joint from moving
until the load becomes too strong.

## Joint definition {#joint-definitions}

Each joint type has an associated joint definition. All  joints are connected between two different
bodies. One body may be static. Joints between static and/or kinematic bodies are allowed, but have
no effect.

If a joint is connected to a disabled body, that joint is effectively disabled. When both bodies on
a joint become enabled, the joint will automatically be enabled as well. In other words, you do not
need to explicitly enable or disable a joint.

You can specify user data for any joint type and you can provide a flag to prevent the attached
bodies from colliding with each other. This is the default behavior and you must set the
`collideConnected` Boolean to allow collision between two connected bodies.

Many joint definitions require that you provide some geometric data. A joint is defined by two local
frames, one fixed in each attached body (`base.localFrameA` and `base.localFrameB`). The frame
origin is the anchor point and the frame rotation orients the joint axis or reference angle. Box2D
requires these frames to be specified in local coordinates. This way the joint can be specified even
when the current body transforms violate the joint constraint.

The rest of the joint definition data depends on the joint type. I cover these below.

## Joint lifetime {#joint-lifetime}

Joints are created using creation functions supplied for each joint type. They are destroyed with a
shared function. All joint types share a single id type `b2JointId`.

Here's an example of the lifetime of a revolute joint:

```c
b2RevoluteJointDef jointDef = b2DefaultRevoluteJointDef();
jointDef.base.bodyIdA = myBodyA;
jointDef.base.bodyIdB = myBodyB;
jointDef.base.localFrameA.p = (b2Vec2){0.0f, 0.0f};
jointDef.base.localFrameB.p = (b2Vec2){1.0f, 2.0f};

b2JointId myJointId = b2CreateRevoluteJoint(myWorldId, &jointDef);

// ... do stuff ...

b2DestroyJoint(myJointId);
myJointId = b2_nullJointId;
```

It is always good to nullify your ids after they are destroyed. 

Joint lifetime is related to body lifetime. Joints cannot exist detached from a body. So when a body
is destroyed, all joints attached to that body are automatically destroyed. This means you need to
be careful to avoid using joint ids when the attached body was destroyed. Box2D will assert if you
use a dangling joint id.

> [!important]
> Joints are destroyed when an attached body is destroyed.

Fortunately you can check if your joint id is valid.

```c
if (b2Joint_IsValid(myJointId) == false)
{
    myJointId = b2_nullJointId;
}
```

This is certainly useful, but should not be overused because if you are creating and destroying many
joints, this may eventually alias to a different joint. Joint ids have a limit of 64k generations.

## Using joints

Many simulations create the joints and don't access them again until they are destroyed. However,
there is a lot of useful data contained in joints that you can use to create a rich simulation.

First of all, you can get the type, bodies, local frames, and user data from a joint.

```c
b2JointType jointType = b2Joint_GetType(myJointId);
b2BodyId bodyIdA = b2Joint_GetBodyA(myJointId);
b2BodyId bodyIdB = b2Joint_GetBodyB(myJointId);
b2Transform localFrameA = b2Joint_GetLocalFrameA(myJointId);
b2Transform localFrameB = b2Joint_GetLocalFrameB(myJointId);
void* myUserData = b2Joint_GetUserData(myJointId);
```

All joints have a reaction force and torque. Reaction forces are related to the [free body
diagram](https://en.wikipedia.org/wiki/Free_body_diagram). The Box2D convention is that the reaction
force is applied to body B at the anchor point. You can use reaction forces to break joints or
trigger other game events. These functions may do some computations, so don't call them if you don't
need the result.

```c
b2Vec2 force = b2Joint_GetConstraintForce(myJointId);
float torque = b2Joint_GetConstraintTorque(myJointId);
```

See the sample `BreakableJoint` for more details.

## Joint events {#joint-events}

You can use joint force and torque thresholds to get joint events when those thresholds are
exceeded. This can be more convenient than polling.

```c
jointDef.base.forceThreshold = forceThreshold;
jointDef.base.torqueThreshold = torqueThreshold;
```

Then after calling `b2World_Step` you can process the joint events. For example, you can destroy the
joints that exceeded the threshold.

```c
b2JointEvents events = b2World_GetJointEvents( myWorldId );
for ( int i = 0; i < events.count; ++i )
{
    const b2JointEvent* event = events.jointEvents + i;
    if ( b2Joint_IsValid( event->jointId ) )
    {
        b2DestroyJoint( event->jointId );
    }
}
```

See the `JointEvent` sample for more details.

## Distance joint {#distance-joint}

One of the simplest joints is a distance joint which says that the distance between two points on
two bodies must be constant. When you specify a distance joint the two bodies should already be in
place. Then you specify the two anchor points in local coordinates. The first anchor point is
connected to body A, and the second anchor point is connected to body B. These points imply the
length of the distance constraint.

![Distance Joint](images/distance_joint.svg)

Here is an example of a distance joint definition. In this case I decided to allow the bodies to
collide.

```c
b2DistanceJointDef jointDef = b2DefaultDistanceJointDef();
jointDef.base.bodyIdA = myBodyIdA;
jointDef.base.bodyIdB = myBodyIdB;
jointDef.base.localFrameA.p = (b2Vec2){1.0f, -3.0f};
jointDef.base.localFrameB.p = (b2Vec2){0.0f, 0.5f};
b2Pos anchorA = b2Body_GetWorldPoint(myBodyIdA, jointDef.base.localFrameA.p);
b2Pos anchorB = b2Body_GetWorldPoint(myBodyIdB, jointDef.base.localFrameB.p);
jointDef.length = b2Length(b2SubPos(anchorB, anchorA));
jointDef.base.collideConnected = true;

b2JointId myJointId = b2CreateDistanceJoint(myWorldId, &jointDef);
```

The distance joint can also be made soft, like a spring-damper connection. Softness is achieved by
enabling the spring and tuning two values in the definition: Hertz and damping ratio.

```c
jointDef.enableSpring = true;
jointDef.hertz = 2.0f;
jointDef.dampingRatio = 0.5f;
```

The hertz is the frequency of a [harmonic
oscillator](https://en.wikipedia.org/wiki/Harmonic_oscillator) (like a guitar string). Typically the
frequency should be less than half the frequency of the time step. So if you are using a 60Hz time
step, the frequency of the distance joint should be less than 30Hz. The reason is related to the
[Nyquist frequency](https://en.wikipedia.org/wiki/Nyquist_frequency).

The damping ratio controls how fast the oscillations dissipate. A damping ratio of one is [critical
damping](https://en.wikipedia.org/wiki/Damping) and prevents oscillation.

It is also possible to define a minimum and maximum length for the distance joint. You can even
motorize the distance joint to adjust its length dynamically. See `b2DistanceJointDef` and the
`DistanceJoint` sample for details.

## Filter joint {#filter-joint}

Sometimes you want to prevent collision between two specific bodies and `b2Filter` is too broad.
This is common in ragdolls where shapes can overlap even when not connected by other types of
joints. The filter joint solves this problem. It applies no constraint, but uses the ability of all
joint types to disable collision between connected bodies.

The filter joint doesn't have any per-step computation, so it is essentially free. The main cost is
memory.

```c
b2FilterJointDef jointDef = b2DefaultFilterJointDef();
jointDef.base.bodyIdA = bodyId1;
jointDef.base.bodyIdB = bodyId2;
b2CreateFilterJoint(myWorldId, &jointDef);
```

## Motion lock joint {#motion-lock-joint}

The motion lock joint restricts the motion of body B relative to frame A. Each linear lock keeps
the origin of frame B from moving along that axis of frame A, so locking one axis gives a point on
a line and locking both axes gives a point to point lock. Rotation is left free. Use
[fixed rotation](@ref fixed-rotation) on the body to stop it from rotating.

```c
b2MotionLockJointDef jointDef = b2DefaultMotionLockJointDef();
jointDef.base.bodyIdA = myGroundId;
jointDef.base.bodyIdB = myBodyId;
jointDef.base.localFrameA.p = b2Body_GetLocalPoint(myGroundId, b2Body_GetWorldCenter(myBodyId));
jointDef.base.localFrameB.p = b2Body_GetLocalCenter(myBodyId);
jointDef.lockLinearY = true;

b2JointId myJointId = b2CreateMotionLockJoint(myWorldId, &jointDef);
```

Locks can be toggled at runtime. Toggling a lock clears its accumulated impulse.

```c
b2MotionLockJoint_EnableLinearLock(myJointId, 0, true);
bool isLocked = b2MotionLockJoint_IsLinearLockEnabled(myJointId, 1);
```

Anchor frame B at the center of mass when you can. Against a static body this lets the solver
handle each locked axis independently with no rotational coupling.

### Zero inverse mass instability

Fixed rotation is implemented by giving a body zero inverse rotational inertia. This works well and
has no drawbacks. It is tempting to lock translation the same way, by giving the body zero inverse
mass. Unfortunately, this can destabilize joints attached to the body.

![Zero Inverse Mass](images/zero_inverse_mass.svg)

Consider a body with zero inverse mass. Setting the inverse mass to zero pins the center of mass
while letting the body rotate freely. Attaching a revolute joint to the body adds a second pin.
These two pins can fight each other with infinite force. Understanding this requires diving into the
constraint math.

The joint pivot \f$\mathbf{p}_B\f$ sits on the body at an offset \f$\mathbf{r}\f$ from the center of
mass and the target pivot \f$\mathbf{p}_A\f$ sits on the ground at a distance \f$w\f$ from the
center of mass. Rotation moves \f$\mathbf{p}_B\f$ along a circle of radius
\f$r = \|\mathbf{r}\|\f$, so if \f$w \neq r\f$ no rotation can bring the pivots together. This is a
door slightly too narrow for its frame.

The joint solver builds an effective mass matrix \f$K\f$ for the pivot. With zero inverse mass
only the angular part remains. The separation \f$\mathbf{d}\f$ points from \f$\mathbf{p}_B\f$ to
\f$\mathbf{p}_A\f$. Its length is the position error \f$C\f$ and its direction is \f$\mathbf{n}\f$.

\f[
\mathbf{d} = \mathbf{p}_A - \mathbf{p}_B, \qquad C = \|\mathbf{d}\|, \qquad \mathbf{n} = \frac{\mathbf{d}}{\|\mathbf{d}\|}
\f]

The stiffness along \f$\mathbf{n}\f$ is

\f[
k = \mathbf{n}^T K \mathbf{n} = \frac{(\mathbf{r} \times \mathbf{n})^2}{I}
\f]

![Stiffness and Impulse](images/zero_inverse_stiffness.svg)

The impulse that removes the position error is \f$|\lambda| = C / k\f$. As the body swings,
\f$\mathbf{p}_B\f$ and \f$\mathbf{p}_A\f$ come into radial alignment with the center of mass and
\f$\mathbf{n}\f$ turns parallel to \f$\mathbf{r}\f$. Rotation loses influence on the error,
\f$k \to 0\f$, and \f$|\lambda| \to \infty\f$ while \f$C\f$ stays finite. The solver applies
enormous impulses and the body jitters or explodes. Any joint that reaches the body through an
offset suffers the same failure, including the prismatic and distance joints.

The motion lock joint avoids this problem by not setting the inverse mass to zero. The lock is a
separate constraint, so the center of mass can translate slightly as the solver seeks to balance all
the constraints. The pivot can then move along \f$\mathbf{r}\f$, \f$k \geq m^{-1}\f$, and the
conflict settles as a small error instead of exploding.

## Revolute joint {#revolute-joint}

A revolute joint forces two bodies to share a common anchor point, often called a hinge point or
pivot. The revolute joint has a single degree of freedom: the relative rotation of the two bodies.
This is called the joint angle.

![Revolute Joint](images/revolute_joint.svg)

Like all joints, the anchor points are specified in local coordinates. However, you can use the body
utility functions to simplify this.

```c
b2Pos worldPivot = b2ToPos((b2Vec2){10.0f, -4.0f});
b2RevoluteJointDef jointDef = b2DefaultRevoluteJointDef();
jointDef.base.bodyIdA = myBodyIdA;
jointDef.base.bodyIdB = myBodyIdB;
jointDef.base.localFrameA.p = b2Body_GetLocalPoint(myBodyIdA, worldPivot);
jointDef.base.localFrameB.p = b2Body_GetLocalPoint(myBodyIdB, worldPivot);

b2JointId myJointId = b2CreateRevoluteJoint(myWorldId, &jointDef);
```

The revolute joint angle is positive when bodyB rotates counter-clockwise about the anchor point.
Like all angles in Box2D, the revolute angle is measured in radians. By convention the revolute
joint angle is zero when the two joint frames have equal world rotations. You can offset this by
rotating one of the local frames.

In some cases you might wish to control the joint angle. For this, the revolute joint can simulate a
joint limit and/or a motor.

A joint limit forces the joint angle to remain between a lower and upper angle. The limit will apply
as much torque as needed to make this happen. The lower and upper limit are defined in the joint
frame of body A and control the relative rotation of the joint frame of body B.

A joint motor allows you to specify the joint speed. The speed can be negative or positive. A motor
can have infinite force, but this is usually not desirable. Recall the eternal question:

> *What happens when an irresistible force meets an immovable object?*

I can tell you it's not pretty. So you can provide a maximum torque for the joint motor. The joint
motor will maintain the specified speed unless the required torque exceeds the specified maximum.
When the maximum torque is exceeded, the joint will slow down and can even reverse.

You can use a joint motor to simulate joint friction. Just set the joint speed to zero, and set the
maximum torque to some small, but significant value. The motor will try to prevent the joint from
rotating, but will yield to a significant load.

Here's a revision of the revolute joint definition above; this time the joint has a limit and a
motor enabled. The motor is set up to simulate joint friction.

```c
b2Pos worldPivot = b2ToPos((b2Vec2){10.0f, -4.0f});
b2RevoluteJointDef jointDef = b2DefaultRevoluteJointDef();
jointDef.base.bodyIdA = myBodyIdA;
jointDef.base.bodyIdB = myBodyIdB;
jointDef.base.localFrameA.p = b2Body_GetLocalPoint(myBodyIdA, worldPivot);
jointDef.base.localFrameB.p = b2Body_GetLocalPoint(myBodyIdB, worldPivot);
jointDef.lowerAngle = -0.5f * B2_PI; // -90 degrees
jointDef.upperAngle = 0.25f * B2_PI; // 45 degrees
jointDef.enableLimit = true;
jointDef.maxMotorTorque = 10.0f;
jointDef.motorSpeed = 0.0f;
jointDef.enableMotor = true;
```

You can access a revolute joint's current angle, speed, and motor torque.

```c
float angleInRadians = b2RevoluteJoint_GetCurrentAngle(myJointId);
float speed = b2RevoluteJoint_GetCurrentSpeed(myJointId);
float currentTorque = b2RevoluteJoint_GetCurrentMotorTorque(myJointId);
```

You can also update the motor parameters each step.

```c
b2RevoluteJoint_SetTargetMotorSpeed(myJointId, 20.0f);
b2RevoluteJoint_SetMaxMotorTorque(myJointId, 100.0f);
```

Joint motors have some interesting abilities. You can update the joint speed every time step so you
can make the joint move back-and-forth like a sine-wave or according to whatever function you want.

```c
// ... Game Loop Begin ...

b2RevoluteJoint_SetTargetMotorSpeed(myJointId, cosf(0.5f * time));

// ... Game Loop End ...
```

You can also use joint motors to track a desired joint angle. For example:

```c
// ... Game Loop Begin ...

float angleError = b2RevoluteJoint_GetCurrentAngle(myJointId) - angleTarget;
float gain = 0.1f;
b2RevoluteJoint_SetTargetMotorSpeed(myJointId, -gain * angleError);

// ... Game Loop End ...
```

Generally your gain parameter should not be too large. Otherwise your joint may become unstable.

## Prismatic joint

A prismatic joint allows for relative translation of two bodies along a local axis. A prismatic
joint prevents relative rotation. Therefore, a prismatic joint has a single degree of freedom.

![Prismatic Joint](images/prismatic_joint.svg)

The prismatic joint definition is similar to the revolute joint description; just substitute
translation for angle and force for torque. Using this analogy provides an example prismatic joint
definition with a joint limit and a friction motor:

```c
b2Pos worldPivot = b2ToPos((b2Vec2){10.0f, -4.0f});
b2Vec2 worldAxis = {1.0f, 0.0f};
b2PrismaticJointDef jointDef = b2DefaultPrismaticJointDef();
jointDef.base.bodyIdA = myBodyIdA;
jointDef.base.bodyIdB = myBodyIdB;
jointDef.base.localFrameA.p = b2Body_GetLocalPoint(myBodyIdA, worldPivot);
jointDef.base.localFrameA.q = b2MakeRotFromUnitVector(b2Body_GetLocalVector(myBodyIdA, worldAxis));
jointDef.base.localFrameB.p = b2Body_GetLocalPoint(myBodyIdB, worldPivot);
jointDef.base.localFrameB.q = b2MakeRotFromUnitVector(b2Body_GetLocalVector(myBodyIdB, worldAxis));
jointDef.lowerTranslation = -5.0f;
jointDef.upperTranslation = 2.5f;
jointDef.enableLimit = true;
jointDef.maxMotorForce = 1.0f;
jointDef.motorSpeed = 0.0f;
jointDef.enableMotor = true;
```

The revolute joint has an implicit axis coming out of the screen. The prismatic joint needs an
explicit axis parallel to the screen. This axis is the x-axis of local frame A.

The prismatic joint translation is zero when the local frame origins coincide. I recommend having
the prismatic anchor points close to the center of mass of the two bodies. This will improve joint
stiffness.

Using a prismatic joint is similar to using a revolute joint. Here are the relevant functions:

```c
float b2PrismaticJoint_GetCurrentTranslation(b2JointId jointId);
float b2PrismaticJoint_GetCurrentSpeed(b2JointId jointId);
float b2PrismaticJoint_GetCurrentMotorForce(b2JointId jointId);
void b2PrismaticJoint_SetTargetMotorSpeed(b2JointId jointId, float motorSpeed);
void b2PrismaticJoint_SetMaxMotorForce(b2JointId jointId, float force);
```

## Weld joint {#weld-joint}

The weld joint attempts to constrain all relative motion between two bodies. See the `Cantilever`
sample to see how the weld joint behaves.

![Weld Joint](images/weld_joint.svg)

It is tempting to use the weld joint to define breakable structures. However, the Box2D solver is
approximate so the joints can be soft in some cases regardless of the joint settings. So chains of
bodies connected by weld joints may flex.

See the `ContactEvent` sample for an example of how to merge and split bodies without using the weld
joint.

## Motor joint {#motor-joint}

A motor joint lets you control the motion of a body using a linear and angular spring. You can set
the maximum spring force and torque that will be applied to reach the target position and rotation.
If the body is blocked, it will stop and the contact forces will be proportional to the maximum
motor force and torque.

My preferred way of achieving movement control is to connect a dynamic body to a kinematic body
using a motor joint. Then drive the kinematic body using `b2Body_SetTargetTransform`. This way no
transforms or joint frames are set directly, which lets the simulation smooth out the forces.

You can also use the motor joint to control the velocity of a body. This is useful in cases where
you don't care about the precise position or rotation. For example, when the player is applying
input to move a body you can use a motor joint with a specified velocity and maximum force to move
the body according to the player's goals while still respecting collision.

See `b2MotorJointDef` and the `MotorJoint` sample for details.

### Mouse dragging

There is no dedicated mouse joint. The samples drag bodies by creating a kinematic body at the
cursor and attaching a motor joint with a linear spring between the kinematic body and the picked
body. Each frame the kinematic body is driven to the cursor with `b2Body_SetTargetTransform()` and
the motor spring pulls the picked body along. The maximum spring force limits violent reactions when
multiple dynamic bodies interact. See `Sample::MouseDown()` in the samples for the details.

## Wheel joint {#wheel-joint}

The wheel joint restricts a point on bodyB to the x-axis of the joint frame in bodyA. The wheel
joint also provides a suspension spring and a motor. See the `Driving` sample for details.

![Wheel Joint](images/wheel_joint.svg)

The wheel joint is designed specifically for vehicles. It provides a translation and rotation. The
translation has a spring and damper to simulate the vehicle suspension. The rotation allows the
wheel to rotate. You can specify a rotational motor to drive the wheel and to apply braking. See
`b2WheelJointDef` and the `Driving` sample for details.

The wheel joint is suitable for slow vehicles. Continuous collision can snag wheels as the chassis
lurches ahead. Also rigid body wheels can have undesirable collision with rough terrain. So using
the wheel joint on fast vehicles may be problematic. Many games use ray cast wheels for this reason.

You may also use the wheel joint where you want free rotation and translation along an axis. See the
`ScissorLift` sample for details.
