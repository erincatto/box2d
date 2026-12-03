# Character Mover {#character}

Character movers are ubiquitous in 2D platformer games. The player moves a character directly with a
gamepad or keyboard.

![Character Mover](images/mover.png)

Box2D provides a toolkit for creating movers and not a full implementation. This is intentional
because games often have unique needs for a mover, special movement modes, attachment rules, etc.
There is not a one size fits all solution.

Box2D supports two mover types: geometric and dynamic. Both are experimental because I haven't
gotten much feedback on them.

## Geometric mover

A `geometric` character mover is like a `kinematic` mover except the character mover is not a rigid
body and does not exist in the simulation world. This is done to achieve features that would be
difficult with a kinematic body.

This type of mover may not be suitable for your game. It is less physical than a rigid body, but it
gives you more control over the movement. It is the type of mover you might find in a first-person
shooter or a game with platforming elements.

The mover is assumed to be a capsule. Using a capsule helps keep movement smooth. The capsule should
have a significant radius. It does not have to be a vertical capsule, but that is likely to be the
easiest setup. There is no explicit handling of rotation. But slow rotation can work with this
system.

Let's review the features. First there are a couple of world query functions.

### Cast mover

`b2World_CastMover()` is a custom shape cast that tries to avoid getting stuck when shapes start out
touching. The feature is called _encroachment_. Since the capsule has a significant radius it can
move closer to a surface it is touching without the inner line segment generating an overlap, which
would cause the shape cast to fail. Due to the internal use of GJK, encroachment has little cost.
The idea with encroachment is that the mover is trying to slide along a surface and we don't want to
stop that even if there is some small movement into the surface.

### Collide mover

`b2World_CollideMover()` complements the cast function. This function generates collision planes for
touching and/or overlapped surfaces. The character mover is assumed to have a fixed rotation, so it
doesn't need contact manifolds or contact points. It just needs collision planes. Each plane is
returned with the each shape the mover is touching. This allows for further special case filtering.

Both mover functions take a `b2Pos` origin and the mover capsule is relative to it. I recommend
assigning the mover position to a point on the capsule axis, such as the bottom of the segment.
Another option is to use your game entity position. This is usually on the ground below the capsule.
The returned planes are relative to the mover position.

### Solve planes

Once you have collision planes from `b2World_CollideMover()`, you can process and filter them to
generate an array of `b2CollisionPlane`. These collision planes can then be sent to
`b2SolvePlanes()` to generate a position delta for the mover. The goal is to find the position
closest to the target that satisfies the given set of planes. The plane solver uses an iterative
algorithm to solve the constrained optimization problem. This is different than traditional
character movers that use an iterative clip and slide scheme. The benefit of the optimizer is that
it includes de-penetration and movement in one loop.

These collision planes support *soft collision* using a `pushLimit`. This push limit is a distance
value. A rigid surface will have a push limit of `FLT_MAX`. However, you may want some surfaces to
have a limited effect on the character. For example, you may want the mover to push through other
players or enemies yet still resolve the collision so they are not overlapped. Another example is a
door or elevator that could otherwise push the mover through the floor.

Finally after calling `b2SolvePlanes()` you can call `b2ClipVector()` to clip your velocity vector
so the mover will not keep trying to push into a wall, which could lead to a huge velocity
accumulation otherwise.

### Geometric mover sample

The **Character : Geometric Mover** sample shows all these functions being used together. There is a
`GeometricMover` you can use as a starting point. It also includes other common character features
such as acceleration and friction, jumping, and a pogo stick.

## Dynamic mover

The dynamic mover uses a regular rigid body and moves it around using specialized joint constraints.

By using a rigid body, collisions with other dynamic bodies in the world become more natural and
interactive than the geometric mover.

The dynamic mover can use any shape you like, but I recommend sticking with a capsule. However, feel
free to experiment and let me know the results you get.

Since it is a regular rigid body, it automatically gets contact handling and continuous collision
detection. So there is no need for functions to cast or collide like the geometric mover. On the
other hand it is important to have some fine control over the rigid body so it is responsive to
player input. For this I have developed two new joint types that work together: a mover joint and a
pogo joint.

@anchor mover-joint

### Mover joint

The mover joint is connected between some static ground body and the mover. It is similar to the
motor joint except it only accepts velocity commands. The joint drives the linear velocity of the
mover relative to the ground body toward a target velocity in world coordinates. It does not affect
rotation.

Additionally it has separate x and y maximum force values. This lets the joint use a horizontal
force for player control, while letting gravity control the vertical axis. An axis with zero maximum
force is free.

```c
b2MoverJointDef jointDef = b2DefaultMoverJointDef();
jointDef.base.bodyIdA = myGroundId;
jointDef.base.bodyIdB = myMoverId;
jointDef.base.collideConnected = true;
jointDef.maxVelocityForce = (b2Vec2){70.0f, 0.0f};

b2JointId myMoverJointId = b2CreateMoverJoint(myWorldId, &jointDef);
```

Set `collideConnected` so the mover still collides with the ground it is attached to.

Update the target velocity every time step from player input. You can also change the maximum force,
such as using a smaller force for air control.

```c
b2MoverJoint_SetLinearVelocity(myMoverJointId, desiredVelocity);
b2MoverJoint_SetMaxVelocityForce(myMoverJointId, (b2Vec2){airForce, 0.0f});
```

The target velocity is relative to body A. To have the mover ride a moving platform, recreate the
joint with the platform as body A.

@anchor pogo-joint

### Pogo joint

The pogo joint is a key element of the dynamic mover. It creates a damping spring between the
capsule and the ground, smoothing traversal over bumps. This spring is designed to avoid feeding
velocity into the rigid body capsule. Also, there are separate limits for compression and tension so
it sticks the mover to the ground only when desired.

Body A is the ground under the mover and body B is the mover. The spring length is measured along the
y-axis of frame B and the spring force is applied along the ground normal. The compression force
pushes the mover up from the ground. The tension force sticks the mover to the ground. Set the
tension force to zero while jumping so the pogo doesn't pull the mover back down.

![Pogo Joint](images/pogo.png)

The pogo is designed to be recreated every time step based on user ray casts. This allows custom
filtering, multiple ray casts, etc. The performance impact of recreating the joint is minor since
joints are pooled. Carry the impulse and speed from the old joint into the new one so the spring
stays smooth.

```c
float impulse = 0.0f;
float speed = 0.0f;
if (b2Joint_IsValid(myPogoId))
{
    impulse = b2PogoJoint_GetImpulse(myPogoId);
    speed = b2PogoJoint_GetCurrentSpeed(myPogoId);
    b2DestroyJoint(myPogoId);
    myPogoId = b2_nullJointId;
}

// Ray cast down from the mover
b2RayResult result = b2World_CastRayClosest(myWorldId, origin, translation, filter);
if (result.hit)
{
    b2BodyId groundId = b2Shape_GetBody(result.shapeId);

    b2PogoJointDef jointDef = b2DefaultPogoJointDef();
    jointDef.base.bodyIdA = groundId;
    jointDef.base.bodyIdB = myMoverId;
    jointDef.base.localFrameA.p = b2Body_GetLocalPoint(groundId, result.point);
    jointDef.base.localFrameB.p = myFootPoint;
    jointDef.base.collideConnected = true;
    jointDef.normal = result.normal;
    jointDef.restLength = 0.9f;
    jointDef.hertz = 5.0f;
    jointDef.dampingRatio = 0.8f;
    jointDef.maxCompressionForce = 100.0f * moverWeight;
    jointDef.maxTensionForce = jumping ? 0.0f : 100.0f * moverWeight;
    jointDef.impulse = impulse;
    jointDef.velocity = speed;

    myPogoId = b2CreatePogoJoint(myWorldId, &jointDef);
}
```

You can read the current pogo length with `b2PogoJoint_GetCurrentLength()`, for example to tell if
the mover is on the ground.

### Dynamic mover sample

See the **Character : Dynamic Mover** sample for details. There is a `DynamicMover` class that you
can use as a starting point. I also made a [video](https://www.youtube.com/watch?v=MWnTQUKUc0s) that
demonstrates the dynamic mover.

## Choosing a mover

I recommend the geometric mover for networked games where rollback is needed. It is also appropriate
for games where physics interaction is not desired.

The dynamic mover is aimed at games that want high fidelity physics interactions. I recommend it for
single player games because networking detailed physics interactions is challenging.