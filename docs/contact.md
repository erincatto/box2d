# Contacts {#contacts}

Contacts are internal objects created by Box2D to manage collision between pairs of shapes. They are
fundamental to rigid body simulation in games.

## Terminology

Contacts have a fair bit of terminology that is important to review.

### contact point

A contact point is a point where two shapes touch. Box2D approximates contact with a small number of
points. Specifically, contact between two shapes has 0, 1, or 2 points. This is possible because
Box2D uses convex shapes.

### contact normal

A contact normal is a unit vector that points from one shape to another. By convention, the normal
points from shapeA to shapeB.

### contact separation

Separation is the opposite of penetration. Separation is negative when shapes overlap.

### contact manifold

Contact between two convex polygons may generate up to 2 contact points. Both of these points use
the same normal, so they are grouped into a contact manifold, which is an approximation of a
continuous region of contact.

### normal impulse

The normal force is the force applied at a contact point to prevent the shapes from penetrating. For
convenience, Box2D uses impulses. The normal impulse is just the normal force multiplied by the time
step. Since Box2D uses sub-stepping, this is the sub-step time step.

### tangent impulse

The tangent force is generated at a contact point to simulate friction. For convenience, this is
stored as an impulse.

### contact point id

Box2D tries to re-use the contact impulse results from a time step as the initial guess for the next
time step. Box2D uses contact point ids to match contact points across time steps. The ids contain
geometric feature indices that help to distinguish one contact point from another.

### speculative contact

When two shapes are close together, Box2D will create up to two contact points even if the shapes
are not touching. This lets Box2D anticipate collision to improve behavior. Speculative contact
points have positive separation.

## Contact lifetime

Contacts are created when two shapes' AABBs (bounding boxes) begin to overlap. Sometimes collision
filtering will prevent the creation of contacts. Contacts are destroyed when the AABBs cease to
overlap.

So you might gather that there may be contacts created for shapes that are not touching (just their
AABBs). Well, this is correct. It's a \"chicken or egg\" problem. We don't know if we need a contact
object until one is created to analyze the collision. We could delete the contact right away if the
shapes are not touching, or we can just wait until the AABBs stop overlapping. Box2D takes the
latter approach because it lets the system cache information to improve performance.

## Contact recycling {#contact-recycling}

Performance is improved by recycling contact data across time steps. This is called _contact
recycling_. It has a large impact on performance and also improves stacking stability.

Contact recycling considers the relative movement between shapes and adjusts the contact point
separation to account for the movement. If the relative movement is larger than the _contact
recycling distance_, or either body has rotated more than about 11 degrees since the contact points
were computed, then the contact points are computed from scratch.

Sometimes stacks of objects can become too stable. You can adjust the recycling distance to tune
stability:

```c
// Set the recycling distance to 1 centimeter.
b2World_SetContactRecycleDistance(myWorldId, 0.01f);
```

The default is 5 centimeters. This value makes a good trade-off between performance and realistic
simulation.

You can completely disable contact recycling by setting it to zero. I don't recommend this.
Performance and stability will drop significantly. A better option is to disable recycling on
specific bodies as needed.

```c
// Disable contact recycling for a single body.
bodyDef.enableContactRecycling = false;
```

A contact is only recycled when both bodies have recycling enabled, so disabling it on either body
is enough.

> [!note]
> Recycled contacts skip friction and restitution updates. They also skip pre-solve
> callbacks.

Cargo resting on a rotating body can drift when its contact is recycled. See
[Known Limitations](@ref recycling-drift).

## Contact data

As mentioned before, the contact is created and destroyed by Box2D automatically. Contact data is
not created by the user. However, you are able to access the contact data.

You can get contact data from shapes or bodies. The contact data on a shape is a subset of the
contact data on a body. The contact data is only returned for touching contacts. Contacts that are
not touching provide no meaningful information for an application.

Contact data is returned in arrays. So first you can ask a shape or body how much space you'll need
in your array. This number is conservative and the actual number of contacts you'll receive may be
less than this number, but never more.

```c
int shapeContactCapacity = b2Shape_GetContactCapacity(myShapeId);
int bodyContactCapacity = b2Body_GetContactCapacity(myBodyId);
```

You could allocate array space to get all the contact data in all cases, or you could use a fixed
size array and get a limited number of results.

```c
b2ContactData contactData[10];
int shapeContactCount = b2Shape_GetContactData(myShapeId, contactData, 10);
int bodyContactCount = b2Body_GetContactData(myBodyId, contactData, 10);
```

`b2ContactData` contains the two shape ids and the manifold.

```c
for (int i = 0; i < bodyContactCount; ++i)
{
    b2ContactData* data = contactData + i;
    printf("point count = %d\n", data->manifold.pointCount);
}
```

Getting contact data off shapes and bodies is not the most efficient way to handle contact data.
Instead you should use contact events.

Contact data also contains a `b2ContactId` you can use to track a contact over time.

```c
// Store a contact id.
b2ContactId myContactId = contactData[0].contactId;

// At some later time step.
if (b2Contact_IsValid( myContactId ))
{
    b2ContactData data = b2Contact_GetData( myContactId );
    // do stuff with data
}
```

## Contact events {#contact-events}

Contact events are available after each world step. Like sensor events these should be retrieved and
processed before performing other game logic. Otherwise you may be accessing orphaned/invalid data.

You can access all contact events in a single data structure. This is much more efficient than using
functions like `b2Body_GetContactData()`.

```c
b2ContactEvents contactEvents = b2World_GetContactEvents(myWorldId);
```

None of this data applies to sensors because they are handled separately. All events involve at
least one dynamic body.

There are three kinds of contact events:

1. Begin touch events
2. End touch events
3. Hit events

### Contact touch event

`b2ContactBeginTouchEvent` is recorded when two shapes begin touching. These contain the two shape
ids and the contact id.

```c
for (int i = 0; i < contactEvents.beginCount; ++i)
{
    b2ContactBeginTouchEvent* beginEvent = contactEvents.beginEvents + i;
    ShapesStartTouching(beginEvent->shapeIdA, beginEvent->shapeIdB);
}
```

`b2ContactEndTouchEvent` is recorded when two shapes stop touching. These contain the two shape ids
and the contact id. The contact has likely been destroyed, so make sure the contact id is valid
before using it to get contact data.

```c
for (int i = 0; i < contactEvents.endCount; ++i)
{
    b2ContactEndTouchEvent* endEvent = contactEvents.endEvents + i;

    // Use b2Shape_IsValid because a shape may have been destroyed
    if (b2Shape_IsValid(endEvent->shapeIdA) && b2Shape_IsValid(endEvent->shapeIdB))
    {
        ShapesStopTouching(endEvent->shapeIdA, endEvent->shapeIdB);
    }
}
```

Similar to `b2SensorEndTouchEvent`, `b2ContactEndTouchEvent` may be generated due to a user
operation, such as destroying a body or shape. These events are included with simulation events
after the next `b2World_Step`.

Shapes only generate begin and end touch events if `b2ShapeDef::enableContactEvents` is true.

Begin and end touch events are always paired. An end touch event is only generated for a contact
that previously generated a begin touch event. Both events carry the same contact id, so you can use
it to match them up.

The event arrays are reset at the start of every `b2World_Step`. If you step the world more than once
per frame, such as in a fixed time step loop, read the events after every step. Otherwise events from
the earlier steps are lost and you may see an end touch event without the matching begin touch event.

```c
while (accumulator >= timeStep)
{
    b2World_Step(myWorldId, timeStep, subStepCount);
    ProcessContactEvents(b2World_GetContactEvents(myWorldId));
    accumulator -= timeStep;
}
```

### Hit events

Typically in games you are mainly concerned about getting contact events for when two shapes collide
at a significant speed so you can play a sound and/or particle effect. Hit events are the answer for
this.

```c
for (int i = 0; i < contactEvents.hitCount; ++i)
{
    b2ContactHitEvent* hitEvent = contactEvents.hitEvents + i;
    if (hitEvent->approachSpeed > 10.0f)
    {
        // play sound
    }
}
```

Shapes only generate hit events if `b2ShapeDef::enableHitEvents` is true. I recommend you only
enable this for shapes that need hit events because it creates some overhead. Box2D also only
reports hit events that have an approach speed larger than `b2WorldDef::hitEventThreshold`.

## Contact filtering

Often in a game you don't want all objects to collide. For example, you may want to create a door
that only certain characters can pass through. This is called contact filtering, because some
interactions are filtered out.

Contact filtering is set up on shapes and is covered [here](@ref filtering).

## Advanced contact handling

### Custom filtering callback

For the best performance, use the contact filtering provided by `b2Filter`. However, in some cases
you may need custom filtering. You can do this by registering a custom filter callback that
implements `b2CustomFilterCallbackFcn()`.

```c
bool MyCustomFilter(b2ShapeId shapeIdA, b2ShapeId shapeIdB, void* context)
{
    MyGame* myGame = context;
    return myGame->WantsCollision(shapeIdA, shapeIdB);
}

// Elsewhere
b2World_SetCustomFilterCallback(myWorldId, MyCustomFilter, myGame);

// At shape creation
myShapeDef.enableCustomFiltering = true;
```

This function must be [thread-safe](https://en.wikipedia.org/wiki/Thread_safety) and must not read
from or write to the Box2D world. Otherwise you will get a [race
condition](https://en.wikipedia.org/wiki/Race_condition). See the `CustomFilter` sample for details.

### Pre-solve callback {#pre-solve}

This is called after collision detection, but before collision resolution. This gives you a chance
to disable or modify the contact manifold. For example, you can implement a one-sided platform using
this callback.

```c
void MyPreSolve(b2ShapeId shapeIdA, b2ShapeId shapeIdB, b2Manifold* manifold, void* context)
{
    MyGame* myGame = (MyGame*)context;

    if (myGame->IsHittingBelowPlatform(shapeIdA, shapeIdB, manifold))
    {
        // Disable collision by setting the point count to zero.
        manifold->pointCount = 0;
    }
}
```

You can also implement a pre-solve callback to disable continuous collision. Box2D doesn't use
contact manifolds for continuous collision, so this callback just provides the shapes, a point, and
normal.

```c
bool MyPreSolveContinuous(b2ShapeId shapeIdA, b2ShapeId shapeIdB, b2Pos point, b2Vec2 normal, void* context)
{
    MyGame* myGame = (MyGame*)context;

    if (myGame->AllowContinuous(shapeIdA, shapeIdB, point, normal) == false)
    {
        return false;
    }

    return true;  
}
```

Register these callbacks before simulation. Either can be null.

```c
// Elsewhere
b2World_SetPreSolveCallback(myWorldId, MyPreSolve, MyPreSolveContinuous, myGame);
```

The contact will be re-enabled each time through collision processing (unless recycled), so you will
need to disable the contact every time-step. This function must be thread-safe and must not read
from or write to the Box2D world. It is safe to read data on the shapes and bodies involved, but
don't modify them.

See `GhostCulling` sample for more details.
