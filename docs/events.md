# Events {#events}

Box2D reports what happened during a time step using events. After each call to `b2World_Step()`
you can get body, contact, sensor, and joint events from the world. Event data is stored in
contiguous arrays, so it is cache friendly and much more efficient than polling bodies and shapes.

Box2D limits the usage of callbacks as much as possible to avoid bugs, simplify control flow,
improve performance, and maintain determinism. Events make this possible.

## Processing events

All event types follow the same rules:

- Body move events are always generated. The other event types are disabled by default. Enable only
  the events you need because they have a performance cost.
- The event arrays are reset at the start of every `b2World_Step()`. Process events after the world
  step and before other game logic. Otherwise you may be accessing orphaned/invalid data.
- End events may refer to shapes that were destroyed. Check ids with `b2Shape_IsValid()` before
  using them.
- Events are reported in a deterministic order, independent of the worker count.

If you step the world more than once per frame, such as in a fixed time step loop, read the events
after every step. Otherwise events from the earlier steps are lost and you may see an end touch
event without the matching begin touch event.

```c
while (accumulator >= timeStep)
{
    b2World_Step(myWorldId, timeStep, subStepCount);
    ProcessContactEvents(b2World_GetContactEvents(myWorldId));
    ProcessSensorEvents(b2World_GetSensorEvents(myWorldId));
    accumulator -= timeStep;
}
```

## Body events {#body-events}

While you can gather transforms from all your bodies after every time step, this is inefficient.
Many bodies may not have moved because they are sleeping. Also iterating across many bodies will
have lots of cache misses.

Box2D provides `b2BodyEvents` that you can access after every call to `b2World_Step()` to get an
array of body movement events.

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

See the **Events : Body Move** sample for more details.

## Contact events {#contact-events}

Contact events tell you when shapes begin and end touching and when they hit each other hard.
You can access all contact events in a single data structure. This is much more efficient than
using functions like `b2Body_GetContactData()`.

```c
b2ContactEvents contactEvents = b2World_GetContactEvents(myWorldId);
```

None of this data applies to sensors because they are handled separately. All events involve at
least one dynamic body.

There are three kinds of contact events:

1. Begin touch events
2. End touch events
3. Hit events

### Contact touch events

Begin and end touch events are disabled by default. Enable them with
`b2ShapeDef::enableContactEvents` or `b2Shape_EnableContactEvents()`. Only one of the two shapes
needs this flag. For example, you can enable contact events on the player and leave them disabled on
the level geometry.

```c
b2ShapeDef shapeDef = b2DefaultShapeDef();
shapeDef.enableContactEvents = true;
```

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

Begin and end touch events are always paired. An end touch event is only generated for a contact
that previously generated a begin touch event. Both events carry the same contact id, so you can use
it to match them up.

Continuous collision does not generate contact events. Instead they are generated the next time
step. See [Contact event timing](@ref contact-event-timing).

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

Hit events are disabled by default. Enable them with `b2ShapeDef::enableHitEvents` or
`b2Shape_EnableHitEvents()`. Like touch events, only one of the two shapes needs this flag. I
recommend you only enable this for shapes that need hit events because it creates some overhead.
Box2D also only reports hit events that have an approach speed larger than
`b2WorldDef::hitEventThreshold`.

See the **Events : Contact** sample for more details.

## Sensor events {#sensor-events}

Sensor events are the best way to get information about [sensor](@ref sensors) overlaps. Sensor
events are disabled by default, even for sensor shapes. Enable them with
`b2ShapeDef::enableSensorEvents` or `b2Shape_EnableSensorEvents()`. Both the sensor shape and the
visiting shape must have this flag set to true. This allows a game to disable a specific sensor or
make a specific shape invisible to sensors.

```c
b2ShapeDef shapeDef = b2DefaultShapeDef();
shapeDef.enableSensorEvents = true;
```

There are events for when a shape begins to overlap with a sensor.

```c
b2SensorEvents sensorEvents = b2World_GetSensorEvents(myWorldId);
for (int i = 0; i < sensorEvents.beginCount; ++i)
{
    b2SensorBeginTouchEvent* beginTouch = sensorEvents.beginEvents + i;
    void* myUserData = b2Shape_GetUserData(beginTouch->visitorShapeId);
    // process begin event
}
```

And there are events when a shape stops overlapping with a sensor. Be careful with end touch events
because they may be generated when shapes are destroyed. Test the shape ids with `b2Shape_IsValid`.

```c
for (int i = 0; i < sensorEvents.endCount; ++i)
{
    b2SensorEndTouchEvent* endTouch = sensorEvents.endEvents + i;
    if (b2Shape_IsValid(endTouch->visitorShapeId))
    {
        void* myUserData = b2Shape_GetUserData(endTouch->visitorShapeId);
        // process end event
    }
}
```

Sensors are processed at the end of the world step and generate begin and end events without delay.
User operations that cause overlaps to begin or end are processed the next time step. See
[Sensors](@ref sensors) for the list of these operations and for how continuous collision interacts
with sensors.

See the **Events : Sensor Funnel** and **Events : Sensor Types** samples for more details.

## Joint events {#joint-events}

You can use joint force and torque thresholds to get joint events when those thresholds are
exceeded. This can be more convenient than polling. The thresholds default to `FLT_MAX`, so joints
don't generate events unless you set a threshold.

```c
jointDef.base.forceThreshold = forceThreshold;
jointDef.base.torqueThreshold = torqueThreshold;
```

You can also change the thresholds later with `b2Joint_SetForceThreshold()` and
`b2Joint_SetTorqueThreshold()`.

Then after calling `b2World_Step` you can process the joint events. For example, you can destroy the
joints that exceeded the threshold.

```c
b2JointEvents events = b2World_GetJointEvents( myWorldId );
for ( int i = 0; i < events.jointCount; ++i )
{
    const b2JointEvent* event = events.jointEvents + i;
    if ( b2Joint_IsValid( event->jointId ) )
    {
        b2DestroyJoint( event->jointId );
    }
}
```

See the **Events : Joint** sample for more details.
