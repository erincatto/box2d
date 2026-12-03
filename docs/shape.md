# Shapes {#shapes}

A body may have zero or more shapes. A body with multiple shapes is called a *compound body*.

Shapes hold the following:

- geometry
- density, friction, restitution, rolling resistance
- user material id
- tangent speed
- collision filtering flags
- parent body id
- user data
- sensor flag

## Shape creation and geometry

Shapes are created by initializing a shape definition and a shape primitive. These are passed to a
creation function specific to each shape type.

```c
b2ShapeDef shapeDef = b2DefaultShapeDef();
shapeDef.density = 10.0f;
shapeDef.material.friction = 0.7f;

b2Polygon box = b2MakeBox(0.5f, 1.0f);
b2ShapeId myShapeId = b2CreatePolygonShape(myBodyId, &shapeDef, &box);
```

This creates a polygon and attaches it to the body. You do not need to store the shape id since the
shape will automatically be destroyed when the parent body is destroyed. However, you may wish to
store the shape id if you plan to change properties on it later.

You can create multiple shapes on a single body. They all can contribute to the mass properties of
the body. These shapes never collide with each other and may overlap.

You can destroy a shape on the parent body. You may do this to model a breakable object. Otherwise
you can just leave the shape alone and let the body destruction take care of destroying the attached
shapes.

```c
bool updateBodyMass = false;
b2DestroyShape(myShapeId, updateBodyMass);
```

Material properties such as density, friction, and restitution are associated with shapes instead of
bodies. Since you can attach multiple shapes to a body, this allows for more possible setups. For
example, you can make a car that is heavier in the back.

## Density

The shape density is used to compute the mass properties of the parent body. The density can be zero
or positive. You should generally use similar densities for all your shapes. This will improve
stacking stability.

Usually you should set the density in the shape definition.

```c
b2ShapeDef shapeDef = b2DefaultShapeDef();
shapeDef.density = 33.0f;
```

You can change the density after creation and optionally update the body mass properties
immediately. Keep in mind that body mass property computation has a cost that grows proportional to
the number of shapes on the body.

```c
bool updateBodyMass = true;
b2Shape_SetDensity(myShapeId, 5.0f, updateBodyMass);
```

## Surface material

Surface properties are combined in a `b2SurfaceMaterial` structure. This is mainly a convenience
because game editing environments tend to bundle material properties.

```c
b2SurfaceMaterial myMaterial = b2DefaultSurfaceMaterial();
myMaterial.restitution = 0.4f;
```

## Friction

Friction is used to make objects slide along each other realistically. Box2D supports static and
dynamic friction, but uses the same parameter for both. Box2D attempts to simulate friction
accurately and the friction strength is proportional to the normal force. This is called [Coulomb
friction](https://en.wikipedia.org/wiki/Friction). The friction parameter is usually set between 0
and 1, but can be any non-negative value. A friction value of 0 turns off friction and a value of 1
makes the friction strong. When the friction force is computed between two shapes, Box2D must
combine the friction parameters of the two parent shapes. This is done with the [geometric
mean](https://en.wikipedia.org/wiki/Geometric_mean):

```c
float mixedFriction = sqrtf(b2Shape_GetFriction(shapeIdA) * b2Shape_GetFriction(shapeIdB));
```

If one shape has zero friction then the mixed friction will be zero.

## Restitution {#restitution}

[Restitution](https://en.wikipedia.org/wiki/Coefficient_of_restitution) is used to make objects
bounce. The restitution value is usually set to be between 0 and 1. Consider dropping a ball on a
table. A value of zero means the ball won't bounce. This is called an *inelastic* collision. A value
of one means the ball's velocity will be exactly reflected. This is called a *perfectly elastic*
collision. Restitution is combined using the following formula.

```c
float restitutionA = b2Shape_GetRestitution(shapeIdA);
float restitutionB = b2Shape_GetRestitution(shapeIdB);
float mixedRestitution = b2MaxFloat(restitutionA, restitutionB);
```

Restitution is combined this way so that you can have a bouncy super ball without having a bouncy
floor.

When a shape develops multiple contacts, restitution is simulated approximately. This is because
Box2D uses a sequential solver. Box2D also uses inelastic collisions when the collision velocity is
small. This is done to prevent jitter. See `b2WorldDef::restitutionThreshold`.

Restitution is solved after the main solver pass using the pre-solve approach velocity. It uses an
iterative loop across all awake bodies. You can control the number of iterations in the world
definition.

```c
// Number of restitution iterations. A higher number can improve accuracy.
worldDef.restitutionIterations = 2;
```

## Rolling resistance

Normally in a physics engine a circle or sphere will seem to roll forever on a flat plane. There can
be friction, but without slipping this doesn't remove energy, so the circle keeps rolling.

Realistic rolling involves some flattening of the contact patch. This leads to rolling resistance
that makes round shapes slow down. The slow down is proportional to the relative size of the contact
patch, which in turn is proportional to the vertical force.

Box2D simulates rolling resistance using a non-dimensional parameter. The maximum torque is computed
using that parameter, the shape radius, and the contact normal forces.

```c
max_torque = rolling_resistance * radius * normal_force
```

Then rolling resistance applies a constraint to drive the relative angular velocity to zero, but the
effort is capped by the maximum torque computed above.

This means a circle can stop rolling, even when on an inclined surface.

## User material id

Shapes hold a user material id. This number can be used for whatever you like. Typically it is used
to identify surface type, such as rock, sand, or wood. Then collision queries and events can be used
to play the appropriate sounds.

The material is set during shape creation:

```c
shapeDef.material.userMaterialId = 24;
```

Later you can retrieve that material id. For example you can get the value from a ray cast:

```c
b2RayResult result = b2World_CastRayClosest( myWorldId, origin, translation, b2DefaultQueryFilter() );
if (result.hit == true)
{
    uint64_t surfaceType = b2Shape_GetUserMaterial(result.shapeId);
    MyPlaySound(result.point, surfaceType);
}
```

## Friction and restitution callbacks {#material-callbacks}

Advanced users can override friction and restitution mixing using b2FrictionCallbackFcn and
b2RestitutionCallbackFcn. These should be very lightweight functions because they are called
frequently. See the API reference for details.

```c
float MyFrictionCallback(float frictionA, uint64_t userMaterialIdA, float frictionB, uint64_t userMaterialIdB)
{
    if (userMaterialIdA > userMaterialIdB)
    {
        return frictionA;
    }

    return frictionB;
}

b2WorldDef worldDef = b2DefaultWorldDef();
worldDef.frictionCallback = MyFrictionCallback;
```

## Tangent speed

You can assign a tangent speed to a shape. This allows you to use a shape as a conveyor belt. This
effect is basically free in the solver and can be useful in some cases.

```c
conveyorBeltShapeDef.material.tangentSpeed = 10.0f;
```

See the **Shapes : Conveyor Belt** sample for details.

## Filtering {#filtering}

Collision filtering allows you to efficiently prevent collision between shapes. For example, say you
make a character that rides a bicycle. You want the bicycle to collide with the terrain and the
character to collide with the terrain, but you don't want the character to collide with the bicycle
(because they must overlap). Box2D supports such collision filtering using categories, masks, and
groups.

Box2D supports 64 collision categories. For each shape you can specify which category it belongs to.
You can also specify what other categories this shape can collide with. For example, you could
specify in a multiplayer game that players don't collide with each other. Rather than identifying
all the situations where things should not collide, I recommend identifying all the situations where
things should collide. This way you don't get into situations where you are using [double
negatives](https://en.wikipedia.org/wiki/Double_negative). You can specify which things can collide
using mask bits. For example:

```c
enum MyCategories
{
    PLAYER = 0x00000002,
    MONSTER = 0x00000004,
};

b2ShapeDef playerShapeDef = b2DefaultShapeDef();
b2ShapeDef monsterShapeDef = b2DefaultShapeDef();
playerShapeDef.filter.categoryBits = PLAYER;
monsterShapeDef.filter.categoryBits = MONSTER;

// Players collide with monsters, but not with other players
playerShapeDef.filter.maskBits = MONSTER;

// Monsters collide with players and other monsters
monsterShapeDef.filter.maskBits = PLAYER | MONSTER;
```

Here is the rule for a collision to occur:

```c
uint64_t catA = shapeA.filter.categoryBits;
uint64_t maskA = shapeA.filter.maskBits;
uint64_t catB = shapeB.filter.categoryBits;
uint64_t maskB = shapeB.filter.maskBits;

if ((catA & maskB) != 0 && (catB & maskA) != 0)
{
    // shapes can collide
}
```

Another filtering feature is *collision group*. Collision groups let you specify a group index. You
can have all shapes with the same group index always collide (positive index) or never collide
(negative index). Group indices are usually used for things that are somehow related, like the parts
of a bicycle. In the following example, shape1 and shape2 always collide, but shape3 and shape4
never collide.

```c
shape1Def.filter.groupIndex = 2;
shape2Def.filter.groupIndex = 2;
shape3Def.filter.groupIndex = -8;
shape4Def.filter.groupIndex = -8;
```

Collisions between shapes of different group indices are filtered according to the category and mask
bits. If two shapes have the same non-zero group index, then this overrides the category and mask.
Collision groups have a higher priority than categories and masks.

Note that additional collision filtering occurs automatically in Box2D. Here is a list:

- A shape on a static body can only collide with a dynamic body.
- A shape on a kinematic body can only collide with a dynamic body.
- Shapes on the same body never collide with each other.
- You can optionally enable/disable collision between bodies connected by a joint.

Sometimes you might need to change collision filtering after a shape has already been created. You
can get and set the `b2Filter` structure on an existing shape using `b2Shape_GetFilter()` and
`b2Shape_SetFilter()`. Changing the filter is expensive because it causes contacts to be destroyed.

## Chain shapes {#chain-shapes}

The chain shape provides an efficient way to connect many line segments together to construct your
static game worlds. Chain shapes automatically eliminate ghost collisions and provide one-sided
collision.

If you don't care about ghost collisions, you can create a bunch of two-sided segment shapes. The
performance is similar.

The simplest way to use chain shapes is to create loops. Simply provide an array of vertices.

```c
b2Vec2 points[4] = {
    {1.7f, 0.0f},
    {1.0f, 0.25f},
    {0.0f, 0.0f},
    {-1.7f, 0.4f}};

b2ChainDef chainDef = b2DefaultChainDef();
chainDef.points = points;
chainDef.pointCount = 4;
chainDef.isLoop = true;

b2ChainId myChainId = b2CreateChain(myBodyId, &chainDef);

// Later ...
b2DestroyChain(myChainId);

// Nullify id for safety
myChainId = b2_nullChainId;
```

The segment normal depends on the winding order. A counter-clockwise winding order orients the
normal outwards and a clockwise winding order orients the normal inwards.

![Chain Shape Outwards Loop](images/chain_loop_outwards.svg)

![Chain Shape Inwards Loop](images/chain_loop_inwards.svg)

You may have a scrolling game world and would like to connect several chains together. You can
connect chains together using ghost points. For example:

```c
b2Vec2 points[18];
float x = 9.0f;
for ( int i = 0; i < 18; ++i )
{
    points[i] = (b2Vec2){ x, 0.0f };
    x -= 1.0f;
}

b2ChainDef chainDef = b2DefaultChainDef();
chainDef.points = points;
chainDef.pointCount = 18;
chainDef.ghost1 = (b2Vec2){ 10.0f, 0.0f };
chainDef.ghost2 = (b2Vec2){ -9.0f, 0.0f };
chainDef.isLoop = false;

b2CreateChain( groundId, &chainDef );
```

Presumably you would create additional open chains with overlapping ghost regions for a fully ghost
collision reducing surface.

![Chain Shape](images/chain_shape.svg)

Self-intersection of chain shapes is not supported. It might work, it might not. The code that
prevents ghost collisions assumes there are no self-intersections of the chain. Also, very close
vertices can cause problems. Make sure all your points are more than about a centimeter apart.

![Self Intersection is Bad](images/self_intersect.svg)

Each segment in the chain is created as a `b2ChainSegment` shape on the body. If you have the shape
id for a chain segment shape, you can get the owning chain id. This will return `b2_nullChainId` if
the shape is not a chain segment.

```c
b2ChainId chainId = b2Shape_GetParentChain(myShapeId);
```

You can create an orphaned chain segment directly via `b2CreateChainSegmentShape`. This is useful
for streaming or destructible terrain, per-segment lifetime control, or any case where you already
manage your own continuity data. The caller is responsible for supplying correct ghost vertices that
maintain smooth contact normals across adjacent segments. You can also update an orphaned segment
(or convert any shape to one) using `b2Shape_SetChainSegment`. However, this function cannot mutate
a segment that is owned by a chain shape.

```c
// Chain segments are one-sided. The collision normal points to the right of
// the segment direction (point1 -> point2), so this segment collides with
// shapes above it.
b2ChainSegment chainSegment;
chainSegment.ghost1 = (b2Vec2){  2.0f, 0.0f };
chainSegment.segment.point1 = (b2Vec2){  1.0f, 0.0f };
chainSegment.segment.point2 = (b2Vec2){ -1.0f, 0.0f };
chainSegment.ghost2 = (b2Vec2){ -2.0f, 0.0f };
chainSegment.chainId = B2_NULL_INDEX;

b2ShapeDef shapeDef = b2DefaultShapeDef();
b2ShapeId shapeId = b2CreateChainSegmentShape( myBodyId, &shapeDef, &chainSegment );

// Later, update ghost vertices in place.
chainSegment.ghost1 = (b2Vec2){ 3.0f, 0.5f };
b2Shape_SetChainSegment( shapeId, &chainSegment );
```

### Chains from polygons {#compute-chains}

Tile maps and level editors often produce static geometry as many small polygons. Every tile edge
that touches a neighbor is an internal edge that can cause ghost collisions, and every tile is a
separate shape in the broad-phase. `b2ComputeChains()` merges the polygons into chain loops that
follow the outline of the solid region. This removes ghost collisions and improves performance.

![Tiles as polygons](images/compute_chains_before.svg)

Shared edges cancel, T-junctions are split, and collinear points are removed. What remains is one
chain loop per boundary. A hole in the tiles becomes an inner loop.

![Tiles merged into chains](images/compute_chains_after.svg)

```c
b2ChainResult result = b2ComputeChains( polygons, polygonCount, 0.01f );

for ( int i = 0; i < result.chainCount; ++i )
{
    b2ChainDef chainDef = b2DefaultChainDef();
    chainDef.points = result.chains[i].points;
    chainDef.pointCount = result.chains[i].count;
    chainDef.isLoop = true;
    b2CreateChain( groundId, &chainDef );
}

b2FreeChains( &result );
```

The polygons must have counter-clockwise winding, as `b2MakePolygon()` and `b2MakeBox()` produce.
The loops keep that winding, so the chain normals point out of the solid and into open space. This
holds for inner loops too, so a body inside the hole collides with the walls around it.

It is easiest to creat chain loops from the output, but it is possible to create open chains and connect them. This is useful for streaming large worlds. See the **Tile World** sample for details.

Vertices closer than the weld tolerance are merged. This absorbs small misalignment between tiles,
such as round-off from a level editor. The tolerance is never less than `B2_LINEAR_SLOP`. Polygon
radius is ignored, so rounded polygons produce a sharp outline.

Chain creation copies the points, so free the result with `b2FreeChains()` once the chains are
created. The Polygon Chains sample compares tiles against merged chains across many ghost collision scenarios.

## Sensors {#sensors}

Sometimes game logic needs to know when two shapes overlap yet there should be no collision
response. This is done by using sensors. A sensor is a shape that detects overlap but does not
produce a response.

You can flag any shape as being a sensor. Sensors may be static, kinematic, or dynamic. Remember
that you may have multiple shapes per body and you can have any mix of sensors and solid shapes.
Sensors can also detect other sensors. Sensor shapes have mass like regular shapes. You can set the
density to zero if you don't want a sensor to have mass.

```c
b2ShapeDef shapeDef = b2DefaultShapeDef();
shapeDef.isSensor = true;
```

For both sensors and non-sensors, sensor events must also be enabled. There is a performance cost to
generate sensor events, so they are disabled by default.

```c
shapeDef.enableSensorEvents = true;
```

Both shapes involved must have this flag set to true. This allows a game to disable a specific
sensor using `b2Shape_EnableSensorEvents`.

Sensors are processed at the end of the world step and generate begin and end events without delay.
User operations may cause overlaps to begin or end. These are processed the next time step. Such
operations include:

- destroying a body or shape
- changing a shape filter
- disabling or enabling a body
- setting a body transform
- disabling or enabling sensor events on a shape

Continuous collision sweeps fast shapes against static sensors, and bullets against sensors on any
body that isn't a bullet. So a fast shape passing through one of these sensors still generates a
begin event. The sensor itself is not swept. If you need reliable events for a fast moving sensor, I
recommend using a ray or shape cast. See [Sensors are not swept](@ref sensors-not-swept).

You can access the current sensor overlaps from the previous world step. Be careful because some
shape ids may be invalid due to a shape being destroyed. Use `b2Shape_IsValid` to ensure an
overlapping shape is still valid.

```cpp
// First determine the required array capacity to hold all the overlapping shape ids.
int capacity = b2Shape_GetSensorCapacity( sensorShapeId );
std::vector<b2ShapeId> overlaps;
overlaps.resize( capacity );

// Now get all overlaps and record the actual count
int count = b2Shape_GetSensorData( sensorShapeId, overlaps.data(), capacity );
overlaps.resize( count );

for ( int i = 0; i < count; ++i )
{
    b2ShapeId visitorId = overlaps[i];

    // Ensure the visitorId is valid
    if ( b2Shape_IsValid( visitorId ) == false )
    {
        continue;
    }

    // process overlap using game logic
}
```

Sensor overlap can also be determined using [sensor events](@ref sensor-events).

> [!note]
> A shape cannot start or stop being a sensor. Such a feature would break sensor events,
> potentially causing bugs in game logic.
