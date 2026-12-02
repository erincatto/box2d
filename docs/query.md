# Spatial Queries {#spatial}

Spatial queries allow you to inspect the world geometrically. There are overlap queries, ray-casts,
and shape-casts. These allow you to do things like:

- find a treasure chest near the player
- shoot a laser beam and destroy all asteroids in the path
- throw a grenade that is represented as a circle moving along a parabolic path

## Overlap queries

Sometimes you want to determine all the shapes in a region. The world has a fast log(N) method for
this using the broad-phase data structure. Box2D provides these overlap tests:

- axis-aligned bounding box (AABB) overlap
- shape proxy overlap

### Query filtering

A basic understanding of query filtering is needed before considering the specific queries. Shape
versus shape filtering was discussed [here](@ref filtering). A similar setup is used for queries.
This lets your queries only consider certain categories of shapes, it also lets your shapes ignore
certain queries.

Just like shapes, queries themselves can have a category. For example, you can have a `CAMERA` or
`PROJECTILE` category.

```c
enum MyCategories
{
    STATIC = 0x00000001,
    PLAYER = 0x00000002,
    MONSTER = 0x00000004,
    WINDOW = 0x00000008,
    CAMERA = 0x00000010,
    PROJECTILE = 0x00000020,
};

// Grenades collide with the static world, monsters, and windows but
// not players or other projectiles.
b2QueryFilter grenadeFilter;
grenadeFilter.categoryBits = PROJECTILE;
grenadeFilter.maskBits = STATIC | MONSTER | WINDOW;

// The view collides with the static world, monsters, and players.
b2QueryFilter viewFilter;
viewFilter.categoryBits = CAMERA;
viewFilter.maskBits = STATIC | PLAYER | MONSTER;
```

If you want to query everything you can use `b2DefaultQueryFilter()`.

### AABB overlap

You provide an AABB in world coordinates and an implementation of `b2OverlapResultCallbackFcn()`.
The world calls your function with each shape whose AABB overlaps the query AABB. Return true to
continue the query, otherwise return false. For example, the following code finds all the shapes
that potentially intersect a specified AABB and wakes up all of the associated bodies.

```c
bool MyOverlapCallback(b2ShapeId shapeId, void* context)
{
    b2BodyId bodyId = b2Shape_GetBody(shapeId);
    b2Body_SetAwake(bodyId, true);

    // Return true to continue the query.
    return true;
}

// Elsewhere ...
b2AABB aabb;
aabb.lowerBound = (b2Vec2){-1.0f, -1.0f};
aabb.upperBound = (b2Vec2){1.0f, 1.0f};
b2QueryFilter filter = b2DefaultQueryFilter();
b2World_OverlapAABB(myWorldId, b2Pos_zero, aabb, filter, MyOverlapCallback, &myGame);
```

The query geometry is relative to the `b2Pos` origin. Near the world origin pass `b2Pos_zero` and
world coordinates, as here. The origin matters for [large worlds](@ref large-worlds), where it keeps
distant queries precise.

Do not make any assumptions about the order of the callback. The order shapes are returned to your
callback may seem arbitrary.

### Shape overlap

The AABB overlap is very fast but not very accurate because it only considers the shape bounding
box. If you want an accurate overlap test, you can use a shape overlap query.

The overlap function uses a `b2ShapeProxy` which is an abstract shape consisting of some points and
a radius. You can think of it as a cloud of circles that has been _shrink wrapped_. This can
represent a point, a circle, a line segment, a capsule, a polygon, a rounded rectangle, and so on.
The helper function `b2MakeProxy` takes an array of points and a radius.

In this example, I'm creating a shape proxy from a circle and then calling `b2World_OverlapShape()`.
This takes a `b2OverlapResultCallbackFcn()` to receive results and control the search progress.

```c
b2Circle circle = {b2Vec2_zero, 0.2f};
b2ShapeProxy proxy = b2MakeProxy(&circle.center, 1, circle.radius);
b2World_OverlapShape(myWorldId, b2Pos_zero, &proxy, grenadeFilter, MyOverlapCallback, &myGame);
```

## Ray-casts {#ray-casts}

You can use ray-casts to do line-of-sight checks, fire guns, etc. You perform a ray-cast by
implementing the `b2CastResultCallbackFcn()` callback function and providing the origin point and
translation. The world calls your function with each shape hit by the ray. Your callback is provided
with the shape, the point of intersection, the unit normal vector, and the fractional distance along
the ray. You cannot make any assumptions about the order of the points sent to the callback. The
callback may receive points that are further away before receiving points that are closer.

You control the continuation of the ray-cast by returning a fraction. Returning a fraction of zero
indicates the ray-cast should be terminated. A fraction of one indicates the ray-cast should
continue as if no hit occurred. If you return the fraction from the argument list, the ray will be
clipped to the current intersection point. So you can ray-cast any shape, ray-cast all shapes, or
ray-cast the closest shape by returning the appropriate fraction.

You may also return a fraction of -1 to filter the shape. Then the ray-cast will proceed as if the
shape does not exist.

Here is an example:

```c
// This struct captures the closest hit shape
typedef struct MyRayCastContext
{
    b2ShapeId shapeId;
    b2Pos point;
    b2Vec2 normal;
    float fraction;
} MyRayCastContext;

float MyCastCallback(b2ShapeId shapeId, b2Pos point, b2Vec2 normal, float fraction, void* context)
{
    MyRayCastContext* myContext = context;
    myContext->shapeId = shapeId;
    myContext->point = point;
    myContext->normal = normal;
    myContext->fraction = fraction;
    return fraction;
}

// Elsewhere ...
MyRayCastContext context = {0};
b2Vec2 origin = {-1.0f, 0.0f};
b2Vec2 end = {3.0f, 1.0f};
b2Vec2 translation = b2Sub(end, origin);
b2World_CastRay(myWorldId, b2ToPos(origin), translation, viewFilter, MyCastCallback, &context);
```

Ray-cast results may be delivered in an arbitrary order. This doesn't affect the result for closest
point ray-casts (except in ties). When you are collecting multiple hits along the ray, you may want
to sort them according to the hit fraction. See the **Collision : Cast World** sample for details.

## Shape-casts

Shape-casts are similar to ray-casts. You can view a ray-cast as tracing a point along a line. A
shape-cast allows you to trace a shape along a line. Like the shape overlap query, the shape cast
uses a `b2ShapeProxy` to represent an arbitrary shape.

```c
// This struct captures the closest hit shape
typedef struct MyRayCastContext
{
    b2ShapeId shapeId;
    b2Pos point;
    b2Vec2 normal;
    float fraction;
} MyRayCastContext;

float MyCastCallback(b2ShapeId shapeId, b2Pos point, b2Vec2 normal, float fraction, void* context)
{
    MyRayCastContext* myContext = context;
    myContext->shapeId = shapeId;
    myContext->point = point;
    myContext->normal = normal;
    myContext->fraction = fraction;
    return fraction;
}

// Elsewhere ...
MyRayCastContext context = {0};
b2Circle circle = {{-1.0f, 0.0f}, 0.05f};
b2ShapeProxy proxy = b2MakeProxy(&circle.center, 1, circle.radius);
b2Vec2 translation = {10.0f, -5.0f};
b2World_CastShape(myWorldId, b2Pos_zero, &proxy, translation, grenadeFilter, MyCastCallback, &context);
```

Otherwise, shape-casts are set up similarly to ray-casts. You can expect shape-casts to generally be
slower than ray-casts. So only use a shape-cast if a ray-cast won't do.

Just like ray-casts, shape-cast results may be sent to the callback in any order. If you need
multiple sorted results, you will need to write some code to collect and sort the results.
