// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

#include "test_macros.h"
#include "benchmarks.h"
#include "dynamic_tree.h"
#include "joint.h"
#include "physics_world.h"
#include "shape.h"
#include "solver_set.h"

#include "box2d/box2d.h"
#include "box2d/collision.h"
#include "box2d/constants.h"
#include "box2d/math_functions.h"

#include <float.h>
#include <stdio.h>

// This is a simple example of building and running a simulation
// using Box2D. Here we create a large ground box and a small dynamic
// box.
// There are no graphics for this example. Box2D is meant to be used
// with your rendering engine in your game engine.
int HelloWorld( void )
{
	// Construct a world object, which will hold and simulate the rigid bodies.
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = (b2Vec2){ 0.0f, -10.0f };

	b2WorldId worldId = b2CreateWorld( &worldDef );
	ENSURE( b2World_IsValid( worldId ) );

	// Define the ground body.
	b2BodyDef groundBodyDef = b2DefaultBodyDef();
	groundBodyDef.position = (b2Pos){ 0.0f, -10.0f };

	// Call the body factory which allocates memory for the ground body
	// from a pool and creates the ground box shape (also from a pool).
	// The body is also added to the world.
	b2BodyId groundId = b2CreateBody( worldId, &groundBodyDef );
	ENSURE( b2Body_IsValid( groundId ) );

	// Define the ground box shape. The extents are the half-widths of the box.
	b2Polygon groundBox = b2MakeBox( 50.0f, 10.0f );

	// Add the box shape to the ground body.
	b2ShapeDef groundShapeDef = b2DefaultShapeDef();
	b2CreatePolygonShape( groundId, &groundShapeDef, &groundBox );

	// Define the dynamic body. We set its position and call the body factory.
	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	bodyDef.position = (b2Pos){ 0.0f, 4.0f };
	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

	// Define another box shape for our dynamic body.
	b2Polygon dynamicBox = b2MakeBox( 1.0f, 1.0f );

	// Define the dynamic body shape
	b2ShapeDef shapeDef = b2DefaultShapeDef();

	// Set the box density to be non-zero, so it will be dynamic.
	shapeDef.density = 1.0f;

	// Override the default friction.
	shapeDef.material.friction = 0.3f;

	// Add the shape to the body.
	b2CreatePolygonShape( bodyId, &shapeDef, &dynamicBox );

	// Prepare for simulation. Typically we use a time step of 1/60 of a
	// second (60Hz) and 4 sub-steps. This provides a high quality simulation
	// in most game scenarios.
	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;

	b2Pos position = b2Body_GetPosition( bodyId );
	b2Rot rotation = b2Body_GetRotation( bodyId );

	// This is our little game loop.
	for ( int i = 0; i < 90; ++i )
	{
		// Instruct the world to perform a single step of simulation.
		// It is generally best to keep the time step and iterations fixed.
		b2World_Step( worldId, timeStep, subStepCount );

		// Now print the position and angle of the body.
		position = b2Body_GetPosition( bodyId );
		rotation = b2Body_GetRotation( bodyId );

		// printf("%4.2f %4.2f %4.2f\n", position.x, position.y, b2Rot_GetAngle(rotation));
	}

	// When the world destructor is called, all bodies and joints are freed. This can
	// create orphaned ids, so be careful about your world management.
	b2DestroyWorld( worldId );

	ENSURE( b2AbsFloat( position.x ) < 0.01f );
	ENSURE( b2AbsFloat( position.y - 1.00f ) < 0.01f );
	ENSURE( b2AbsFloat( b2Rot_GetAngle( rotation ) ) < 0.01f );

	return 0;
}

int EmptyWorld( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );
	ENSURE( b2World_IsValid( worldId ) == true );

	float timeStep = 1.0f / 60.0f;
	int32_t subStepCount = 1;

	for ( int32_t i = 0; i < 60; ++i )
	{
		b2World_Step( worldId, timeStep, subStepCount );
	}

	b2DestroyWorld( worldId );

	ENSURE( b2World_IsValid( worldId ) == false );

	return 0;
}

#define BODY_COUNT 10
int DestroyAllBodiesWorld( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );
	ENSURE( b2World_IsValid( worldId ) == true );

	int count = 0;
	bool creating = true;

	b2BodyId bodyIds[BODY_COUNT];
	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	b2Polygon square = b2MakeSquare( 0.5f );

	for ( int32_t i = 0; i < 2 * BODY_COUNT + 10; ++i )
	{
		if ( creating )
		{
			if ( count < BODY_COUNT )
			{
				bodyIds[count] = b2CreateBody( worldId, &bodyDef );

				b2ShapeDef shapeDef = b2DefaultShapeDef();
				b2CreatePolygonShape( bodyIds[count], &shapeDef, &square );
				count += 1;
			}
			else
			{
				creating = false;
			}
		}
		else if ( count > 0 )
		{
			b2DestroyBody( bodyIds[count - 1] );
			bodyIds[count - 1] = b2_nullBodyId;
			count -= 1;
		}

		b2World_Step( worldId, 1.0f / 60.0f, 3 );
	}

	b2Counters counters = b2World_GetCounters( worldId );
	ENSURE( counters.bodyCount == 0 );

	b2DestroyWorld( worldId );

	ENSURE( b2World_IsValid( worldId ) == false );

	return 0;
}

static int TestIsValid( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );
	ENSURE( b2World_IsValid( worldId ) );

	b2BodyDef bodyDef = b2DefaultBodyDef();

	b2BodyId bodyId1 = b2CreateBody( worldId, &bodyDef );
	ENSURE( b2Body_IsValid( bodyId1 ) == true );

	b2BodyId bodyId2 = b2CreateBody( worldId, &bodyDef );
	ENSURE( b2Body_IsValid( bodyId2 ) == true );

	b2DestroyBody( bodyId1 );
	ENSURE( b2Body_IsValid( bodyId1 ) == false );

	b2DestroyBody( bodyId2 );
	ENSURE( b2Body_IsValid( bodyId2 ) == false );

	b2DestroyWorld( worldId );

	ENSURE( b2World_IsValid( worldId ) == false );
	ENSURE( b2Body_IsValid( bodyId2 ) == false );
	ENSURE( b2Body_IsValid( bodyId1 ) == false );

	return 0;
}

#define WORLD_COUNT ( B2_MAX_WORLDS / 2 )

int TestWorldRecycle( void )
{
	_Static_assert( WORLD_COUNT > 0, "world count" );

	int count = 100;

	b2WorldId worldIds[WORLD_COUNT];

	for ( int i = 0; i < count; ++i )
	{
		b2WorldDef worldDef = b2DefaultWorldDef();
		for ( int j = 0; j < WORLD_COUNT; ++j )
		{
			worldIds[j] = b2CreateWorld( &worldDef );
			ENSURE( b2World_IsValid( worldIds[j] ) == true );

			b2BodyDef bodyDef = b2DefaultBodyDef();
			b2CreateBody( worldIds[j], &bodyDef );
		}

		for ( int j = 0; j < WORLD_COUNT; ++j )
		{
			float timeStep = 1.0f / 60.0f;
			int subStepCount = 1;

			for ( int k = 0; k < 10; ++k )
			{
				b2World_Step( worldIds[j], timeStep, subStepCount );
			}
		}

		for ( int j = WORLD_COUNT - 1; j >= 0; --j )
		{
			b2DestroyWorld( worldIds[j] );
			ENSURE( b2World_IsValid( worldIds[j] ) == false );
			worldIds[j] = b2_nullWorldId;
		}
	}

	return 0;
}

static bool CustomFilter( b2ShapeId shapeIdA, b2ShapeId shapeIdB, void* context )
{
	(void)shapeIdA;
	(void)shapeIdB;
	ENSURE( context == NULL );
	return true;
}

static void PreSolveStatic( b2ShapeId shapeIdA, b2ShapeId shapeIdB, b2Manifold* manifold, void* context )
{
	(void)shapeIdA;
	(void)shapeIdB;
	(void)manifold;
	(void)context;
}

// This test is here to ensure all API functions link correctly.
int TestWorldCoverage( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();

	b2WorldId worldId = b2CreateWorld( &worldDef );
	ENSURE( b2World_IsValid( worldId ) );

	b2World_EnableSleep( worldId, true );
	b2World_EnableSleep( worldId, false );
	bool flag = b2World_IsSleepEnabled( worldId );
	ENSURE( flag == false );

	b2World_EnableContinuous( worldId, false );
	b2World_EnableContinuous( worldId, true );
	flag = b2World_IsContinuousEnabled( worldId );
	ENSURE( flag == true );

	b2World_SetRestitutionThreshold( worldId, 0.0f );
	b2World_SetRestitutionThreshold( worldId, 2.0f );
	float value = b2World_GetRestitutionThreshold( worldId );
	ENSURE( value == 2.0f );

	b2World_SetHitEventThreshold( worldId, 0.0f );
	b2World_SetHitEventThreshold( worldId, 100.0f );
	value = b2World_GetHitEventThreshold( worldId );
	ENSURE( value == 100.0f );

	b2World_SetCustomFilterCallback( worldId, CustomFilter, NULL );
	b2World_SetPreSolveCallback( worldId, PreSolveStatic, NULL );

	b2Vec2 g = { 1.0f, 2.0f };
	b2World_SetGravity( worldId, g );
	b2Vec2 v = b2World_GetGravity( worldId );
	ENSURE( v.x == g.x );
	ENSURE( v.y == g.y );

	b2Explosion explosionDef = b2DefaultExplosion();
	b2World_Explode( worldId, &explosionDef );

	b2World_SetContactTuning( worldId, 10.0f, 2.0f, 4.0f );
	float hertz, dampingRatio, pushSpeed;
	b2World_GetContactTuning( worldId, &hertz, &dampingRatio, &pushSpeed );
	ENSURE( hertz == 10.0f && dampingRatio == 2.0f && pushSpeed == 4.0f );

	b2World_SetMaxLinearSpeed( worldId, 10.0f );
	value = b2World_GetMaxLinearSpeed( worldId );
	ENSURE( value == 10.0f );

	b2World_EnableWarmStarting( worldId, true );
	flag = b2World_IsWarmStartingEnabled( worldId );
	ENSURE( flag == true );

	int count = b2World_GetAwakeBodyCount( worldId );
	ENSURE( count == 0 );

	b2World_SetUserData( worldId, &value );
	void* userData = b2World_GetUserData( worldId );
	ENSURE( userData == &value );

	b2World_Step( worldId, 1.0f, 1 );

	b2DestroyWorld( worldId );

	return 0;
}

static int TestSensor( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );

	// Wall from x = 1 to x = 2
	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_staticBody;
	bodyDef.position.x = 1.5f;
	bodyDef.position.y = 11.0f;
	b2BodyId wallId = b2CreateBody( worldId, &bodyDef );
	b2Polygon box = b2MakeBox( 0.5f, 10.0f );
	b2ShapeDef shapeDef = b2DefaultShapeDef();
	shapeDef.enableSensorEvents = true;
	b2CreatePolygonShape( wallId, &shapeDef, &box );

	// Bullet fired towards the wall
	bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	bodyDef.isBullet = true;
	bodyDef.gravityScale = 0.0f;
	bodyDef.position = (b2Pos){ 7.39814f, 4.0f };
	bodyDef.linearVelocity = (b2Vec2){ -20.0f, 0.0f };
	b2BodyId bulletId = b2CreateBody( worldId, &bodyDef );
	shapeDef = b2DefaultShapeDef();
	shapeDef.isSensor = true;
	shapeDef.enableSensorEvents = true;
	b2Circle circle = { { 0.0f, 0.0f }, 0.1f };
	b2CreateCircleShape( bulletId, &shapeDef, &circle );

	int beginCount = 0;
	int endCount = 0;

	while ( true )
	{
		float timeStep = 1.0f / 60.0f;
		int subStepCount = 4;
		b2World_Step( worldId, timeStep, subStepCount );

		b2Pos bulletPos = b2Body_GetPosition( bulletId );
		// printf( "Bullet pos: %g %g\n", bulletPos.x, bulletPos.y );

		b2SensorEvents events = b2World_GetSensorEvents( worldId );

		if ( events.beginCount > 0 )
		{
			beginCount += 1;
		}

		if ( events.endCount > 0 )
		{
			endCount += 1;
		}

		if ( bulletPos.x < -1.0f )
		{
			break;
		}
	}

	b2DestroyWorld( worldId );

	ENSURE( beginCount == 1 );
	ENSURE( endCount == 1 );

	return 0;
}

static int TestSetWorkerCount( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.workerCount = 1;
	b2WorldId worldId = b2CreateWorld( &worldDef );
	ENSURE( b2World_IsValid( worldId ) );
	ENSURE( b2World_GetWorkerCount( worldId ) == 1 );

	CreateJunkyard( worldId );
	StepJunkyard( worldId, 1 );

	b2World_SetWorkerCount( worldId, 4 );
	ENSURE( b2World_GetWorkerCount( worldId ) == 4 );

	StepJunkyard( worldId, 2 );

	b2World_SetWorkerCount( worldId, 4 );
	ENSURE( b2World_GetWorkerCount( worldId ) == 4 );

	StepJunkyard( worldId, 3 );

	b2World_SetWorkerCount( worldId, 0 );
	ENSURE( b2World_GetWorkerCount( worldId ) == 1 );

	StepJunkyard( worldId, 4 );

	b2World_SetWorkerCount( worldId, -5 );
	ENSURE( b2World_GetWorkerCount( worldId ) == 1 );

	StepJunkyard( worldId, 5 );

	b2World_SetWorkerCount( worldId, B2_MAX_WORKERS + 10 );
	ENSURE( b2World_GetWorkerCount( worldId ) == B2_MAX_WORKERS );

	StepJunkyard( worldId, 2 );

	b2DestroyWorld( worldId );

	return 0;
}

static int ChainSegmentShapeTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = (b2Vec2){ 0.0f, -10.0f };
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	b2BodyId groundId = b2CreateBody( worldId, &bodyDef );

	b2ChainSegment cs = { 0 };
	cs.ghost1 = (b2Vec2){ 2.0f, 0.0f };
	cs.segment.point1 = (b2Vec2){ 1.0f, 0.0f };
	cs.segment.point2 = (b2Vec2){ -1.0f, 0.0f };
	cs.ghost2 = (b2Vec2){ -2.0f, 0.0f };
	cs.chainId = 99;

	b2ShapeDef shapeDef = b2DefaultShapeDef();
	b2ShapeId orphanShape = b2CreateChainSegmentShape( groundId, &shapeDef, &cs );
	ENSURE( B2_IS_NON_NULL( orphanShape ) );

	ENSURE( b2Shape_GetType( orphanShape ) == b2_chainSegmentShape );

	b2ChainId parentChain = b2Shape_GetParentChain( orphanShape );
	ENSURE( B2_IS_NULL( parentChain ) );

	b2ChainSegment got = b2Shape_GetChainSegment( orphanShape );
	ENSURE_SMALL( got.ghost1.x - cs.ghost1.x, 1e-5f );
	ENSURE_SMALL( got.ghost1.y - cs.ghost1.y, 1e-5f );
	ENSURE_SMALL( got.segment.point1.x - cs.segment.point1.x, 1e-5f );
	ENSURE_SMALL( got.segment.point1.y - cs.segment.point1.y, 1e-5f );
	ENSURE_SMALL( got.segment.point2.x - cs.segment.point2.x, 1e-5f );
	ENSURE_SMALL( got.segment.point2.y - cs.segment.point2.y, 1e-5f );
	ENSURE_SMALL( got.ghost2.x - cs.ghost2.x, 1e-5f );
	ENSURE_SMALL( got.ghost2.y - cs.ghost2.y, 1e-5f );
	ENSURE( got.chainId == B2_NULL_INDEX );

	b2BodyDef dynamicDef = b2DefaultBodyDef();
	dynamicDef.type = b2_dynamicBody;
	dynamicDef.position = (b2Pos){ 0.0f, 2.0f };
	b2BodyId circleBodyId = b2CreateBody( worldId, &dynamicDef );
	b2Circle circle = { { 0.0f, 0.0f }, 0.5f };
	b2ShapeDef circleShapeDef = b2DefaultShapeDef();
	b2CreateCircleShape( circleBodyId, &circleShapeDef, &circle );

	for ( int i = 0; i < 120; ++i )
	{
		b2World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	b2Pos circlePos = b2Body_GetPosition( circleBodyId );
	ENSURE( circlePos.y > 0.0f );

	b2ChainSegment cs2 = { 0 };
	cs2.ghost1 = (b2Vec2){ 3.0f, 0.0f };
	cs2.segment.point1 = (b2Vec2){ 2.0f, 0.0f };
	cs2.segment.point2 = (b2Vec2){ -2.0f, 0.0f };
	cs2.ghost2 = (b2Vec2){ -3.0f, 0.0f };
	cs2.chainId = B2_NULL_INDEX;

	b2Shape_SetChainSegment( orphanShape, &cs2 );

	b2ChainSegment got2 = b2Shape_GetChainSegment( orphanShape );
	ENSURE_SMALL( got2.segment.point1.x - cs2.segment.point1.x, 1e-5f );
	ENSURE_SMALL( got2.segment.point1.y - cs2.segment.point1.y, 1e-5f );
	ENSURE_SMALL( got2.segment.point2.x - cs2.segment.point2.x, 1e-5f );
	ENSURE_SMALL( got2.segment.point2.y - cs2.segment.point2.y, 1e-5f );
	ENSURE_SMALL( got2.ghost1.x - cs2.ghost1.x, 1e-5f );
	ENSURE_SMALL( got2.ghost1.y - cs2.ghost1.y, 1e-5f );
	ENSURE_SMALL( got2.ghost2.x - cs2.ghost2.x, 1e-5f );
	ENSURE_SMALL( got2.ghost2.y - cs2.ghost2.y, 1e-5f );
	ENSURE( got2.chainId == B2_NULL_INDEX );

	b2ChainId parentChain2 = b2Shape_GetParentChain( orphanShape );
	ENSURE( B2_IS_NULL( parentChain2 ) );

	b2BodyId convBody = b2CreateBody( worldId, &bodyDef );
	b2Circle convCircle = { { 0.0f, 0.0f }, 0.25f };
	b2ShapeId convShape = b2CreateCircleShape( convBody, &shapeDef, &convCircle );
	ENSURE( b2Shape_GetType( convShape ) == b2_circleShape );

	b2Shape_SetChainSegment( convShape, &cs2 );

	ENSURE( b2Shape_GetType( convShape ) == b2_chainSegmentShape );
	b2ChainSegment got3 = b2Shape_GetChainSegment( convShape );
	ENSURE_SMALL( got3.ghost1.x - cs2.ghost1.x, 1e-5f );
	ENSURE_SMALL( got3.ghost1.y - cs2.ghost1.y, 1e-5f );
	ENSURE_SMALL( got3.ghost2.x - cs2.ghost2.x, 1e-5f );
	ENSURE_SMALL( got3.ghost2.y - cs2.ghost2.y, 1e-5f );
	ENSURE( got3.chainId == B2_NULL_INDEX );

	b2ChainId parentChain3 = b2Shape_GetParentChain( convShape );
	ENSURE( B2_IS_NULL( parentChain3 ) );

	b2DestroyShape( orphanShape, true );
	b2DestroyWorld( worldId );

	return 0;
}

static int DeferredMassFlagSyncTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

	b2ShapeDef shapeDef = b2DefaultShapeDef();
	shapeDef.updateBodyMass = false;

	b2Circle circle = { { 0.0f, 0.0f }, 0.5f };
	b2CreateCircleShape( bodyId, &shapeDef, &circle );

	b2Body_UpdateMassFromShapes( bodyId );

	b2World_Step( worldId, 1.0f / 60.0f, 4 );

	b2DestroyWorld( worldId );
	return 0;
}

static int EnableSleepFlagSyncTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	bodyDef.enableSleep = false;
	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

	ENSURE( b2Body_IsSleepEnabled( bodyId ) == false );

	b2Body_EnableSleep( bodyId, true );
	ENSURE( b2Body_IsSleepEnabled( bodyId ) == true );

	b2World_Step( worldId, 1.0f / 60.0f, 4 );

	b2DestroyWorld( worldId );
	return 0;
}

static int EnableContactRecyclingTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;

	// Default is enabled
	b2BodyId bodyA = b2CreateBody( worldId, &bodyDef );
	ENSURE( b2Body_IsContactRecyclingEnabled( bodyA ) == true );

	b2Body_EnableContactRecycling( bodyA, false );
	ENSURE( b2Body_IsContactRecyclingEnabled( bodyA ) == false );

	b2Body_EnableContactRecycling( bodyA, true );
	ENSURE( b2Body_IsContactRecyclingEnabled( bodyA ) == true );

	// Per-def opt-out at creation
	bodyDef.enableContactRecycling = false;
	b2BodyId bodyB = b2CreateBody( worldId, &bodyDef );
	ENSURE( b2Body_IsContactRecyclingEnabled( bodyB ) == false );

	// Stepping after toggling must not trip the flag-sync validator
	b2World_Step( worldId, 1.0f / 60.0f, 4 );

	b2DestroyWorld( worldId );
	return 0;
}

static void PreSolveReject( b2ShapeId shapeIdA, b2ShapeId shapeIdB, b2Manifold* manifold, void* context )
{
	(void)shapeIdA;
	(void)shapeIdB;
	bool* reject = context;
	if ( *reject )
	{
		manifold->pointCount = 0;
	}
}

// A rejected pre-solve empties the manifold while the shapes may already touch. The next step must
// rebuild the contact and ask again instead of recycling the empty pair. Box3D discussion #175.
static int PreSolveRejectRecycleTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.enableSleep = false;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	bool reject = true;
	b2World_SetPreSolveCallback( worldId, PreSolveReject, &reject );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.position = (b2Pos){ 0.0f, -0.5f };
	b2BodyId groundId = b2CreateBody( worldId, &bodyDef );
	b2Polygon groundBox = b2MakeBox( 10.0f, 0.5f );
	b2ShapeDef shapeDef = b2DefaultShapeDef();
	b2CreatePolygonShape( groundId, &shapeDef, &groundBox );

	float radius = 0.25f;
	bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	bodyDef.position = (b2Pos){ 0.0f, radius };
	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

	shapeDef.enablePreSolveEvents = true;
	b2Circle circle = { { 0.0f, 0.0f }, radius };
	b2CreateCircleShape( bodyId, &shapeDef, &circle );

	b2World_Step( worldId, 1.0f / 60.0f, 4 );

	reject = false;

	float minSeparation = FLT_MAX;
	for ( int i = 0; i < 30; ++i )
	{
		b2World_Step( worldId, 1.0f / 60.0f, 4 );

		b2Pos p = b2Body_GetPosition( bodyId );
		minSeparation = b2MinFloat( minSeparation, (float)p.y - radius );
	}

	b2DestroyWorld( worldId );

	ENSURE( minSeparation > -B2_LINEAR_SLOP );

	return 0;
}

static void CountingPreSolve( b2ShapeId shapeIdA, b2ShapeId shapeIdB, b2Manifold* manifold,
							  void* context )
{
	(void)shapeIdA;
	(void)shapeIdB;
	(void)manifold;
	int* count = context;
	*count += 1;
}

// Contacts latch the recycle and pre-solve flags at creation, and a recycled contact never reaches
// pre-solve. Enabling pre-solve mid-simulation must refresh the contacts that already exist,
// including a settled contact that recycles every step.
static int PreSolveToggleTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.enableSleep = false;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	int preSolveCount = 0;
	b2World_SetPreSolveCallback( worldId, CountingPreSolve, &preSolveCount );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.position = (b2Pos){ 0.0f, -0.5f };
	b2BodyId groundId = b2CreateBody( worldId, &bodyDef );
	b2Polygon groundBox = b2MakeBox( 10.0f, 0.5f );
	b2ShapeDef shapeDef = b2DefaultShapeDef();
	b2CreatePolygonShape( groundId, &shapeDef, &groundBox );

	float radius = 0.25f;
	bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	bodyDef.position = (b2Pos){ 0.0f, radius + 0.2f };
	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

	b2Circle circle = { { 0.0f, 0.0f }, radius };
	b2ShapeId ballId = b2CreateCircleShape( bodyId, &shapeDef, &circle );

	// Let the ball settle so the contact recycles
	for ( int i = 0; i < 60; ++i )
	{
		b2World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	ENSURE( preSolveCount == 0 );

	b2Shape_EnablePreSolveEvents( ballId, true );

	int before = preSolveCount;
	for ( int i = 0; i < 10; ++i )
	{
		b2World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	// Pre-solve must fire every step, including on the recycled contact
	ENSURE( preSolveCount - before == 10 );

	b2Shape_EnablePreSolveEvents( ballId, false );

	before = preSolveCount;
	for ( int i = 0; i < 10; ++i )
	{
		b2World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	ENSURE( preSolveCount - before == 0 );

	b2DestroyWorld( worldId );

	return 0;
}

static int SetBulletDriftTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );

	{
		b2BodyDef bodyDef = b2DefaultBodyDef();
		bodyDef.type = b2_dynamicBody;
		bodyDef.isBullet = false;
		b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

		ENSURE( b2Body_IsBullet( bodyId ) == false );

		b2Body_SetBullet( bodyId, true );
		ENSURE( b2Body_IsBullet( bodyId ) == true );

		b2Body_SetRotationFixed( bodyId, true );

		ENSURE( b2Body_IsBullet( bodyId ) == true );
	}

	{
		b2BodyDef bodyDef = b2DefaultBodyDef();
		bodyDef.type = b2_dynamicBody;
		bodyDef.isBullet = true;
		b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

		ENSURE( b2Body_IsBullet( bodyId ) == true );

		b2Body_SetBullet( bodyId, false );
		ENSURE( b2Body_IsBullet( bodyId ) == false );

		b2Body_SetRotationFixed( bodyId, true );

		ENSURE( b2Body_IsBullet( bodyId ) == false );
	}

	b2DestroyWorld( worldId );
	return 0;
}

// Counts marked nodes, the root included. Free nodes are never marked.
static int CountEnlargedNodes( const b2DynamicTree* tree )
{
	int count = 0;
	for ( int i = 0; i < tree->nodeEnd; ++i )
	{
		count += b2IsNodeMoved( tree->nodes + i ) ? 1 : 0;
	}

	return count;
}

// A proxy can be enlarged in one step and destroyed before the next. The remove recomputes the
// ancestor marks from the surviving children, so the mover's marks go with it and the next step
// starts clean.
static int EnlargedProxyDestroyed( int workerCount )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = b2Vec2_zero;
	worldDef.workerCount = workerCount;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2World* world = b2GetWorldFromId( worldId );
	const b2DynamicTree* tree = world->broadPhase.trees + b2_dynamicBody;

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;

	b2ShapeDef shapeDef = b2DefaultShapeDef();
	b2Circle circle = { b2Vec2_zero, 0.25f };

	// Resting bodies keep the tree deep enough that the mover has an ancestor that outlives it
	for ( int i = 0; i < 8; ++i )
	{
		bodyDef.position = (b2Pos){ 2.0f * i, 0.0f };
		b2BodyId restingId = b2CreateBody( worldId, &bodyDef );
		b2CreateCircleShape( restingId, &shapeDef, &circle );
	}

	// This body outruns its AABB margin every step
	bodyDef.position = (b2Pos){ 7.0f, 1.0f };
	bodyDef.linearVelocity = (b2Vec2){ 6.0f, 0.0f };
	b2BodyId moverId = b2CreateBody( worldId, &bodyDef );
	b2CreateCircleShape( moverId, &shapeDef, &circle );

	float timeStep = 1.0f / 60.0f;
	b2World_Step( worldId, timeStep, 4 );

	ENSURE( CountEnlargedNodes( tree ) > 0 );

	b2DestroyBody( moverId );

	ENSURE( CountEnlargedNodes( tree ) == 0 );

	b2World_Step( worldId, timeStep, 4 );

	ENSURE( CountEnlargedNodes( tree ) == 0 );

	b2DestroyWorld( worldId );
	return 0;
}

static int EnlargedProxyDestroyedTest( void )
{
	ENSURE( EnlargedProxyDestroyed( 1 ) == 0 );
	ENSURE( EnlargedProxyDestroyed( 4 ) == 0 );

	return 0;
}

// Broad phase pair creation through every route that marks a proxy: creation, teleport, a static
// shape that asks for contacts, refiltering, collide connected, enable, a type change, a static
// rebuild that must keep its pending marks, and the filters that reject a pair.
// Bodies never move on their own here, gravity is off and sleep is disabled, so a contact can only
// come from the route under test. The count is every live contact, touching or not, which is what
// the broad phase decides.

typedef struct PairBox
{
	b2BodyId bodyId;
	b2ShapeId shapeId;
} PairBox;

static PairBox CreatePairBox( b2WorldId worldId, b2BodyType type, float x, float y, const b2ShapeDef* shapeDef )
{
	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = type;
	bodyDef.position = (b2Pos){ x, y };

	PairBox box;
	box.bodyId = b2CreateBody( worldId, &bodyDef );

	b2Polygon square = b2MakeSquare( 0.5f );
	box.shapeId = b2CreatePolygonShape( box.bodyId, shapeDef, &square );
	return box;
}

static b2WorldId CreatePairWorld( int workerCount )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = b2Vec2_zero;
	worldDef.enableSleep = false;
	worldDef.workerCount = workerCount;
	return b2CreateWorld( &worldDef );
}

static int PairContactCount( b2WorldId worldId )
{
	return b2World_GetCounters( worldId ).contactCount;
}

static void StepPairWorld( b2WorldId worldId )
{
	b2World_Step( worldId, 1.0f / 60.0f, 4 );
}

// Every kind of proxy created over a resting body
static int PairCreation( int workerCount )
{
	b2WorldId worldId = CreatePairWorld( workerCount );
	b2ShapeDef shapeDef = b2DefaultShapeDef();

	// Dynamic created on static
	CreatePairBox( worldId, b2_staticBody, 0.0f, 0.0f, &shapeDef );
	CreatePairBox( worldId, b2_dynamicBody, 0.5f, 0.0f, &shapeDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	// Dynamic created on a resting dynamic
	CreatePairBox( worldId, b2_dynamicBody, 10.0f, 0.0f, &shapeDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );
	CreatePairBox( worldId, b2_dynamicBody, 10.5f, 0.0f, &shapeDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 2 );

	// Kinematic created on a resting dynamic, the mark is on the kinematic side
	CreatePairBox( worldId, b2_dynamicBody, 20.0f, 0.0f, &shapeDef );
	StepPairWorld( worldId );
	CreatePairBox( worldId, b2_kinematicBody, 20.5f, 0.0f, &shapeDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 3 );

	// A static shape created on a resting dynamic pairs by default and not when told to stay quiet
	b2ShapeDef quietDef = b2DefaultShapeDef();
	quietDef.invokeContactCreation = false;
	CreatePairBox( worldId, b2_dynamicBody, 30.0f, 0.0f, &shapeDef );
	StepPairWorld( worldId );
	CreatePairBox( worldId, b2_staticBody, 30.5f, 0.0f, &quietDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 3 );

	CreatePairBox( worldId, b2_staticBody, 29.5f, 0.0f, &shapeDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 4 );

	b2DestroyWorld( worldId );
	return 0;
}

// A teleport marks the moved proxy, kinematic and static ones included
static int PairTeleport( int workerCount )
{
	b2WorldId worldId = CreatePairWorld( workerCount );
	b2ShapeDef shapeDef = b2DefaultShapeDef();

	CreatePairBox( worldId, b2_staticBody, 0.0f, 0.0f, &shapeDef );
	PairBox mover = CreatePairBox( worldId, b2_dynamicBody, 10.0f, 0.0f, &shapeDef );
	CreatePairBox( worldId, b2_dynamicBody, 20.0f, 0.0f, &shapeDef );
	PairBox wall = CreatePairBox( worldId, b2_staticBody, 30.0f, 0.0f, &shapeDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 0 );

	b2Body_SetTransform( mover.bodyId, (b2WorldTransform){ { 0.5f, 0.0f }, b2Rot_identity } );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	b2Body_SetTransform( wall.bodyId, (b2WorldTransform){ { 20.5f, 0.0f }, b2Rot_identity } );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 2 );

	// Kinematic onto a resting dynamic, the mark is on the kinematic side
	CreatePairBox( worldId, b2_dynamicBody, 40.0f, 0.0f, &shapeDef );
	PairBox pusher = CreatePairBox( worldId, b2_kinematicBody, 50.0f, 0.0f, &shapeDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 2 );

	b2Body_SetTransform( pusher.bodyId, (b2WorldTransform){ { 40.5f, 0.0f }, b2Rot_identity } );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 3 );

	b2DestroyWorld( worldId );
	return 0;
}

// A filter change must find the pairs the old filter rejected and drop the ones it now rejects
static int PairRefilter( int workerCount )
{
	b2WorldId worldId = CreatePairWorld( workerCount );

	b2ShapeDef pickyDef = b2DefaultShapeDef();
	pickyDef.filter.categoryBits = 2;
	pickyDef.filter.maskBits = 1;

	b2ShapeDef closedDef = b2DefaultShapeDef();
	closedDef.filter.categoryBits = 4;

	b2Filter openFilter = b2DefaultFilter();
	openFilter.categoryBits = 1;

	PairBox ground = CreatePairBox( worldId, b2_staticBody, 0.0f, 0.0f, &closedDef );
	CreatePairBox( worldId, b2_dynamicBody, 0.5f, 0.0f, &pickyDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 0 );

	b2Shape_SetFilter( ground.shapeId, openFilter );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	b2Shape_SetFilter( ground.shapeId, closedDef.filter );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 0 );

	// Same on a dynamic shape
	PairBox other = CreatePairBox( worldId, b2_dynamicBody, 10.0f, 0.0f, &closedDef );
	CreatePairBox( worldId, b2_dynamicBody, 10.5f, 0.0f, &pickyDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 0 );

	b2Shape_SetFilter( other.shapeId, openFilter );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	b2DestroyWorld( worldId );
	return 0;
}

// Collide connected is off by default and turning it on must find the pair, static partner too.
// The weld frames coincide so the joint does not move anything.
static int PairCollideConnected( int workerCount )
{
	b2WorldId worldId = CreatePairWorld( workerCount );
	b2ShapeDef shapeDef = b2DefaultShapeDef();

	PairBox boxA = CreatePairBox( worldId, b2_dynamicBody, 0.0f, 0.0f, &shapeDef );
	PairBox boxB = CreatePairBox( worldId, b2_dynamicBody, 0.5f, 0.0f, &shapeDef );

	b2WeldJointDef jointDef = b2DefaultWeldJointDef();
	jointDef.base.bodyIdA = boxA.bodyId;
	jointDef.base.bodyIdB = boxB.bodyId;
	jointDef.base.localFrameB.p = (b2Vec2){ -0.5f, 0.0f };
	b2JointId jointId = b2CreateWeldJoint( worldId, &jointDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 0 );

	b2Joint_EnableCollision( jointId, true );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	b2Joint_EnableCollision( jointId, false );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 0 );

	// Static partner, the mark goes on the dynamic body
	PairBox wall = CreatePairBox( worldId, b2_staticBody, 10.0f, 0.0f, &shapeDef );
	PairBox boxC = CreatePairBox( worldId, b2_dynamicBody, 10.5f, 0.0f, &shapeDef );
	jointDef.base.bodyIdA = wall.bodyId;
	jointDef.base.bodyIdB = boxC.bodyId;
	b2JointId wallJointId = b2CreateWeldJoint( worldId, &jointDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 0 );

	b2Joint_EnableCollision( wallJointId, true );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	b2DestroyWorld( worldId );
	return 0;
}

static bool RejectTaggedShape( b2ShapeId shapeIdA, b2ShapeId shapeIdB, void* context )
{
	B2_UNUSED( context );
	return b2Shape_GetUserData( shapeIdA ) == NULL && b2Shape_GetUserData( shapeIdB ) == NULL;
}

// The filters that reject a pair. The benchmarks never exercise these, so this is the only guard.
static int PairFilters( int workerCount )
{
	b2WorldId worldId = CreatePairWorld( workerCount );
	b2World_SetCustomFilterCallback( worldId, RejectTaggedShape, NULL );

	// Category and mask must pass in both directions
	b2ShapeDef defA = b2DefaultShapeDef();
	defA.filter.categoryBits = 1;
	defA.filter.maskBits = 2;
	b2ShapeDef defB = b2DefaultShapeDef();
	defB.filter.categoryBits = 2;
	defB.filter.maskBits = 1;
	b2ShapeDef defC = b2DefaultShapeDef();
	defC.filter.categoryBits = 2;
	defC.filter.maskBits = 4;
	CreatePairBox( worldId, b2_dynamicBody, 0.0f, 0.0f, &defA );
	CreatePairBox( worldId, b2_dynamicBody, 0.5f, 0.0f, &defB );
	CreatePairBox( worldId, b2_dynamicBody, -0.5f, 0.0f, &defC );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	// Group index overrides the bits, negative rejects and positive accepts
	b2ShapeDef negativeDef = b2DefaultShapeDef();
	negativeDef.filter.groupIndex = -1;
	CreatePairBox( worldId, b2_dynamicBody, 10.0f, 0.0f, &negativeDef );
	CreatePairBox( worldId, b2_dynamicBody, 10.5f, 0.0f, &negativeDef );
	b2ShapeDef positiveDef = defC;
	positiveDef.filter.groupIndex = 1;
	CreatePairBox( worldId, b2_dynamicBody, 20.0f, 0.0f, &positiveDef );
	CreatePairBox( worldId, b2_dynamicBody, 20.5f, 0.0f, &positiveDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 2 );

	// Custom filter rejects a tagged shape
	b2ShapeDef customDef = b2DefaultShapeDef();
	customDef.enableCustomFiltering = true;
	CreatePairBox( worldId, b2_dynamicBody, 30.0f, 0.0f, &customDef );
	CreatePairBox( worldId, b2_dynamicBody, 30.5f, 0.0f, &customDef );
	customDef.userData = (void*)1;
	CreatePairBox( worldId, b2_dynamicBody, 40.0f, 0.0f, &customDef );
	customDef.userData = NULL;
	CreatePairBox( worldId, b2_dynamicBody, 40.5f, 0.0f, &customDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 3 );

	// Sensors never make contacts
	b2ShapeDef sensorDef = b2DefaultShapeDef();
	sensorDef.isSensor = true;
	b2ShapeDef plainDef = b2DefaultShapeDef();
	CreatePairBox( worldId, b2_staticBody, 50.0f, 0.0f, &sensorDef );
	CreatePairBox( worldId, b2_dynamicBody, 50.5f, 0.0f, &plainDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 3 );

	b2DestroyWorld( worldId );
	return 0;
}

// A body that outran its margin on the step it went to sleep still gets its contact. This is the
// hazard behind section G: the marks live in the tree and do not care which set the body is in.
static int PairSleepEscape( int workerCount, bool sleepBeforePairs )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = b2Vec2_zero;
	worldDef.workerCount = workerCount;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2ShapeDef shapeDef = b2DefaultShapeDef();
	CreatePairBox( worldId, b2_staticBody, 0.0f, 0.0f, &shapeDef );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	bodyDef.position = (b2Pos){ -2.0f, 0.0f };
	bodyDef.linearVelocity = (b2Vec2){ 58.0f, 0.0f };
	b2BodyId moverId = b2CreateBody( worldId, &bodyDef );
	b2Polygon square = b2MakeSquare( 0.5f );
	b2CreatePolygonShape( moverId, &shapeDef, &square );

	// One step carries the mover 0.97, far past its margin and into the fat box of the wall with a
	// few centimeters to spare, but not into the wall itself
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 0 );

	if ( sleepBeforePairs )
	{
		b2Body_SetAwake( moverId, false );
		ENSURE( b2Body_IsAwake( moverId ) == false );
	}

	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	b2DestroyWorld( worldId );
	return 0;
}

// Enable recreates the proxies with marks, on either side of a resting pair. The fat boxes
// overlap across the gap while the shapes do not, so nothing pushes and nothing moves.
static int PairEnable( int workerCount )
{
	b2WorldId worldId = CreatePairWorld( workerCount );
	b2ShapeDef shapeDef = b2DefaultShapeDef();

	PairBox ground = CreatePairBox( worldId, b2_staticBody, 0.0f, 0.0f, &shapeDef );
	PairBox box = CreatePairBox( worldId, b2_dynamicBody, 1.1f, 0.0f, &shapeDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	b2Body_SetEnabled( box.bodyId, false );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 0 );

	b2Body_SetEnabled( box.bodyId, true );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	// The static side, the resting box has no mark of its own
	b2Body_SetEnabled( ground.bodyId, false );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 0 );

	b2Body_SetEnabled( ground.bodyId, true );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	b2DestroyWorld( worldId );
	return 0;
}

// A type change recreates the proxies with marks and must find the resting neighbors again
static int PairSetType( int workerCount )
{
	b2WorldId worldId = CreatePairWorld( workerCount );
	b2ShapeDef shapeDef = b2DefaultShapeDef();

	CreatePairBox( worldId, b2_staticBody, 0.0f, 0.0f, &shapeDef );
	PairBox middle = CreatePairBox( worldId, b2_dynamicBody, 1.1f, 0.0f, &shapeDef );
	CreatePairBox( worldId, b2_dynamicBody, 2.2f, 0.0f, &shapeDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 2 );

	// Kinematic drops the static pair and keeps the dynamic one
	b2Body_SetType( middle.bodyId, b2_kinematicBody );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	b2Body_SetType( middle.bodyId, b2_dynamicBody );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 2 );

	// Static drops the static pair too and the dynamic pair becomes static versus dynamic
	b2Body_SetType( middle.bodyId, b2_staticBody );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	b2Body_SetType( middle.bodyId, b2_dynamicBody );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 2 );

	b2DestroyWorld( worldId );
	return 0;
}

// Bullet is a flag only, the pair must be untouched
static int PairSetBullet( int workerCount )
{
	b2WorldId worldId = CreatePairWorld( workerCount );
	b2ShapeDef shapeDef = b2DefaultShapeDef();

	CreatePairBox( worldId, b2_staticBody, 0.0f, 0.0f, &shapeDef );
	PairBox box = CreatePairBox( worldId, b2_dynamicBody, 1.1f, 0.0f, &shapeDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	b2Body_SetBullet( box.bodyId, true );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	b2Body_SetBullet( box.bodyId, false );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	b2DestroyWorld( worldId );
	return 0;
}

// A static rebuild must keep the pending marks. The resting box has none of its own, so a lost
// mark means the pair is never found.
static int PairRebuildStatic( int workerCount )
{
	b2WorldId worldId = CreatePairWorld( workerCount );
	b2ShapeDef shapeDef = b2DefaultShapeDef();

	PairBox box = CreatePairBox( worldId, b2_dynamicBody, 0.0f, 0.0f, &shapeDef );
	CreatePairBox( worldId, b2_staticBody, 10.0f, 0.0f, &shapeDef );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 0 );

	// No marks to keep
	b2World_RebuildStaticTree( worldId );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 0 );

	CreatePairBox( worldId, b2_staticBody, 1.1f, 0.0f, &shapeDef );
	b2World_RebuildStaticTree( worldId );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	// A quiet static shape has no mark to keep
	b2ShapeDef quietDef = b2DefaultShapeDef();
	quietDef.invokeContactCreation = false;
	CreatePairBox( worldId, b2_staticBody, -1.1f, 0.0f, &quietDef );
	b2World_RebuildStaticTree( worldId );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	// Overlapping the resting box, the contact must touch on the first step after the rebuild
	CreatePairBox( worldId, b2_staticBody, 0.0f, 0.5f, &shapeDef );
	b2World_RebuildStaticTree( worldId );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 2 );

	b2ContactData contactData[4];
	int touchingCount = b2Body_GetContactData( box.bodyId, contactData, 4 );
	ENSURE( touchingCount == 1 );
	ENSURE( contactData[0].manifold.pointCount > 0 );

	b2DestroyWorld( worldId );
	return 0;
}

// A static shape created over a sleeping body still gets its contact, parked with the sleeper
// until it wakes. The world counter only sees awake contacts, so this counts on the body.
static int PairSleepingStatic( int workerCount )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = b2Vec2_zero;
	worldDef.workerCount = workerCount;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2ShapeDef shapeDef = b2DefaultShapeDef();
	PairBox sleeper = CreatePairBox( worldId, b2_dynamicBody, 0.0f, 0.0f, &shapeDef );
	StepPairWorld( worldId );
	b2Body_SetAwake( sleeper.bodyId, false );
	ENSURE( b2Body_IsAwake( sleeper.bodyId ) == false );

	CreatePairBox( worldId, b2_staticBody, 0.5f, 0.0f, &shapeDef );
	StepPairWorld( worldId );
	ENSURE( b2Body_GetContactCapacity( sleeper.bodyId ) == 1 );
	ENSURE( b2Body_IsAwake( sleeper.bodyId ) == false );

	// The quiet kind never pairs with a sleeper
	b2ShapeDef quietDef = b2DefaultShapeDef();
	quietDef.invokeContactCreation = false;
	CreatePairBox( worldId, b2_staticBody, -0.5f, 0.0f, &quietDef );
	StepPairWorld( worldId );
	ENSURE( b2Body_GetContactCapacity( sleeper.bodyId ) == 1 );

	// Waking brings the parked contact into the step and it touches at once
	b2Body_SetAwake( sleeper.bodyId, true );
	StepPairWorld( worldId );
	ENSURE( PairContactCount( worldId ) == 1 );

	b2ContactData contactData[4];
	int touchingCount = b2Body_GetContactData( sleeper.bodyId, contactData, 4 );
	ENSURE( touchingCount == 1 );
	ENSURE( contactData[0].manifold.pointCount > 0 );

	b2DestroyWorld( worldId );
	return 0;
}

// The contact sim carries a persistent locator for each body sim instead of a copy written by the
// collide task every step. These scenarios drive every site that changes a body's set or local index
// while its contacts are live, then step under validation so b2ValidateSolverSets and the prepare
// asserts are the real check. Worker count parity on the state hash guards the multithreaded paths.

static void StepLocatorWorld( b2WorldId worldId, int stepCount )
{
	for ( int i = 0; i < stepCount; ++i )
	{
		b2World_Step( worldId, 1.0f / 60.0f, 4 );
	}
}

static bool StepUntilAsleep( b2WorldId worldId, b2BodyId bodyId, int maxSteps )
{
	for ( int i = 0; i < maxSteps; ++i )
	{
		b2World_Step( worldId, 1.0f / 60.0f, 4 );
		if ( b2Body_IsAwake( bodyId ) == false )
		{
			return true;
		}
	}

	return false;
}

static b2WorldId CreateLocatorWorld( int workerCount, bool enableSleep )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = (b2Vec2){ 0.0f, -10.0f };
	worldDef.enableSleep = enableSleep;
	worldDef.workerCount = workerCount;
	return b2CreateWorld( &worldDef );
}

static b2BodyId CreateLocatorGround( b2WorldId worldId, float x, float halfWidth )
{
	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.position = (b2Pos){ x, -0.5f };
	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

	b2ShapeDef shapeDef = b2DefaultShapeDef();
	b2Polygon box = b2MakeBox( halfWidth, 0.5f );
	b2CreatePolygonShape( bodyId, &shapeDef, &box );
	return bodyId;
}

static b2BodyId CreateLocatorBox( b2WorldId worldId, b2BodyType type, float x, float y )
{
	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = type;
	bodyDef.position = (b2Pos){ x, y };
	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

	b2ShapeDef shapeDef = b2DefaultShapeDef();
	b2Polygon square = b2MakeSquare( 0.5f );
	b2CreatePolygonShape( bodyId, &shapeDef, &square );
	return bodyId;
}

// A pile sleeps on static ground and a dropped body wakes it. Covers first touch, the graph add and
// the wake of a whole sleeping set.
static int LocatorSleepWake( int workerCount, uint64_t* hash )
{
	b2WorldId worldId = CreateLocatorWorld( workerCount, true );
	CreateLocatorGround( worldId, 0.0f, 10.0f );

	b2BodyId pile[3];
	for ( int i = 0; i < 3; ++i )
	{
		pile[i] = CreateLocatorBox( worldId, b2_dynamicBody, 0.0f, 0.5f + i );
	}

	ENSURE( StepUntilAsleep( worldId, pile[0], 600 ) );
	ENSURE( b2Body_IsAwake( pile[2] ) == false );

	b2BodyId dropper = CreateLocatorBox( worldId, b2_dynamicBody, 0.0f, 6.0f );
	ENSURE( b2Body_IsAwake( pile[0] ) == false );

	StepLocatorWorld( worldId, 60 );
	ENSURE( b2Body_IsAwake( pile[0] ) );
	ENSURE( b2Body_IsAwake( dropper ) );

	ENSURE( StepUntilAsleep( worldId, dropper, 900 ) );
	ENSURE( b2Body_IsAwake( pile[0] ) == false );

	*hash = b2World_GetStateHash( worldId );
	b2DestroyWorld( worldId );
	return 0;
}

// Destroying a body in the middle of the awake set swaps the last awake sim into the hole while that
// body's contacts are live.
static int LocatorDestroyAwakeBody( int workerCount, uint64_t* hash )
{
	b2WorldId worldId = CreateLocatorWorld( workerCount, false );
	CreateLocatorGround( worldId, 0.0f, 20.0f );

	b2BodyId stack[4];
	for ( int i = 0; i < 4; ++i )
	{
		stack[i] = CreateLocatorBox( worldId, b2_dynamicBody, 0.0f, 0.5f + i );
	}

	// A second stack far away owns the tail of the awake set
	b2BodyId neighbors[3];
	for ( int i = 0; i < 3; ++i )
	{
		neighbors[i] = CreateLocatorBox( worldId, b2_dynamicBody, 10.0f, 0.5f + i );
	}

	StepLocatorWorld( worldId, 120 );
	float restY = (float)b2Body_GetPosition( neighbors[2] ).y;

	b2DestroyBody( stack[0] );
	StepLocatorWorld( worldId, 30 );

	ENSURE_SMALL( (float)b2Body_GetPosition( neighbors[2] ).y - restY, 0.01f );

	*hash = b2World_GetStateHash( worldId );
	b2DestroyWorld( worldId );
	return 0;
}

// Destroying a static body swaps the last static sim into the hole. The moved body still has awake
// contacts, so its side of them has to be re-encoded or the collide task reads past the static set.
static int LocatorDestroyStaticBody( int workerCount, uint64_t* hash )
{
	b2WorldId worldId = CreateLocatorWorld( workerCount, false );

	b2BodyId platforms[3];
	b2BodyId boxes[3];
	for ( int i = 0; i < 3; ++i )
	{
		float x = 10.0f * i;
		platforms[i] = CreateLocatorGround( worldId, x, 2.0f );
		boxes[i] = CreateLocatorBox( worldId, b2_dynamicBody, x, 0.5f );
	}

	StepLocatorWorld( worldId, 60 );
	float restY = (float)b2Body_GetPosition( boxes[2] ).y;

	b2DestroyBody( platforms[0] );
	StepLocatorWorld( worldId, 40 );

	ENSURE_SMALL( (float)b2Body_GetPosition( boxes[2] ).y - restY, 0.01f );
	ENSURE( (float)b2Body_GetPosition( boxes[0] ).y < -1.0f );

	*hash = b2World_GetStateHash( worldId );
	b2DestroyWorld( worldId );
	return 0;
}

// A kinematic that never sleeps keeps a non touching contact to a body that falls asleep. That
// contact stays in the awake set with its sleeping side on the cold path, then the kinematic closes
// the gap and wakes it.
static int LocatorSleepingNeighbor( int workerCount, uint64_t* hash )
{
	b2WorldId worldId = CreateLocatorWorld( workerCount, true );
	CreateLocatorGround( worldId, 0.0f, 10.0f );

	b2BodyId sleeper = CreateLocatorBox( worldId, b2_dynamicBody, 0.0f, 0.5f );

	// The fat boxes overlap across a tenth of a meter, well past the speculative distance
	b2BodyId mover = CreateLocatorBox( worldId, b2_kinematicBody, 1.1f, 0.5f );
	b2Body_EnableSleep( mover, false );

	ENSURE( StepUntilAsleep( worldId, sleeper, 600 ) );
	ENSURE( b2Body_IsAwake( mover ) );

	b2ContactData contactData[4];
	ENSURE( b2Body_GetContactCapacity( mover ) == 1 );
	ENSURE( b2Body_GetContactData( mover, contactData, 4 ) == 0 );

	StepLocatorWorld( worldId, 30 );
	ENSURE( b2Body_IsAwake( sleeper ) == false );

	b2Body_SetLinearVelocity( mover, (b2Vec2){ -2.0f, 0.0f } );
	StepLocatorWorld( worldId, 10 );
	ENSURE( b2Body_IsAwake( sleeper ) );

	*hash = b2World_GetStateHash( worldId );
	b2DestroyWorld( worldId );
	return 0;
}

// Type change, disable and enable all route through the body transfer, which pulls a body sim out of
// the middle of a set while other bodies hold contacts.
static int LocatorTypeChange( int workerCount, uint64_t* hash )
{
	b2WorldId worldId = CreateLocatorWorld( workerCount, false );
	CreateLocatorGround( worldId, 0.0f, 20.0f );

	b2BodyId subject = CreateLocatorBox( worldId, b2_dynamicBody, 0.0f, 0.5f );
	CreateLocatorBox( worldId, b2_dynamicBody, 0.0f, 1.5f );

	b2BodyId neighbors[3];
	for ( int i = 0; i < 3; ++i )
	{
		neighbors[i] = CreateLocatorBox( worldId, b2_dynamicBody, 10.0f, 0.5f + i );
	}

	StepLocatorWorld( worldId, 120 );
	float restY = (float)b2Body_GetPosition( neighbors[2] ).y;

	b2Body_SetType( subject, b2_staticBody );
	StepLocatorWorld( worldId, 30 );
	ENSURE( b2Body_GetType( subject ) == b2_staticBody );

	b2Body_SetType( subject, b2_dynamicBody );
	StepLocatorWorld( worldId, 30 );
	ENSURE( b2Body_GetType( subject ) == b2_dynamicBody );

	b2Body_SetEnabled( subject, false );
	StepLocatorWorld( worldId, 10 );
	ENSURE( b2Body_IsEnabled( subject ) == false );

	b2Body_SetEnabled( subject, true );
	StepLocatorWorld( worldId, 30 );
	ENSURE( b2Body_IsEnabled( subject ) );

	ENSURE_SMALL( (float)b2Body_GetPosition( neighbors[2] ).y - restY, 0.01f );

	*hash = b2World_GetStateHash( worldId );
	b2DestroyWorld( worldId );
	return 0;
}

// A joint between two sleeping bodies merges their sets instead of waking them, while an awake
// kinematic holds a non touching contact to one of them across the merge.
static int LocatorSetMerge( int workerCount, uint64_t* hash )
{
	b2WorldId worldId = CreateLocatorWorld( workerCount, true );
	CreateLocatorGround( worldId, 0.0f, 20.0f );

	b2BodyId left = CreateLocatorBox( worldId, b2_dynamicBody, -5.0f, 0.5f );
	b2BodyId right = CreateLocatorBox( worldId, b2_dynamicBody, 5.0f, 0.5f );

	b2BodyId watcher = CreateLocatorBox( worldId, b2_kinematicBody, -3.9f, 0.5f );
	b2Body_EnableSleep( watcher, false );

	ENSURE( StepUntilAsleep( worldId, left, 600 ) );
	ENSURE( b2Body_IsAwake( right ) == false );
	ENSURE( b2Body_IsAwake( watcher ) );
	ENSURE( b2Body_GetContactCapacity( watcher ) == 1 );

	b2DistanceJointDef jointDef = b2DefaultDistanceJointDef();
	jointDef.base.bodyIdA = left;
	jointDef.base.bodyIdB = right;
	jointDef.restLength = 10.0f;
	b2JointId jointId = b2CreateDistanceJoint( worldId, &jointDef );

	ENSURE( b2Body_IsAwake( left ) == false );
	ENSURE( b2Body_IsAwake( right ) == false );

	StepLocatorWorld( worldId, 30 );
	ENSURE( b2Body_IsAwake( left ) == false );

	b2Body_SetAwake( left, true );
	StepLocatorWorld( worldId, 10 );
	ENSURE( b2Body_IsAwake( right ) );

	b2DestroyJoint( jointId );
	StepLocatorWorld( worldId, 10 );

	*hash = b2World_GetStateHash( worldId );
	b2DestroyWorld( worldId );
	return 0;
}

// A body moving far enough in one step carries the fast flag, which the collide task now reads off
// the sim. A public setter mid flight makes sure a flag sync does not drop it.
static int LocatorFastBody( int workerCount, uint64_t* hash )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = b2Vec2_zero;
	worldDef.workerCount = workerCount;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	CreateLocatorBox( worldId, b2_staticBody, 10.0f, 0.0f );
	b2BodyId bullet = CreateLocatorBox( worldId, b2_dynamicBody, 0.0f, 0.0f );
	b2Body_SetLinearVelocity( bullet, (b2Vec2){ 40.0f, 0.0f } );

	// A step carries it two thirds of a meter, well past half its minimum extent
	StepLocatorWorld( worldId, 4 );
	ENSURE( (float)b2Body_GetPosition( bullet ).x > 2.0f );

	b2Body_EnableSleep( bullet, false );
	StepLocatorWorld( worldId, 4 );

	b2Body_EnableSleep( bullet, true );
	StepLocatorWorld( worldId, 30 );

	// It stopped at the wall instead of tunneling through
	ENSURE( (float)b2Body_GetPosition( bullet ).x < 9.1f );
	ENSURE( (float)b2Body_GetPosition( bullet ).x > 8.5f );

	*hash = b2World_GetStateHash( worldId );
	b2DestroyWorld( worldId );
	return 0;
}

// A row of boxes at rest in zero gravity is unaffected by sleeping, so the run that sleeps and wakes
// on impact has to land where the run that never sleeps lands. Positions rather than the state hash
// because the hash folds in set and local index, which sleeping is entitled to change.
static int LocatorSleepParity( int workerCount )
{
	float finalX[2][3];

	for ( int pass = 0; pass < 2; ++pass )
	{
		b2WorldDef worldDef = b2DefaultWorldDef();
		worldDef.gravity = b2Vec2_zero;
		worldDef.enableSleep = pass == 0;
		worldDef.workerCount = workerCount;
		b2WorldId worldId = b2CreateWorld( &worldDef );

		b2BodyId boxes[3];
		for ( int i = 0; i < 3; ++i )
		{
			boxes[i] = CreateLocatorBox( worldId, b2_dynamicBody, (float)i, 0.0f );
		}

		StepLocatorWorld( worldId, 60 );
		ENSURE( b2Body_IsAwake( boxes[0] ) == ( pass == 1 ) );

		b2BodyId impactor = CreateLocatorBox( worldId, b2_dynamicBody, -5.0f, 0.0f );
		b2Body_SetLinearVelocity( impactor, (b2Vec2){ 5.0f, 0.0f } );

		StepLocatorWorld( worldId, 120 );
		ENSURE( b2Body_IsAwake( boxes[2] ) );

		for ( int i = 0; i < 3; ++i )
		{
			finalX[pass][i] = (float)b2Body_GetPosition( boxes[i] ).x;
		}

		b2DestroyWorld( worldId );
	}

	for ( int i = 0; i < 3; ++i )
	{
		ENSURE_SMALL( finalX[0][i] - finalX[1][i], 0.01f );
	}

	return 0;
}

static int BodySimLocatorTest( void )
{
	int workerCounts[2] = { 1, 4 };
	uint64_t hashes[2];

	for ( int i = 0; i < 2; ++i )
	{
		ENSURE( LocatorSleepWake( workerCounts[i], hashes + i ) == 0 );
	}
	ENSURE( hashes[0] == hashes[1] );

	for ( int i = 0; i < 2; ++i )
	{
		ENSURE( LocatorDestroyAwakeBody( workerCounts[i], hashes + i ) == 0 );
	}
	ENSURE( hashes[0] == hashes[1] );

	for ( int i = 0; i < 2; ++i )
	{
		ENSURE( LocatorDestroyStaticBody( workerCounts[i], hashes + i ) == 0 );
	}
	ENSURE( hashes[0] == hashes[1] );

	for ( int i = 0; i < 2; ++i )
	{
		ENSURE( LocatorSleepingNeighbor( workerCounts[i], hashes + i ) == 0 );
	}
	ENSURE( hashes[0] == hashes[1] );

	for ( int i = 0; i < 2; ++i )
	{
		ENSURE( LocatorTypeChange( workerCounts[i], hashes + i ) == 0 );
	}
	ENSURE( hashes[0] == hashes[1] );

	for ( int i = 0; i < 2; ++i )
	{
		ENSURE( LocatorSetMerge( workerCounts[i], hashes + i ) == 0 );
	}
	ENSURE( hashes[0] == hashes[1] );

	for ( int i = 0; i < 2; ++i )
	{
		ENSURE( LocatorFastBody( workerCounts[i], hashes + i ) == 0 );
	}
	ENSURE( hashes[0] == hashes[1] );

	for ( int i = 0; i < 2; ++i )
	{
		ENSURE( LocatorSleepParity( workerCounts[i] ) == 0 );
	}

	return 0;
}

static int BroadPhasePairsTest( void )
{
	int workerCounts[2] = { 1, 4 };
	for ( int i = 0; i < 2; ++i )
	{
		int workerCount = workerCounts[i];
		ENSURE( PairCreation( workerCount ) == 0 );
		ENSURE( PairTeleport( workerCount ) == 0 );
		ENSURE( PairRefilter( workerCount ) == 0 );
		ENSURE( PairCollideConnected( workerCount ) == 0 );
		ENSURE( PairFilters( workerCount ) == 0 );
		ENSURE( PairEnable( workerCount ) == 0 );
		ENSURE( PairSetType( workerCount ) == 0 );
		ENSURE( PairSetBullet( workerCount ) == 0 );
		ENSURE( PairRebuildStatic( workerCount ) == 0 );
		ENSURE( PairSleepEscape( workerCount, false ) == 0 );
		ENSURE( PairSleepEscape( workerCount, true ) == 0 );
		ENSURE( PairSleepingStatic( workerCount ) == 0 );
	}

	return 0;
}

// A joint with no dynamic body lives in the static set even when one body is an awake kinematic.
// Disabling and enabling that body has to respect this, whether the joint was created that way or
// got there through body type changes. Box3D issue #164.
static int NonDynamicJointDisableTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = b2Vec2_zero;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	b2BodyId bodyIdA = b2CreateBody( worldId, &bodyDef );
	bodyDef.position = (b2Pos){ 2.0f, 0.0f };
	b2BodyId bodyIdB = b2CreateBody( worldId, &bodyDef );

	b2ShapeDef shapeDef = b2DefaultShapeDef();
	b2Polygon box = b2MakeBox( 0.5f, 0.5f );
	b2CreatePolygonShape( bodyIdA, &shapeDef, &box );
	b2CreatePolygonShape( bodyIdB, &shapeDef, &box );

	b2WeldJointDef jointDef = b2DefaultWeldJointDef();
	jointDef.base.bodyIdA = bodyIdA;
	jointDef.base.bodyIdB = bodyIdB;
	b2JointId weldId = b2CreateWeldJoint( worldId, &jointDef );

	b2Body_SetType( bodyIdA, b2_staticBody );
	b2Body_SetType( bodyIdB, b2_kinematicBody );
	b2World_Step( worldId, 1.0f / 60.0f, 4 );

	b2Body_SetEnabled( bodyIdB, false );
	b2World_Step( worldId, 1.0f / 60.0f, 4 );
	b2Body_SetEnabled( bodyIdB, true );
	b2World_Step( worldId, 1.0f / 60.0f, 4 );
	ENSURE( b2Joint_IsValid( weldId ) );

	b2World* world = b2GetWorldFromId( worldId );
	ENSURE( b2GetJointFullId( world, weldId )->setIndex == b2_staticSet );

	b2Body_SetType( bodyIdB, b2_dynamicBody );
	b2World_Step( worldId, 1.0f / 60.0f, 4 );
	ENSURE( b2GetJointFullId( world, weldId )->setIndex == b2_awakeSet );

	// Created directly between a static and a kinematic body
	bodyDef.type = b2_kinematicBody;
	bodyDef.position = (b2Pos){ 4.0f, 0.0f };
	b2BodyId bodyIdC = b2CreateBody( worldId, &bodyDef );
	b2CreatePolygonShape( bodyIdC, &shapeDef, &box );

	b2RevoluteJointDef revoluteDef = b2DefaultRevoluteJointDef();
	revoluteDef.base.bodyIdA = bodyIdA;
	revoluteDef.base.bodyIdB = bodyIdC;
	b2JointId revoluteId = b2CreateRevoluteJoint( worldId, &revoluteDef );

	b2Body_SetEnabled( bodyIdC, false );
	b2Body_SetEnabled( bodyIdC, true );
	b2World_Step( worldId, 1.0f / 60.0f, 4 );
	ENSURE( b2GetJointFullId( world, revoluteId )->setIndex == b2_staticSet );

	b2DestroyWorld( worldId );
	return 0;
}

// A body move index is only valid until the next step clears the move events. A body that leaves
// the awake set keeps its index, so putting it to sleep later must not touch another body's event.
static int StaleMoveIndexSleepTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );

	enum
	{
		e_count = 16
	};

	b2Circle circle = { { 0.0f, 0.0f }, 0.5f };
	b2BodyId bodyIds[e_count];
	for ( int i = 0; i < e_count; ++i )
	{
		b2BodyDef bodyDef = b2DefaultBodyDef();
		bodyDef.type = b2_dynamicBody;
		bodyDef.position = (b2Pos){ 2.0f * i, 10.0f };
		bodyIds[i] = b2CreateBody( worldId, &bodyDef );
		b2ShapeDef shapeDef = b2DefaultShapeDef();
		b2CreateCircleShape( bodyIds[i], &shapeDef, &circle );
	}

	b2World_Step( worldId, 1.0f / 60.0f, 4 );

	// Disable and enable leave an index that now belongs to another body
	b2Body_SetEnabled( bodyIds[0], false );
	b2World_Step( worldId, 1.0f / 60.0f, 4 );
	b2Body_SetEnabled( bodyIds[0], true );
	b2Body_SetAwake( bodyIds[0], false );
	ENSURE( b2Body_IsAwake( bodyIds[0] ) == false );

	b2BodyEvents events = b2World_GetBodyEvents( worldId );
	ENSURE( events.moveCount == e_count - 1 );
	for ( int i = 0; i < events.moveCount; ++i )
	{
		ENSURE( events.moveEvents[i].fellAsleep == false );
	}

	// Disable and enable leave an index past the end of the events
	b2Body_SetEnabled( bodyIds[15], false );
	b2World_Step( worldId, 1.0f / 60.0f, 4 );
	b2Body_SetEnabled( bodyIds[15], true );
	b2Body_SetAwake( bodyIds[15], false );
	ENSURE( b2Body_IsAwake( bodyIds[15] ) == false );

	// A zero time step clears the events without assigning new indices
	b2World_Step( worldId, 1.0f / 60.0f, 4 );
	b2World_Step( worldId, 0.0f, 4 );
	b2Body_SetAwake( bodyIds[1], false );
	ENSURE( b2Body_IsAwake( bodyIds[1] ) == false );
	ENSURE( b2World_GetBodyEvents( worldId ).moveCount == 0 );

	b2DestroyWorld( worldId );
	return 0;
}

// The snapshot restores into a fresh world with no move events, so a body put to sleep before the
// first replayed step must not use the move index it had when recording started. Box3D issue #197.
static int SleepAfterRestoreTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.workerCount = 1;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2Circle circle = { { 0.0f, 0.0f }, 0.5f };
	b2BodyId bodyIds[16];
	for ( int i = 0; i < 16; ++i )
	{
		b2BodyDef bodyDef = b2DefaultBodyDef();
		bodyDef.type = b2_dynamicBody;
		bodyDef.position = (b2Pos){ 2.0f * i, 10.0f };
		bodyIds[i] = b2CreateBody( worldId, &bodyDef );
		b2ShapeDef shapeDef = b2DefaultShapeDef();
		b2CreateCircleShape( bodyIds[i], &shapeDef, &circle );
	}

	b2World_Step( worldId, 1.0f / 60.0f, 4 );

	b2Recording* rec = b2CreateRecording( 0 );
	ENSURE( rec != NULL );
	b2World_StartRecording( worldId, rec );
	b2Body_SetAwake( bodyIds[15], false );
	b2World_Step( worldId, 1.0f / 60.0f, 4 );
	b2World_StopRecording( worldId );
	b2DestroyWorld( worldId );

	ENSURE( b2ValidateRecording( b2Recording_GetData( rec ), b2Recording_GetSize( rec ), 1 ) );

	b2DestroyRecording( rec );
	return 0;
}

enum ReleaseCase
{
	e_motorSpringForce,
	e_motorLinearHertz,
	e_motorVelocityForce,
	e_motorSpringTorque,
	e_motorAngularHertz,
	e_motorVelocityTorque,
	e_distanceHertz,
	e_distanceLimit,
	e_releaseCaseCount,
};

static b2JointId CreateReleaseJoint( b2BodyId groundId, b2BodyId bodyId, int releaseCase )
{
	switch ( releaseCase )
	{
		case e_motorSpringForce:
		case e_motorLinearHertz:
		case e_motorVelocityForce:
		case e_motorSpringTorque:
		case e_motorAngularHertz:
		case e_motorVelocityTorque:
		{
			b2MotorJointDef def = b2DefaultMotorJointDef();
			def.base.bodyIdA = groundId;
			def.base.bodyIdB = bodyId;
			def.base.localFrameA.p = (b2Vec2){ 0.0f, 4.0f };
			if ( releaseCase == e_motorSpringForce || releaseCase == e_motorLinearHertz )
			{
				def.linearHertz = 5.0f;
				def.linearDampingRatio = 1.0f;
				def.maxSpringForce = 1000.0f;
			}
			else if ( releaseCase == e_motorVelocityForce )
			{
				def.maxVelocityForce = 1000.0f;
			}
			else if ( releaseCase == e_motorVelocityTorque )
			{
				def.maxVelocityTorque = 1000.0f;
			}
			else
			{
				def.angularHertz = 5.0f;
				def.angularDampingRatio = 1.0f;
				def.maxSpringTorque = 1000.0f;
			}
			return b2CreateMotorJoint( b2Body_GetWorld( groundId ), &def );
		}

		default:
		{
			b2DistanceJointDef def = b2DefaultDistanceJointDef();
			def.base.bodyIdA = groundId;
			def.base.bodyIdB = bodyId;
			def.base.localFrameA.p = (b2Vec2){ 0.0f, 6.0f };
			def.restLength = 2.0f;
			def.enableSpring = true;
			if ( releaseCase == e_distanceHertz )
			{
				def.hertz = 5.0f;
				def.dampingRatio = 1.0f;
			}
			else
			{
				def.enableLimit = true;
				def.upperLength = 2.0f;
			}
			return b2CreateDistanceJoint( b2Body_GetWorld( groundId ), &def );
		}
	}
}

static void ReleaseJoint( b2JointId jointId, int releaseCase )
{
	switch ( releaseCase )
	{
		case e_motorSpringForce:
			b2MotorJoint_SetMaxSpringForce( jointId, 0.0f );
			break;
		case e_motorLinearHertz:
			b2MotorJoint_SetLinearHertz( jointId, 0.0f );
			break;
		case e_motorVelocityForce:
			b2MotorJoint_SetMaxVelocityForce( jointId, 0.0f );
			break;
		case e_motorSpringTorque:
			b2MotorJoint_SetMaxSpringTorque( jointId, 0.0f );
			break;
		case e_motorAngularHertz:
			b2MotorJoint_SetAngularHertz( jointId, 0.0f );
			break;
		case e_motorVelocityTorque:
			b2MotorJoint_SetMaxVelocityTorque( jointId, 0.0f );
			break;
		case e_distanceHertz:
			b2DistanceJoint_SetSpringHertz( jointId, 0.0f );
			break;
		default:
			b2DistanceJoint_EnableLimit( jointId, false );
			break;
	}
}

// A joint term that is switched off must let go of a loaded body, not keep warm starting the impulse that held it
static int JointReleasesLoadTest( void )
{
	for ( int releaseCase = 0; releaseCase < e_releaseCaseCount; ++releaseCase )
	{
		b2WorldDef worldDef = b2DefaultWorldDef();
		worldDef.gravity = b2Vec2_zero;
		b2WorldId worldId = b2CreateWorld( &worldDef );

		b2BodyDef bodyDef = b2DefaultBodyDef();
		b2BodyId groundId = b2CreateBody( worldId, &bodyDef );

		bodyDef.type = b2_dynamicBody;
		bodyDef.position = (b2Pos){ 0.0f, 4.0f };
		bodyDef.enableSleep = false;
		b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

		// Unit square, so 1 kg and 1/6 kg m^2
		b2ShapeDef shapeDef = b2DefaultShapeDef();
		b2Polygon box = b2MakeBox( 0.5f, 0.5f );
		b2CreatePolygonShape( bodyId, &shapeDef, &box );

		b2JointId jointId = CreateReleaseJoint( groundId, bodyId, releaseCase );

		bool angular = releaseCase == e_motorSpringTorque || releaseCase == e_motorAngularHertz ||
					   releaseCase == e_motorVelocityTorque;

		b2Vec2 force = angular ? b2Vec2_zero : (b2Vec2){ 0.0f, -10.0f };
		float torque = angular ? 1.0f : 0.0f;

		for ( int i = 0; i < 120; ++i )
		{
			if ( i == 60 )
			{
				b2Vec2 v = b2Body_GetLinearVelocity( bodyId );
				float w = b2Body_GetAngularVelocity( bodyId );
				ENSURE( b2Length( v ) < 0.1f && b2AbsFloat( w ) < 0.1f );
				ReleaseJoint( jointId, releaseCase );
			}

			b2Body_ApplyForceToCenter( bodyId, force, true );
			b2Body_ApplyTorque( bodyId, torque, true );
			b2World_Step( worldId, 1.0f / 60.0f, 4 );
		}

		// Free motion after one second is 10 m/s and 6 rad/s
		if ( angular )
		{
			ENSURE( b2Body_GetAngularVelocity( bodyId ) > 5.0f );
		}
		else
		{
			ENSURE( b2Body_GetLinearVelocity( bodyId ).y < -9.0f );
		}

		b2DestroyWorld( worldId );
	}

	return 0;
}

// Box3D issue #167
static int ShapeApplyWindWakeTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = b2Vec2_zero;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	bodyDef.isAwake = false;
	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

	b2Polygon box = b2MakeBox( 0.25f, 0.25f );
	b2ShapeDef shapeDef = b2DefaultShapeDef();
	b2ShapeId shapeId = b2CreatePolygonShape( bodyId, &shapeDef, &box );

	// Wind needs a prior step
	b2World_Step( worldId, 1.0f / 60.0f, 4 );
	ENSURE( b2Body_IsAwake( bodyId ) == false );

	b2Shape_ApplyWind( shapeId, (b2Vec2){ 20.0f, 0.0f }, 1.0f, 0.0f, false );
	ENSURE( b2Body_IsAwake( bodyId ) == false );

	b2Shape_ApplyWind( shapeId, (b2Vec2){ 20.0f, 0.0f }, 1.0f, 0.0f, true );
	ENSURE( b2Body_IsAwake( bodyId ) );

	b2World_Step( worldId, 1.0f / 60.0f, 4 );

	ENSURE( b2Body_GetLinearVelocity( bodyId ).x > 0.0f );

	b2DestroyWorld( worldId );
	return 0;
}

// Wind on a light body must not push it past the wind speed
static int ShapeWindStabilityTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = b2Vec2_zero;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	bodyDef.linearDamping = 0.0f;
	bodyDef.angularDamping = 0.0f;

	b2ShapeDef shapeDef = b2DefaultShapeDef();
	shapeDef.density = 1.0f;

	bodyDef.position = (b2Pos){ 0.0f, 0.0f };
	b2BodyId circleBodyId = b2CreateBody( worldId, &bodyDef );
	b2Circle circle = { { 0.0f, 0.0f }, 0.1f };
	b2ShapeId circleShapeId = b2CreateCircleShape( circleBodyId, &shapeDef, &circle );

	bodyDef.position = (b2Pos){ 0.0f, 2.0f };
	b2BodyId boxBodyId = b2CreateBody( worldId, &bodyDef );
	b2Polygon box = b2MakeBox( 0.025f, 0.125f );
	b2ShapeId boxShapeId = b2CreatePolygonShape( boxBodyId, &shapeDef, &box );

	// Wind needs a prior step
	b2World_Step( worldId, 1.0f / 60.0f, 1 );

	b2Vec2 wind = { 20.0f, 0.0f };
	for ( int i = 0; i < 120; ++i )
	{
		b2Shape_ApplyWind( circleShapeId, wind, 1.0f, 0.0f, true );
		b2Shape_ApplyWind( boxShapeId, wind, 1.0f, 0.0f, true );
		b2World_Step( worldId, 1.0f / 60.0f, 1 );

		b2Vec2 circleVelocity = b2Body_GetLinearVelocity( circleBodyId );
		b2Vec2 boxVelocity = b2Body_GetLinearVelocity( boxBodyId );
		ENSURE( circleVelocity.x <= 1.0001f * wind.x );
		ENSURE( boxVelocity.x <= 1.0001f * wind.x );
		ENSURE_SMALL( circleVelocity.y, 0.001f );
		ENSURE_SMALL( boxVelocity.y, 0.001f );
	}

	ENSURE( b2Body_GetLinearVelocity( circleBodyId ).x > 19.0f );
	ENSURE( b2Body_GetLinearVelocity( boxBodyId ).x > 19.0f );

	b2DestroyWorld( worldId );
	return 0;
}

// Half density bodies settle half submerged
static int ShapeApplyBuoyancyTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	b2ShapeDef shapeDef = b2DefaultShapeDef();
	shapeDef.density = 1.0f;

	bodyDef.position = (b2Pos){ -4.0f, 2.0f };
	b2BodyId circleBodyId = b2CreateBody( worldId, &bodyDef );
	b2Circle circle = { { 0.0f, 0.0f }, 0.5f };
	b2ShapeId circleShapeId = b2CreateCircleShape( circleBodyId, &shapeDef, &circle );

	bodyDef.position = (b2Pos){ 0.0f, 2.0f };
	b2BodyId boxBodyId = b2CreateBody( worldId, &bodyDef );
	b2Polygon box = b2MakeBox( 1.0f, 0.5f );
	b2ShapeId boxShapeId = b2CreatePolygonShape( boxBodyId, &shapeDef, &box );

	bodyDef.position = (b2Pos){ 4.0f, 2.0f };
	b2BodyId capsuleBodyId = b2CreateBody( worldId, &bodyDef );
	b2Capsule capsule = { { -0.5f, 0.0f }, { 0.5f, 0.0f }, 0.25f };
	b2ShapeId capsuleShapeId = b2CreateCapsuleShape( capsuleBodyId, &shapeDef, &capsule );

	bodyDef.position = (b2Pos){ 8.0f, 2.0f };
	b2BodyId roundedBodyId = b2CreateBody( worldId, &bodyDef );
	b2Polygon roundedBox = b2MakeRoundedBox( 0.5f, 0.25f, 0.25f );
	b2ShapeId roundedShapeId = b2CreatePolygonShape( roundedBodyId, &shapeDef, &roundedBox );

	b2Vec2 up = { 0.0f, 1.0f };
	b2Pos waterPosition = { 0.0f, 0.0f };
	b2ShapeId shapeIds[] = { circleShapeId, boxShapeId, capsuleShapeId, roundedShapeId };
	b2BodyId bodyIds[] = { circleBodyId, boxBodyId, capsuleBodyId, roundedBodyId };

	for ( int i = 0; i < 600; ++i )
	{
		for ( int j = 0; j < 4; ++j )
		{
			b2Shape_ApplyBuoyancy( shapeIds[j], up, waterPosition, 2.0f, b2Vec2_zero, 2.0f, 1.0f, true );
		}

		b2World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	// Rounded polygon mass treats the corners as square, so that body is heavier than its true area
	float trueArea = 1.0f * 0.5f + 2.0f * 0.25f * ( 1.0f + 0.5f ) + B2_PI * 0.25f * 0.25f;
	float roundedDepth = ( b2Body_GetMass( roundedBodyId ) / 2.0f - 0.5f * trueArea ) / 1.5f;
	float expectedHeights[] = { 0.0f, 0.0f, 0.0f, -roundedDepth };

	for ( int j = 0; j < 4; ++j )
	{
		b2Pos p = b2Body_GetPosition( bodyIds[j] );
		ENSURE_SMALL( (float)p.y - expectedHeights[j], 0.002f );
		ENSURE_SMALL( b2Length( b2Body_GetLinearVelocity( bodyIds[j] ) ), 0.01f );
	}

	// Out of the water, a sleeping body stays asleep
	b2Body_SetAwake( boxBodyId, false );
	b2Pos lowPosition = { 0.0f, -10.0f };
	b2Shape_ApplyBuoyancy( boxShapeId, up, lowPosition, 2.0f, b2Vec2_zero, 2.0f, 1.0f, true );
	ENSURE( b2Body_IsAwake( boxBodyId ) == false );

	b2Shape_ApplyBuoyancy( boxShapeId, up, waterPosition, 2.0f, b2Vec2_zero, 2.0f, 1.0f, false );
	ENSURE( b2Body_IsAwake( boxBodyId ) == false );

	b2Shape_ApplyBuoyancy( boxShapeId, up, waterPosition, 2.0f, b2Vec2_zero, 2.0f, 1.0f, true );
	ENSURE( b2Body_IsAwake( boxBodyId ) );

	// A disabled body is ignored rather than woken
	b2Body_SetEnabled( boxBodyId, false );
	b2Shape_ApplyBuoyancy( boxShapeId, up, waterPosition, 2.0f, b2Vec2_zero, 2.0f, 1.0f, true );
	b2Shape_ApplyWind( boxShapeId, (b2Vec2){ 10.0f, 0.0f }, 1.0f, 1.0f, true );
	ENSURE( b2Body_IsEnabled( boxBodyId ) == false );

	b2DestroyWorld( worldId );
	return 0;
}

// Drag on a body much lighter than the water it displaces must not overshoot
static int ShapeBuoyancyDragStabilityTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = b2Vec2_zero;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	bodyDef.linearVelocity = (b2Vec2){ 5.0f, 0.0f };
	bodyDef.angularVelocity = 10.0f;
	bodyDef.linearDamping = 0.0f;
	bodyDef.angularDamping = 0.0f;
	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

	b2ShapeDef shapeDef = b2DefaultShapeDef();
	shapeDef.density = 0.01f;
	b2Polygon box = b2MakeBox( 0.5f, 0.5f );
	b2ShapeId shapeId = b2CreatePolygonShape( bodyId, &shapeDef, &box );

	// Buoyancy needs a prior step
	b2World_Step( worldId, 1.0f / 60.0f, 1 );

	b2Vec2 up = { 0.0f, 1.0f };
	b2Pos waterPosition = { 0.0f, 10.0f };

	for ( int i = 0; i < 120; ++i )
	{
		b2Shape_ApplyBuoyancy( shapeId, up, waterPosition, 2.0f, b2Vec2_zero, 5.0f, 5.0f, true );
		b2World_Step( worldId, 1.0f / 60.0f, 1 );

		ENSURE( b2Length( b2Body_GetLinearVelocity( bodyId ) ) <= 5.0f );
		ENSURE( b2AbsFloat( b2Body_GetAngularVelocity( bodyId ) ) <= 10.0f );
	}

	ENSURE_SMALL( b2Length( b2Body_GetLinearVelocity( bodyId ) ), 0.001f );
	ENSURE_SMALL( b2Body_GetAngularVelocity( bodyId ), 0.001f );

	b2DestroyWorld( worldId );
	return 0;
}

// Buoyancy just past full submersion must match the clipped result just short of it
static int ShapeBuoyancyContinuityTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );

	// Buoyancy needs a prior step
	b2World_Step( worldId, 1.0f / 60.0f, 1 );

	b2Capsule capsule = { { -0.5f, 0.1f }, { 0.4f, -0.2f }, 0.3f };
	b2Polygon roundedBox = b2MakeOffsetRoundedBox( 0.6f, 0.2f, (b2Vec2){ 0.1f, 0.2f }, b2MakeRot( 0.4f ), 0.15f );
	b2Polygon box = b2MakeOffsetBox( 0.6f, 0.2f, (b2Vec2){ 0.1f, 0.2f }, b2MakeRot( 0.4f ) );

	for ( int type = 0; type < 3; ++type )
	{
		float velocities[2];
		float angularDeltas[2];
		for ( int pass = 0; pass < 2; ++pass )
		{
			b2BodyDef bodyDef = b2DefaultBodyDef();
			bodyDef.type = b2_dynamicBody;
			bodyDef.gravityScale = 0.0f;
			bodyDef.position = (b2Pos){ 3.0f * type, 0.0f };
			bodyDef.rotation = b2MakeRot( 0.7f );
			bodyDef.angularVelocity = 2.0f;
			b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

			b2ShapeDef shapeDef = b2DefaultShapeDef();
			b2ShapeId shapeId;
			if ( type == 0 )
			{
				shapeId = b2CreateCapsuleShape( bodyId, &shapeDef, &capsule );
			}
			else if ( type == 1 )
			{
				shapeId = b2CreatePolygonShape( bodyId, &shapeDef, &roundedBox );
			}
			else
			{
				shapeId = b2CreatePolygonShape( bodyId, &shapeDef, &box );
			}

			b2Transform xf = { { 3.0f * type, 0.0f }, b2MakeRot( 0.7f ) };
			float top;
			if ( type == 0 )
			{
				top = b2MaxFloat( b2TransformPoint( xf, capsule.center1 ).y, b2TransformPoint( xf, capsule.center2 ).y ) +
					  capsule.radius;
			}
			else
			{
				const b2Polygon* polygon = type == 1 ? &roundedBox : &box;
				top = -FLT_MAX;
				for ( int i = 0; i < polygon->count; ++i )
				{
					top = b2MaxFloat( top, b2TransformPoint( xf, polygon->vertices[i] ).y );
				}
				top += polygon->radius;
			}
			float offset = pass == 0 ? top + 0.01f : top - 0.0001f;
			b2Pos waterPosition = { 0.0f, offset };
			b2Shape_ApplyBuoyancy( shapeId, (b2Vec2){ 0.0f, 1.0f }, waterPosition, 2.0f, b2Vec2_zero, 0.0f, 1.0f, true );

			b2World_Step( worldId, 1.0f / 60.0f, 1 );
			velocities[pass] = b2Body_GetLinearVelocity( bodyId ).y;
			angularDeltas[pass] = b2Body_GetAngularVelocity( bodyId ) - 2.0f;
			b2DestroyBody( bodyId );
		}

		ENSURE( velocities[0] > 0.0f );
		ENSURE_SMALL( velocities[1] / velocities[0] - 1.0f, 0.0001f );
		ENSURE( angularDeltas[0] != 0.0f );
		ENSURE_SMALL( angularDeltas[1] / angularDeltas[0] - 1.0f, 0.0001f );
	}

	b2DestroyWorld( worldId );
	return 0;
}

static int CheckShapeCentroid( b2ShapeId shapeId, b2Vec2 expected )
{
	b2World* world = b2GetWorld( shapeId.world0 );
	b2Shape* shape = b2Array_Get( world->shapes, shapeId.index1 - 1 );
	ENSURE( b2Distance( shape->localCentroid, b2GetShapeCentroid( shape ) ) < FLT_EPSILON );
	ENSURE( b2Distance( shape->localCentroid, expected ) < 1.0e-5f );
	return 0;
}

// Box3D issue #206
static int ShapeSetGeometryCentroidTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

	b2Polygon box = b2MakeBox( 0.5f, 0.5f );
	b2ShapeDef shapeDef = b2DefaultShapeDef();
	b2ShapeId shapeId = b2CreatePolygonShape( bodyId, &shapeDef, &box );
	ENSURE( CheckShapeCentroid( shapeId, b2Vec2_zero ) == 0 );

	b2Vec2 offset = { 2.0f, -1.0f };
	b2Polygon offsetBox = b2MakeOffsetBox( 0.5f, 0.5f, offset, b2Rot_identity );
	b2Shape_SetPolygon( shapeId, &offsetBox );
	ENSURE( CheckShapeCentroid( shapeId, offset ) == 0 );

	b2Circle movedCircle = { { -3.0f, 1.0f }, 0.5f };
	b2Shape_SetCircle( shapeId, &movedCircle );
	ENSURE( CheckShapeCentroid( shapeId, movedCircle.center ) == 0 );

	b2Capsule movedCapsule = { { 1.0f, 2.0f }, { 3.0f, 2.0f }, 0.25f };
	b2Shape_SetCapsule( shapeId, &movedCapsule );
	ENSURE( CheckShapeCentroid( shapeId, (b2Vec2){ 2.0f, 2.0f } ) == 0 );

	b2Segment movedSegment = { { -1.0f, 3.0f }, { 1.0f, 5.0f } };
	b2Shape_SetSegment( shapeId, &movedSegment );
	ENSURE( CheckShapeCentroid( shapeId, (b2Vec2){ 0.0f, 4.0f } ) == 0 );

	b2World_Step( worldId, 1.0f / 60.0f, 4 );

	b2DestroyWorld( worldId );
	return 0;
}

// A recycled contact skips the material update, so a material change must break recycling. Box3D issue #209.
static int ShapeMaterialRecycleTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	b2BodyId groundId = b2CreateBody( worldId, &bodyDef );
	b2Polygon groundBox = b2MakeBox( 10.0f, 0.5f );
	b2ShapeDef shapeDef = b2DefaultShapeDef();
	b2ShapeId groundShapeId = b2CreatePolygonShape( groundId, &shapeDef, &groundBox );

	bodyDef.type = b2_dynamicBody;
	bodyDef.position = (b2Pos){ 0.0f, 1.0f };
	bodyDef.enableSleep = false;
	b2BodyId crateId = b2CreateBody( worldId, &bodyDef );
	b2Polygon crateBox = b2MakeBox( 0.5f, 0.5f );
	b2CreatePolygonShape( crateId, &shapeDef, &crateBox );

	float timeStep = 1.0f / 60.0f;
	for ( int i = 0; i < 60; ++i )
	{
		b2World_Step( worldId, timeStep, 4 );
	}

	ENSURE( b2World_GetCounters( worldId ).recycledContactCount > 0 );

	b2SurfaceMaterial material = b2Shape_GetSurfaceMaterial( groundShapeId );
	material.tangentVelocity = 1.0f;
	b2Shape_SetSurfaceMaterial( groundShapeId, &material );

	for ( int i = 0; i < 60; ++i )
	{
		b2World_Step( worldId, timeStep, 4 );
	}

	ENSURE( b2AbsFloat( b2Body_GetLinearVelocity( crateId ).x ) > 0.9f );

	b2DestroyWorld( worldId );
	return 0;
}

int WorldTest( void )
{
	RUN_SUBTEST( HelloWorld );
	RUN_SUBTEST( EmptyWorld );
	RUN_SUBTEST( DestroyAllBodiesWorld );
	RUN_SUBTEST( TestIsValid );
	RUN_SUBTEST( TestWorldRecycle );
	RUN_SUBTEST( TestWorldCoverage );
	RUN_SUBTEST( TestSensor );
	RUN_SUBTEST( TestSetWorkerCount );
	RUN_SUBTEST( ChainSegmentShapeTest );
	RUN_SUBTEST( SetBulletDriftTest );
	RUN_SUBTEST( DeferredMassFlagSyncTest );
	RUN_SUBTEST( EnableSleepFlagSyncTest );
	RUN_SUBTEST( EnableContactRecyclingTest );
	RUN_SUBTEST( PreSolveRejectRecycleTest );
	RUN_SUBTEST( PreSolveToggleTest );
	RUN_SUBTEST( EnlargedProxyDestroyedTest );
	RUN_SUBTEST( BroadPhasePairsTest );
	RUN_SUBTEST( BodySimLocatorTest );
	RUN_SUBTEST( NonDynamicJointDisableTest );
	RUN_SUBTEST( StaleMoveIndexSleepTest );
	RUN_SUBTEST( SleepAfterRestoreTest );
	RUN_SUBTEST( JointReleasesLoadTest );
	RUN_SUBTEST( ShapeApplyWindWakeTest );
	RUN_SUBTEST( ShapeWindStabilityTest );
	RUN_SUBTEST( ShapeApplyBuoyancyTest );
	RUN_SUBTEST( ShapeBuoyancyDragStabilityTest );
	RUN_SUBTEST( ShapeBuoyancyContinuityTest );
	RUN_SUBTEST( ShapeSetGeometryCentroidTest );
	RUN_SUBTEST( ShapeMaterialRecycleTest );

	return 0;
}
