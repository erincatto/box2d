// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

#include "solver.h"

#include "aabb.h"
#include "arena_allocator.h"
#include "bitset.h"
#include "body.h"
#include "contact.h"
#include "contact_solver.h"
#include "core.h"
#include "dynamic_tree.h"
#include "island.h"
#include "joint.h"
#include "physics_world.h"
#include "platform.h"
#include "sensor.h"
#include "shape.h"
#include "solver_set.h"
#include "task.h"

#include <limits.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

// these are useful for solver testing
#define ITERATIONS 1
#define RELAX_ITERATIONS 1

// Integrate velocities and apply damping
static void b2IntegrateVelocitiesTask( b2SolverBlock block, b2StepContext* context )
{
	b2TracyCZoneNC( integrate_velocity, "IntVel", b2_colorDeepPink, true );

	b2BodyState* states = context->states;
	b2BodySim* sims = context->sims;

	B2_VALIDATE( block.startIndex + block.count <= context->world->solverSets.data[b2_awakeSet].bodyStates.count );

	b2Vec2 gravity = context->world->gravity;
	float h = context->h;

	for ( int i = block.startIndex; i < block.startIndex + block.count; ++i )
	{
		b2BodySim* sim = sims + i;
		b2BodyState* state = states + i;

		b2Vec2 v = state->linearVelocity;
		float w = state->angularVelocity;

		// Apply forces, torque, gravity, and damping
		// Apply damping.
		// Differential equation: dv/dt + c * v = 0
		// Solution: v(t) = v0 * exp(-c * t)
		// Time step: v(t + dt) = v0 * exp(-c * (t + dt)) = v0 * exp(-c * t) * exp(-c * dt) = v(t) * exp(-c * dt)
		// v2 = exp(-c * dt) * v1
		// Pade approximation:
		// v2 = v1 * 1 / (1 + c * dt)
		// Skip the divisions for the common case of no damping. 1 / (1 + h * 0) is exactly 1.
		float linearDamping = sim->linearDamping != 0.0f ? 1.0f / ( 1.0f + h * sim->linearDamping ) : 1.0f;
		float angularDamping = sim->angularDamping != 0.0f ? 1.0f / ( 1.0f + h * sim->angularDamping ) : 1.0f;

		// Gravity scale will be zero for kinematic bodies
		float gravityScale = sim->invMass > 0.0f ? sim->gravityScale : 0.0f;

		// lvd = h * im * f + h * g
		b2Vec2 linearVelocityDelta =
			b2Add( b2MulSV( h * sim->invMass, sim->force ), b2MulSV( h * gravityScale, gravity ) );
		float angularVelocityDelta = h * sim->invInertia * sim->torque;

		v = b2MulAdd( linearVelocityDelta, linearDamping, v );
		w = angularVelocityDelta + angularDamping * w;

		state->linearVelocity = v;
		state->angularVelocity = w;
	}

	b2TracyCZoneEnd( integrate_velocity );
}

#define B2_MAX_CONTINUOUS_SENSOR_HITS 8

struct b2ContinuousContext
{
	b2World* world;
	b2BodySim* fastBodySim;
	b2Shape* fastShape;
	b2Vec2 centroid1, centroid2;
	b2Sweep sweep;
	b2Pos base;
	float fraction;
	b2SensorHit sensorHits[B2_MAX_CONTINUOUS_SENSOR_HITS];
	float sensorFractions[B2_MAX_CONTINUOUS_SENSOR_HITS];
	int sensorCount;
};

#define B2_CORE_FRACTION 0.25f

// This is called from b2DynamicTree_OverlapAABB for continuous collision
static bool b2ContinuousQueryCallback( int proxyId, uint64_t userData, void* context )
{
	B2_UNUSED( proxyId );

	int shapeId = (int)userData;
	struct b2ContinuousContext* continuousContext = context;
	b2Shape* fastShape = continuousContext->fastShape;
	b2BodySim* fastBodySim = continuousContext->fastBodySim;

	B2_ASSERT( fastShape->sensorIndex == B2_NULL_INDEX );

	// Skip same shape
	if ( shapeId == fastShape->id )
	{
		return true;
	}

	b2World* world = continuousContext->world;
	b2Shape* shape = b2Array_Get( world->shapes, shapeId );

	// Skip same body
	if ( shape->bodyId == fastShape->bodyId )
	{
		return true;
	}

	// Skip sensors unless the shapes want sensor events
	bool isSensor = shape->sensorIndex != B2_NULL_INDEX;
	if ( isSensor && ( shape->enableSensorEvents == false || fastShape->enableSensorEvents == false ) )
	{
		return true;
	}

	// Skip filtered shapes
	bool canCollide = b2ShouldFiltersCollide( fastShape->filter, shape->filter );
	if ( canCollide == false )
	{
		return true;
	}

	b2Body* body = b2Array_Get( world->bodies, shape->bodyId );

	b2BodySim* bodySim = b2GetBodySim( world, body );
	B2_ASSERT( body->type == b2_staticBody || ( fastBodySim->flags & b2_isBullet ) );

	// Skip bullets
	// Warning: it is only safe to read flags from other bodies, not body sims because there are
	// body sim flag writes in the continuous solver.
	if ( body->flags & b2_isBullet )
	{
		return true;
	}

	// Skip filtered bodies
	b2Body* fastBody = b2Array_Get( world->bodies, fastBodySim->bodyId );
	canCollide = b2ShouldBodiesCollide( world, fastBody, body );
	if ( canCollide == false )
	{
		return true;
	}

	// Custom user filtering
	if ( shape->enableCustomFiltering || fastShape->enableCustomFiltering )
	{
		b2CustomFilterCallbackFcn* customFilterFcn = world->customFilterFcn;
		if ( customFilterFcn != NULL )
		{
			b2ShapeId idA = { shape->id + 1, world->worldId, shape->generation };
			b2ShapeId idB = { fastShape->id + 1, world->worldId, fastShape->generation };
			canCollide = customFilterFcn( idA, idB, world->customFilterContext );
			if ( canCollide == false )
			{
				return true;
			}
		}
	}

	// Early out on fast parallel movement over a chain shape.
	if ( shape->type == b2_chainSegmentShape )
	{
		b2Transform transform = b2ToRelativeTransform( bodySim->transform, continuousContext->base );
		b2Vec2 p1 = b2TransformPoint( transform, shape->chainSegment.segment.point1 );
		b2Vec2 p2 = b2TransformPoint( transform, shape->chainSegment.segment.point2 );
		b2Vec2 e = b2Sub( p2, p1 );
		float length;
		e = b2GetLengthAndNormalize( &length, e );
		if ( length > B2_LINEAR_SLOP )
		{
			b2Vec2 c1 = continuousContext->centroid1;
			float separation1 = b2Cross( b2Sub( c1, p1 ), e );
			b2Vec2 c2 = continuousContext->centroid2;
			float separation2 = b2Cross( b2Sub( c2, p1 ), e );

			float coreDistance = B2_CORE_FRACTION * fastBodySim->minExtent;

			// Consider if the center is over the chain segment by a convex vertex.
			bool behind = separation1 < 0.0f;
			if ( behind )
			{
				const float convexTol = 0.01f;
				b2Vec2 g1 = b2TransformPoint( transform, shape->chainSegment.ghost1 );
				b2Vec2 g2 = b2TransformPoint( transform, shape->chainSegment.ghost2 );
				b2Vec2 e0 = b2Normalize( b2Sub( p1, g1 ) );
				b2Vec2 e2 = b2Normalize( b2Sub( g2, p2 ) );
				if ( b2Cross( e0, e ) >= convexTol && b2Cross( b2Sub( c1, p1 ), e0 ) >= 0.0f )
				{
					behind = false;
				}

				if ( b2Cross( e, e2 ) >= convexTol && b2Cross( b2Sub( c1, p2 ), e2 ) >= 0.0f )
				{
					behind = false;
				}
			}

			if ( behind || ( separation1 - separation2 < coreDistance && separation2 > coreDistance ) )
			{
				// Minimal clipping
				return true;
			}
		}
	}

	// todo_erin testing early out for segments
#if 0
	if ( shape->type == b2_segmentShape )
	{
		b2Transform transform = bodySim->transform;
		b2Vec2 p1 = b2TransformPoint( transform, shape->segment.point1 );
		b2Vec2 p2 = b2TransformPoint( transform, shape->segment.point2 );
		b2Vec2 e = b2Sub( p2, p1 );
		b2Vec2 c1 = continuousContext->centroid1;
		b2Vec2 c2 = continuousContext->centroid2;
		float offset1 = b2Cross( b2Sub( c1, p1 ), e );
		float offset2 = b2Cross( b2Sub( c2, p1 ), e );

		if ( offset1 > 0.0f && offset2 > 0.0f )
		{
			// Started behind or finished in front
			return true;
		}

		if ( offset1 < 0.0f && offset2 < 0.0f )
		{
			// Started behind or finished in front
			return true;
		}
	}
#endif

	b2TOIInput input;
	input.proxyA = b2MakeShapeDistanceProxy( shape );
	input.proxyB = b2MakeShapeDistanceProxy( fastShape );
	input.sweepA = b2MakeRelativeSweep( bodySim, continuousContext->base );
	input.sweepB = continuousContext->sweep;
	input.maxFraction = continuousContext->fraction;

	b2TOIOutput output = b2ComputeTimeOfImpact( &input );
	if ( isSensor )
	{
		// Only accept a sensor hit that is sooner than the current solid hit.
		if ( output.fraction <= continuousContext->fraction &&
			 continuousContext->sensorCount < B2_MAX_CONTINUOUS_SENSOR_HITS )
		{
			int index = continuousContext->sensorCount;

			// The hit shape is a sensor
			b2SensorHit sensorHit = {
				.sensorId = shape->id,
				.visitorId = fastShape->id,
			};

			continuousContext->sensorHits[index] = sensorHit;
			continuousContext->sensorFractions[index] = output.fraction;
			continuousContext->sensorCount += 1;
		}
	}
	else
	{
		float hitFraction = continuousContext->fraction;
		bool didHit = false;

		if ( 0.0f < output.fraction && output.fraction < continuousContext->fraction )
		{
			hitFraction = output.fraction;
			didHit = true;
		}

		if ( didHit == false && 0.0f == output.fraction &&
			 ( fastShape->type == b2_polygonShape || fastShape->type == b2_capsuleShape ) )
		{
			// Shrink the shape.
			b2Vec2 centroid = b2GetShapeCentroid( fastShape );
			b2ShapeExtent extent = b2ComputeShapeExtent( fastShape, centroid );
			float inset = 0.5f * extent.minExtent;
			b2Vec2 coreVertices[B2_MAX_POLYGON_VERTICES];
			b2TOIInput coreInput = input;

			if ( fastShape->type == b2_capsuleShape )
			{
				const b2Capsule* capsule = &fastShape->capsule;
				coreInput.proxyB = b2MakeProxy( &capsule->center1, 2, b2MaxFloat( capsule->radius - inset, 0.0f ) );
			}
			else
			{
				const b2Polygon* polygon = &fastShape->polygon;
				int count = polygon->count;
				if ( inset <= polygon->radius )
				{
					coreInput.proxyB = b2MakeProxy( polygon->vertices, count, polygon->radius - inset );
				}
				else
				{
					float offset = inset - polygon->radius;
					for ( int i = 0; i < count; ++i )
					{
						b2Vec2 n0 = polygon->normals[i > 0 ? i - 1 : count - 1];
						b2Vec2 n1 = polygon->normals[i];
						float scale = offset / ( 1.0f + b2Dot( n0, n1 ) );
						coreVertices[i] = b2MulSub( polygon->vertices[i], scale, b2Add( n0, n1 ) );
					}
					coreInput.proxyB = b2MakeProxy( coreVertices, count, 0.0f );
				}
			}

			b2TOIOutput coreOutput = b2ComputeTimeOfImpact( &coreInput );
			if ( 0.0f < coreOutput.fraction && coreOutput.fraction < continuousContext->fraction )
			{
				output = coreOutput;
				hitFraction = coreOutput.fraction;
				didHit = true;
			}
		}

		if ( didHit == false && 0.0f == output.fraction )
		{
			// fallback to TOI of a small circle around the fast shape centroid
			b2Vec2 centroid = b2GetShapeCentroid( fastShape );
			b2ShapeExtent extent = b2ComputeShapeExtent( fastShape, centroid );
			float radius = B2_CORE_FRACTION * extent.minExtent;
			input.proxyB = b2MakeProxy( &centroid, 1, radius );
			output = b2ComputeTimeOfImpact( &input );
			if ( 0.0f < output.fraction && output.fraction < continuousContext->fraction )
			{
				hitFraction = output.fraction;
				didHit = true;
			}
		}

		if ( didHit && ( shape->enablePreSolveEvents || fastShape->enablePreSolveEvents ) &&
			 world->preContinuousFcn != NULL )
		{
			b2ShapeId shapeIdA = { shape->id + 1, world->worldId, shape->generation };
			b2ShapeId shapeIdB = { fastShape->id + 1, world->worldId, fastShape->generation };

			// TOI runs in the base frame, lift the hit point back to world for the callback
			b2Pos worldPoint = b2OffsetPos( continuousContext->base, output.point );
			didHit = world->preContinuousFcn( shapeIdA, shapeIdB, worldPoint, output.normal, world->preSolveContext );
		}

		if ( didHit )
		{
			continuousContext->fraction = hitFraction;
		}
	}

	// Continue query
	return true;
}

// Continuous collision of dynamic versus static
static void b2SolveContinuous( b2World* world, int bodySimIndex, b2TaskContext* taskContext, float dt )
{
	b2TracyCZoneNC( ccd, "CCD", b2_colorDarkGoldenRod, true );

	b2SolverSet* awakeSet = b2Array_Get( world->solverSets, b2_awakeSet );
	b2BodySim* fastBodySim = b2Array_Get( awakeSet->bodySims, bodySimIndex );
	B2_VALIDATE( fastBodySim->flags & b2_isFast );

	// Re-center the sweep on the fast body so the TOI and the swept query stay in float precision
	b2Pos base = fastBodySim->center0;
	b2Sweep sweep = b2MakeRelativeSweep( fastBodySim, base );

	b2Transform xf1;
	xf1.q = sweep.q1;
	xf1.p = b2Sub( sweep.c1, b2RotateVector( sweep.q1, sweep.localCenter ) );

	b2Transform xf2;
	xf2.q = sweep.q2;
	xf2.p = b2Sub( sweep.c2, b2RotateVector( sweep.q2, sweep.localCenter ) );

	b2DynamicTree* staticTree = world->broadPhase.trees + b2_staticBody;
	b2DynamicTree* kinematicTree = world->broadPhase.trees + b2_kinematicBody;
	b2DynamicTree* dynamicTree = world->broadPhase.trees + b2_dynamicBody;
	b2Body* fastBody = b2Array_Get( world->bodies, fastBodySim->bodyId );

	struct b2ContinuousContext context = { 0 };
	context.world = world;
	context.sweep = sweep;
	context.base = base;
	context.fastBodySim = fastBodySim;
	context.fraction = 1.0f;

	bool isBullet = ( fastBodySim->flags & b2_isBullet ) != 0;

	int shapeId = fastBody->headShapeId;
	while ( shapeId != B2_NULL_INDEX )
	{
		b2Shape* fastShape = b2Array_Get( world->shapes, shapeId );
		shapeId = fastShape->nextShapeId;

		context.fastShape = fastShape;
		context.centroid1 = b2TransformPoint( xf1, fastShape->localCentroid );
		context.centroid2 = b2TransformPoint( xf2, fastShape->localCentroid );

		b2AABB box1 = fastShape->aabb;

		// xf2 is in the base frame, compute the tight box near the origin then lift to world
		b2AABB box2 = b2OffsetAABB( b2ComputeShapeAABB( fastShape, b2MakeWorldTransform( xf2 ) ), base );

		// Store this to avoid double computation in the case there is no impact event
		fastShape->aabb = box2;

		// No continuous collision for sensors (but still need the updated bounds)
		if ( fastShape->sensorIndex != B2_NULL_INDEX )
		{
			continue;
		}

		b2AABB sweptBox = b2AABB_Union( box1, box2 );

		b2DynamicTree_OverlapAABB( staticTree, sweptBox, B2_DEFAULT_MASK_BITS, b2ContinuousQueryCallback, &context );

		if ( isBullet )
		{
			b2DynamicTree_OverlapAABB( kinematicTree, sweptBox, B2_DEFAULT_MASK_BITS, b2ContinuousQueryCallback,
									   &context );
			b2DynamicTree_OverlapAABB( dynamicTree, sweptBox, B2_DEFAULT_MASK_BITS, b2ContinuousQueryCallback,
									   &context );
		}
	}

	const float speculativeDistance = B2_SPECULATIVE_DISTANCE;

	if ( context.fraction < 1.0f )
	{
		// Handle time of impact event
		b2Rot q = b2NLerp( sweep.q1, sweep.q2, context.fraction );
		b2Vec2 c = b2Lerp( sweep.c1, sweep.c2, context.fraction );
		b2Vec2 origin = b2Sub( c, b2RotateVector( q, sweep.localCenter ) );

		// Advance body, lifting the base frame result back to world
		fastBodySim->transform.q = q;
		fastBodySim->transform.p = b2OffsetPos( base, origin );
		fastBodySim->center = b2OffsetPos( base, c );
		fastBodySim->rotation0 = q;
		fastBodySim->center0 = fastBodySim->center;

		// Warning: writing to the body sim flags means we should not read from other body sim flags in this function.
		fastBodySim->flags |= b2_hadTimeOfImpact;

		// Timeloss means there is a lost gravity contribution. Other forces and torques are ignored for now.
		b2BodyState* fastBodyState = b2Array_Get( awakeSet->bodyStates, bodySimIndex );
		b2Vec2 v = fastBodyState->linearVelocity;
		float timeLoss = ( 1.0f - context.fraction ) * dt;
		b2Vec2 dv = b2MulSV( -timeLoss * fastBodySim->gravityScale, world->gravity );
		fastBodyState->linearVelocity = b2Add( v, dv );

		// Update body move event
		b2BodyMoveEvent* event = b2Array_Get( world->bodyMoveEvents, bodySimIndex );
		event->transform = fastBodySim->transform;

		// Prepare AABBs for broad-phase.
		// Even though a body is fast, it may not move much. So the AABB may not need enlargement.

		shapeId = fastBody->headShapeId;
		while ( shapeId != B2_NULL_INDEX )
		{
			b2Shape* shape = b2Array_Get( world->shapes, shapeId );

			// Must recompute aabb at the interpolated transform
			b2AABB aabb = b2ComputeFatShapeAABB( shape, fastBodySim->transform, speculativeDistance );
			shape->aabb = aabb;

			b2AABB* shapeFatAABB = world->fatAABBs.data + shapeId;
			if ( b2AABB_Contains( *shapeFatAABB, aabb ) == false )
			{
				float margin = shape->aabbMargin;
				b2AABB fatAABB;
				fatAABB.lowerBound.x = aabb.lowerBound.x - margin;
				fatAABB.lowerBound.y = aabb.lowerBound.y - margin;
				fatAABB.upperBound.x = aabb.upperBound.x + margin;
				fatAABB.upperBound.y = aabb.upperBound.y + margin;
				*shapeFatAABB = fatAABB;

				// Regular bodies mark the hierarchy as enlarged using atomic operations.
				// Bullets are handled separately at a later stage.
				if ( isBullet == false )
				{
					b2BroadPhase_MarkProxyMoved( &world->broadPhase, shape->proxyKey, fatAABB );
				}
				else
				{
					fastBodySim->flags |= b2_enlargeBulletBounds;
				}
			}

			shapeId = shape->nextShapeId;
		}
	}
	else
	{
		// No time of impact event

		// Advance body
		fastBodySim->rotation0 = fastBodySim->transform.q;
		fastBodySim->center0 = fastBodySim->center;

		// Prepare AABBs for broad-phase
		shapeId = fastBody->headShapeId;
		while ( shapeId != B2_NULL_INDEX )
		{
			b2Shape* shape = b2Array_Get( world->shapes, shapeId );

			// shape->aabb is still valid from above

			b2AABB* shapeFatAABB = world->fatAABBs.data + shapeId;
			if ( b2AABB_Contains( *shapeFatAABB, shape->aabb ) == false )
			{
				float margin = shape->aabbMargin;

				// Note: far from the origin the margin can be snapped to the nearest ULP.
				// This relevant for DP mode. So we lose the broad-phase hysteresis.
				b2AABB fatAABB;
				fatAABB.lowerBound.x = shape->aabb.lowerBound.x - margin;
				fatAABB.lowerBound.y = shape->aabb.lowerBound.y - margin;
				fatAABB.upperBound.x = shape->aabb.upperBound.x + margin;
				fatAABB.upperBound.y = shape->aabb.upperBound.y + margin;
				*shapeFatAABB = fatAABB;

				if ( isBullet == false )
				{
					b2BroadPhase_MarkProxyMoved( &world->broadPhase, shape->proxyKey, fatAABB );
				}
				else
				{
					fastBodySim->flags |= b2_enlargeBulletBounds;
				}
			}

			shapeId = shape->nextShapeId;
		}
	}

	// Push sensor hits on the the task context for serial processing.
	for ( int i = 0; i < context.sensorCount; ++i )
	{
		// Skip any sensor hits that occurred after a solid hit
		if ( context.sensorFractions[i] < context.fraction )
		{
			b2Array_Push( taskContext->sensorHits, context.sensorHits[i] );
		}
	}

	b2TracyCZoneEnd( ccd );
}

// Implements b2ParallelForCallback
static void b2FinalizeBodiesTask( int startIndex, int endIndex, int workerIndex, void* context )
{
	b2TracyCZoneNC( finalize_transforms, "Finalize", b2_colorMediumSeaGreen, true );

	b2StepContext* stepContext = context;
	b2World* world = stepContext->world;
	b2Body* bodies = world->bodies.data;
	b2BodyState* states = stepContext->states;
	b2BodySim* sims = stepContext->sims;

	B2_ASSERT( endIndex <= world->bodyMoveEvents.count );

	bool enableSleep = world->enableSleep;
	bool enableContinuous = world->enableContinuous;
	float timeStep = stepContext->dt;
	float invTimeStep = stepContext->inv_dt;
	uint16_t worldId = world->worldId;

	// The body move event array should already have the correct size
	b2BodyMoveEvent* moveEvents = world->bodyMoveEvents.data;

	b2TaskContext* taskContext = world->taskContexts.data + workerIndex;
	b2BitSet* enlargedSimBitSet = &taskContext->enlargedSimBitSet;
	b2BitSet* awakeIslandBitSet = &taskContext->awakeIslandBitSet;

	const float speculativeDistance = B2_SPECULATIVE_DISTANCE;

	for ( int simIndex = startIndex; simIndex < endIndex; ++simIndex )
	{
		b2BodyState* state = states + simIndex;
		b2BodySim* sim = sims + simIndex;

		b2Vec2 v = state->linearVelocity;
		float w = state->angularVelocity;

		if ( isfinite( v.x ) == false || isfinite( v.y ) == false || isfinite( w ) == false )
		{
			b2Body* debugBody = bodies + sim->bodyId;
			b2Log( "unstable: %s\n", debugBody->name );
		}

		B2_ASSERT( b2IsValidVec2( v ) );
		B2_ASSERT( b2IsValidFloat( w ) );

		sim->center = b2OffsetPos( sim->center, state->deltaPosition );
		sim->transform.q = b2NormalizeRot( b2MulRot( state->deltaRotation, sim->transform.q ) );

		// Use the velocity of the farthest point on the body to account for rotation.
		float maxVelocity = b2Length( v ) + b2AbsFloat( w ) * sim->maxExtent;

		// Sleep needs to observe position correction as well as true velocity.
		float maxDeltaPosition =
			b2Length( state->deltaPosition ) + b2AbsFloat( state->deltaRotation.s ) * sim->maxExtent;

		// Position correction is not as important for sleep as true velocity.
		float positionSleepFactor = 0.5f;
		float sleepVelocity = b2MaxFloat( maxVelocity, positionSleepFactor * invTimeStep * maxDeltaPosition );

		// reset state deltas
		state->deltaPosition = b2Vec2_zero;
		state->deltaRotation = b2Rot_identity;

		sim->transform.p = b2OffsetPos( sim->center, b2Neg( b2RotateVector( sim->transform.q, sim->localCenter ) ) );

		// cache miss here, however I need the shape list below
		b2Body* body = bodies + sim->bodyId;
		body->bodyMoveIndex = simIndex;
		moveEvents[simIndex].transform = sim->transform;
		moveEvents[simIndex].bodyId = (b2BodyId){ sim->bodyId + 1, worldId, body->generation };
		moveEvents[simIndex].userData = body->userData;
		moveEvents[simIndex].fellAsleep = false;

		// reset applied force and torque
		sim->force = b2Vec2_zero;
		sim->torque = 0.0f;

		// If you hit this then it means you deferred mass computation but never called b2Body_UpdateMassFromShapes
		B2_ASSERT( ( body->flags & b2_dirtyMass ) == 0 );

		// Clear the transient flags (fast, speed capped, had TOI). These flags are conditionally set
		// as part of the code below.
		body->flags &= ~b2_bodyTransientFlags;
		sim->flags &= ~( b2_isFast | b2_bodyTransientFlags );

		// The body state flag knows about speed capping (used for debug draw).
		body->flags |= ( state->flags & b2_isSpeedCapped );
		state->flags &= ~b2_bodyTransientFlags;

		if ( enableSleep == false || ( body->flags & b2_enableSleep ) == 0 || sleepVelocity > body->sleepThreshold )
		{
			// Body is not sleepy
			body->sleepTime = 0.0f;

			float safetyFactor = body->safetyFactor;
			float maxMotion = b2MaxFloat( maxDeltaPosition, maxVelocity * timeStep );
			if ( body->type == b2_dynamicBody && enableContinuous && maxMotion > safetyFactor * sim->minExtent )
			{
				// This flag is used for debug draw and contact recycling.
				sim->flags |= b2_isFast;

				// Store fast bullets for processing later.
				// This is deterministic because the order of TOI sweeps doesn't matter.
				if ( sim->flags & b2_isBullet )
				{
					int bulletIndex = b2AtomicFetchAddInt( &stepContext->bulletBodyCount, 1 );
					stepContext->bulletBodies[bulletIndex] = simIndex;
				}
				else
				{
					b2SolveContinuous( world, simIndex, taskContext, stepContext->dt );
				}
			}
			else
			{
				// Body is safe to advance
				sim->center0 = sim->center;
				sim->rotation0 = sim->transform.q;
			}
		}
		else
		{
			// Body is safe to advance and is falling asleep
			sim->center0 = sim->center;
			sim->rotation0 = sim->transform.q;
			body->sleepTime += timeStep;
		}

		// Any single body in an island can keep it awake
		b2Island* island = b2Array_Get( world->islands, body->islandId );
		if ( body->sleepTime < B2_TIME_TO_SLEEP )
		{
			// keep island awake
			int islandIndex = island->localIndex;
			b2SetBit( awakeIslandBitSet, islandIndex );
		}
		else if ( island->constraintRemoveCount > 0 )
		{
			// Body wants to sleep but its island needs splitting first. Track the sleepiest candidate.
			// Break sleep time ties using the island id to ensure determinism. The cross worker reduction
			// breaks ties the same way.
			if ( body->sleepTime > taskContext->splitSleepTime ||
				 ( body->sleepTime == taskContext->splitSleepTime && body->islandId > taskContext->splitIslandId ) )
			{
				taskContext->splitIslandId = body->islandId;
				taskContext->splitSleepTime = body->sleepTime;
			}
		}

		// Update shapes AABBs
		b2WorldTransform transform = sim->transform;
		bool isFast = ( sim->flags & b2_isFast ) != 0;
		int shapeId = body->headShapeId;
		while ( shapeId != B2_NULL_INDEX )
		{
			b2Shape* shape = b2Array_Get( world->shapes, shapeId );

			if ( isFast )
			{
				// For fast non-bullet bodies the AABB has already been updated in b2SolveContinuous
				// For fast bullet bodies the AABB will be updated at a later stage

				// Add to enlarged shapes regardless of AABB changes.
				// Bit-set to keep the move array sorted
				b2SetBit( enlargedSimBitSet, simIndex );
			}
			else
			{
				// Update bounds for slow bodies, including slow bullets.

				b2AABB aabb = b2ComputeFatShapeAABB( shape, transform, speculativeDistance );
				shape->aabb = aabb;

				b2AABB* shapeFatAABB = world->fatAABBs.data + shapeId;
				if ( b2AABB_Contains( *shapeFatAABB, aabb ) == false )
				{
					float margin = shape->aabbMargin;
					b2AABB fatAABB;
					fatAABB.lowerBound.x = aabb.lowerBound.x - margin;
					fatAABB.lowerBound.y = aabb.lowerBound.y - margin;
					fatAABB.upperBound.x = aabb.upperBound.x + margin;
					fatAABB.upperBound.y = aabb.upperBound.y + margin;
					*shapeFatAABB = fatAABB;

					// Mark the hierarchy as enlarged using atomic operations.
					b2BroadPhase_MarkProxyMoved( &world->broadPhase, shape->proxyKey, fatAABB );

					// Bit-set to keep the move array sorted
					b2SetBit( enlargedSimBitSet, simIndex );
				}
			}

			shapeId = shape->nextShapeId;
		}
	}

	b2TracyCZoneEnd( finalize_transforms );
}

typedef struct b2BlockDim
{
	// number of items per block (except last block)
	int size;

	// total number of blocks
	int count;
} b2BlockDim;

// A block is a range of tasks, a start index and count as a sub-array. Each worker receives at
// most M blocks of work. The workers may receive less blocks if there is not sufficient work.
// Each block of work has a minimum number of elements (block size). This in turn may limit the
// number of blocks. If there are many elements then the block size is increased so there are
// still at most M blocks of work per worker. M is a tunable number that has two goals:
// 1. keep M small to reduce overhead
// 2. keep M large enough for other workers to be able to steal work
// The block size is a power of two to make math efficient.
static inline b2BlockDim b2ComputeBlockCount( int itemCount, int minSize, int maxBlockCount )
{
	b2BlockDim dim = { 0 };
	if ( itemCount == 0 )
	{
		return dim;
	}

	if ( itemCount <= minSize * maxBlockCount )
	{
		dim.size = minSize;
	}
	else
	{
		dim.size = ( itemCount + maxBlockCount - 1 ) / maxBlockCount;
	}

	dim.count = ( itemCount + dim.size - 1 ) / dim.size;

	B2_ASSERT( dim.count >= 1 );
	B2_ASSERT( dim.size * dim.count >= itemCount );

	return dim;
}

// Initialize solver blocks for a contiguous range of items. Computes block size internally
// from the same parameters used by b2ComputeBlockCount. The atomic claim counter is zeroed
// so workers can CAS (0, 1) on the first stage that owns these blocks.
static void b2InitBlocks( b2SyncBlock* blocks, b2BlockDim dim, int itemCount, uint8_t blockType, uint8_t colorIndex )
{
	if ( dim.count == 0 )
	{
		return;
	}

	B2_ASSERT( itemCount >= dim.count );

	// Compute the number of elements per block
	int blockSize = dim.size;

	// Simulation too big
	B2_ASSERT( blockSize <= UINT16_MAX );

	for ( int i = 0; i < dim.count; ++i )
	{
		blocks[i].block.startIndex = i * blockSize;
		blocks[i].block.count = (uint16_t)blockSize;
		blocks[i].block.blockType = blockType;
		blocks[i].block.colorIndex = colorIndex;
		b2AtomicStoreInt( &blocks[i].syncIndex, 0 );
	}

	// The last block may not be full
	blocks[dim.count - 1].block.count = (uint16_t)( itemCount - ( dim.count - 1 ) * blockSize );

	B2_VALIDATE( blocks[dim.count - 1].block.count <= blockSize );
	B2_VALIDATE( ( dim.count - 1 ) * dim.size + blocks[dim.count - 1].block.count == itemCount );
}

static inline b2SolverStage* b2InitStage( b2SolverStage* stage, b2SolverStageType type, b2SyncBlock* blocks,
										  int blockCount, uint8_t colorIndex )
{
	stage->type = type;
	stage->blocks = blocks;
	stage->blockCount = blockCount;
	stage->colorIndex = colorIndex;
	b2AtomicStoreInt( &stage->completionCount, 0 );
	return stage + 1;
}

// Initialize one stage per color for each iteration. Used for warm start, solve, relax, and restitution.
// All iterations of a given color share the same b2SyncBlock array so the per-block syncIndex
// grows monotonically across stages within that color.
static b2SolverStage* b2InitColorStages( b2SolverStage* stage, b2SolverStageType type, int iterations,
										 int activeColorCount, b2SyncBlock** colorBlocks, int* colorBlockCounts,
										 int* activeColorIndices )
{
	for ( int j = 0; j < iterations; ++j )
	{
		for ( int i = 0; i < activeColorCount; ++i )
		{
			stage = b2InitStage( stage, type, colorBlocks[i], colorBlockCounts[i], (uint8_t)activeColorIndices[i] );
		}
	}
	return stage;
}

static void b2ExecuteBlock( b2SolverStage* stage, b2StepContext* context, b2SolverBlock block, int workerIndex )
{
	b2SolverStageType stageType = stage->type;
	b2SolverBlockType blockType = block.blockType;

	switch ( stageType )
	{
		case b2_stagePrepareJoints:
			b2PrepareJointsTask( block, context );
			break;

		case b2_stagePrepareContacts:
			b2PrepareContacts_Wide( block, context );
			break;

		case b2_stageIntegrateVelocities:
			b2IntegrateVelocitiesTask( block, context );
			break;

		case b2_stageWarmStart:
			if ( blockType == b2_graphContactBlock )
			{
				b2WarmStartContacts_Wide( block, context );
			}
			else if ( blockType == b2_graphJointBlock )
			{
				b2WarmStartJointsTask( block, context );
			}
			break;

		case b2_stageSolve:
			if ( blockType == b2_graphContactBlock )
			{
				b2PushContacts_Wide( block, context );
			}
			else if ( blockType == b2_graphJointBlock )
			{
				bool useBias = true;
				b2SolveJointsTask( block, context, useBias, workerIndex );
			}
			break;

		case b2_stageIntegratePositions:
			b2IntegratePositions_Wide( block, context );
			break;

		case b2_stageRelax:
			if ( blockType == b2_graphContactBlock )
			{
				b2SolveContacts_Wide( block, context );
			}
			else if ( blockType == b2_graphJointBlock )
			{
				bool useBias = false;
				b2SolveJointsTask( block, context, useBias, workerIndex );
			}
			break;

		case b2_stageRestitution:
			if ( blockType == b2_graphContactBlock )
			{
				b2ApplyRestitution_Wide( block, context );
			}
			break;

		case b2_stageStoreImpulses:
			b2StoreImpulses_Wide( block, context, workerIndex );
			break;
	}
}

// This staggers the worker start indices so they avoid touching the same solver blocks
static inline int GetWorkerStartIndex( int workerIndex, int blockCount, int workerCount )
{
	if ( blockCount <= workerCount )
	{
		return workerIndex < blockCount ? workerIndex : B2_NULL_INDEX;
	}

	int blocksPerWorker = blockCount / workerCount;
	int remainder = blockCount - blocksPerWorker * workerCount;
	return blocksPerWorker * workerIndex + b2MinInt( remainder, workerIndex );
}

// Execute a stage, which is an array of solver blocks, each controlled with an atomic sync index.
// Each worker claims its home slice forward, then steals backward from its neighbor's tail so
// balanced stages avoid pulling every other worker's dirty b2SyncBlock cache lines.
// The orchestrator still sweeps all remaining blocks to guarantee forward progress if workers stall.
static void b2ExecuteStage( b2SolverStage* stage, b2StepContext* context, int previousSyncIndex, int syncIndex,
							int workerIndex )
{
	int completedCount = 0;
	b2SyncBlock* blocks = stage->blocks;
	int blockCount = stage->blockCount;
	int workerCount = context->workerCount;
	bool isOrchestrator = ( workerIndex == context->orchestratorIndex );

	int startIndex = GetWorkerStartIndex( workerIndex, blockCount, workerCount );
	if ( startIndex == B2_NULL_INDEX )
	{
		if ( isOrchestrator == false )
		{
			return;
		}

		startIndex = 0;
	}

	B2_ASSERT( 0 <= startIndex && startIndex < blockCount );

	int endIndex;
	if ( blockCount <= workerCount )
	{
		endIndex = startIndex + 1;
	}
	else if ( workerIndex + 1 < workerCount )
	{
		endIndex = GetWorkerStartIndex( workerIndex + 1, blockCount, workerCount );
	}
	else
	{
		endIndex = blockCount;
	}

	// Phase 1: claim home range forward. Stop early if a thief already reached our tail.
	for ( int blockIndex = startIndex; blockIndex < endIndex; ++blockIndex )
	{
		// Read before attempting the CAS.
		if ( b2AtomicLoadInt( &blocks[blockIndex].syncIndex ) == previousSyncIndex &&
			 b2AtomicCompareExchangeInt( &blocks[blockIndex].syncIndex, previousSyncIndex, syncIndex ) )
		{
			B2_ASSERT( stage->type != b2_stagePrepareContacts || syncIndex < 2 );
			B2_ASSERT( completedCount < blockCount );

			// Pass the descriptor by value -- the wrapping b2SyncBlock holds the atomic
			// syncIndex but we only copy .block, so the struct copy never aliases the CAS target.
			b2ExecuteBlock( stage, context, blocks[blockIndex].block, workerIndex );
			completedCount += 1;
		}
		else if ( isOrchestrator == false )
		{
			break;
		}
	}

	// Phase 2: steal backward from preceding worker's tail.
	int remaining = blockCount - ( endIndex - startIndex );
	int blockIndex = startIndex;
	for ( int i = 0; i < remaining; ++i )
	{
		blockIndex = blockIndex > 0 ? blockIndex - 1 : blockCount - 1;

		// Read before attempting the CAS.
		if ( b2AtomicLoadInt( &blocks[blockIndex].syncIndex ) == previousSyncIndex &&
			 b2AtomicCompareExchangeInt( &blocks[blockIndex].syncIndex, previousSyncIndex, syncIndex ) )
		{
			B2_ASSERT( stage->type != b2_stagePrepareContacts || syncIndex < 2 );
			B2_ASSERT( completedCount < blockCount );

			// Pass the descriptor by value -- the wrapping b2SyncBlock holds the atomic
			// syncIndex but we only copy .block, so the struct copy never aliases the CAS target.
			b2ExecuteBlock( stage, context, blocks[blockIndex].block, workerIndex );
			completedCount += 1;
		}
		else if ( isOrchestrator == false )
		{
			// Neighbor already claimed its tail block; stop scanning to avoid pulling dirty lines.
			break;
		}
		else if ( b2AtomicLoadInt( &stage->completionCount ) + completedCount == blockCount )
		{
			break;
		}
	}

	if ( completedCount > 0 )
	{
		(void)b2AtomicFetchAddInt( &stage->completionCount, completedCount );
	}
}

// Execute a stage on the orchestrator, whichever solver task claimed that role.
static void b2ExecuteMainStage( b2SolverStage* stage, b2StepContext* context, uint32_t syncBits )
{
	int blockCount = stage->blockCount;
	if ( blockCount == 0 )
	{
		return;
	}

	int workerIndex = context->orchestratorIndex;

	if ( blockCount == 1 )
	{
		b2ExecuteBlock( stage, context, stage->blocks[0].block, workerIndex );
	}
	else
	{
		b2AtomicStoreU32( &context->atomicSyncBits, syncBits );

		int syncIndex = ( syncBits >> 16 ) & 0xFFFF;
		B2_ASSERT( syncIndex > 0 );
		int previousSyncIndex = syncIndex - 1;

		b2ExecuteStage( stage, context, previousSyncIndex, syncIndex, workerIndex );

		// Spin waiting for thieves to finish
		while ( b2AtomicLoadInt( &stage->completionCount ) != blockCount )
		{
			b2Pause();
		}

		b2AtomicStoreInt( &stage->completionCount, 0 );
	}
}

// Parallel solver task
static void b2SolverTask( void* taskContext )
{
	b2WorkerContext* workerContext = taskContext;
	int workerIndex = workerContext->workerIndex;
	b2StepContext* context = workerContext->context;
	int activeColorCount = context->activeColorCount;
	b2SolverStage* stages = context->stages;
	b2Profile* profile = &context->world->profile;

	if ( b2AtomicCompareExchangeInt( &context->orchestratorClaimed, 0, 1 ) )
	{
		context->orchestratorIndex = workerIndex;

		// Main thread synchronizes the workers and does work itself.
		//
		// This single task is able to fully complete all work even if all other workers are
		// blocked, so a fully serial task system still drives the simulation forward.

		// Stages are re-used by loops so that I don't need more stages for large substep counts.
		// The sync indices grow monotonically for the body/graph/constraint groupings because they share solver blocks.
		// The stage index and sync indices are combined in to sync bits for atomic synchronization.
		// The workers need to compute the previous sync index for a given stage so that CAS works correctly. This
		// setup makes this easy to do.

		/*
		Stage sequence
		b2_stagePrepareJoints,
		b2_stagePrepareContacts,
		b2_stageIntegrateVelocities,
		b2_stageWarmStart,
		b2_stageSolve,
		b2_stageIntegratePositions,
		b2_stageRelax,
		b2_stageRestitution,
		b2_stageStoreImpulses
		*/

		uint64_t ticks = b2GetTicks();

		int bodySyncIndex = 1;
		int stageIndex = 0;

		// Prepare joint constraints
		uint32_t jointSyncIndex = 1;
		uint32_t syncBits = ( jointSyncIndex << 16 ) | stageIndex;
		B2_ASSERT( stages[stageIndex].type == b2_stagePrepareJoints );
		b2ExecuteMainStage( stages + stageIndex, context, syncBits );
		stageIndex += 1;
		jointSyncIndex += 1;

		// Prepare contact constraints
		uint32_t contactSyncIndex = 1;
		syncBits = ( contactSyncIndex << 16 ) | stageIndex;
		B2_ASSERT( stages[stageIndex].type == b2_stagePrepareContacts );
		b2ExecuteMainStage( stages + stageIndex, context, syncBits );
		stageIndex += 1;
		contactSyncIndex += 1;

		// Single-threaded overflow work. These constraints don't fit in the graph coloring.
		b2PrepareJoints_Overflow( context );
		b2PrepareContacts_Overflow( context );

		profile->prepareConstraints += b2GetMillisecondsAndReset( &ticks );

		int graphSyncIndex = 1;
		int subStepCount = context->subStepCount;
		for ( int subStepIndex = 0; subStepIndex < subStepCount; ++subStepIndex )
		{
			// stage index restarted each iteration
			// syncBits still increases monotonically because the upper bits increase each iteration
			int iterationStageIndex = stageIndex;

			// Integrate velocities
			syncBits = ( bodySyncIndex << 16 ) | iterationStageIndex;
			B2_ASSERT( stages[iterationStageIndex].type == b2_stageIntegrateVelocities );
			b2ExecuteMainStage( stages + iterationStageIndex, context, syncBits );
			iterationStageIndex += 1;
			bodySyncIndex += 1;

			profile->integrateVelocities += b2GetMillisecondsAndReset( &ticks );

			// Warm start constraints
			b2WarmStartJoints_Overflow( context );
			b2WarmStartContacts_Overflow( context );

			for ( int colorIndex = 0; colorIndex < activeColorCount; ++colorIndex )
			{
				syncBits = ( graphSyncIndex << 16 ) | iterationStageIndex;
				B2_ASSERT( stages[iterationStageIndex].type == b2_stageWarmStart );
				b2ExecuteMainStage( stages + iterationStageIndex, context, syncBits );
				iterationStageIndex += 1;
			}
			graphSyncIndex += 1;

			profile->warmStart += b2GetMillisecondsAndReset( &ticks );

			// Solve constraints
			bool useBias = true;
			for ( int j = 0; j < ITERATIONS; ++j )
			{
				// Overflow constraints have lower priority. Typically these are dynamic-vs-dynamic.
				b2SolveJoints_Overflow( context, useBias );
				b2PushContacts_Overflow( context );

				for ( int colorIndex = 0; colorIndex < activeColorCount; ++colorIndex )
				{
					syncBits = ( graphSyncIndex << 16 ) | iterationStageIndex;
					B2_ASSERT( stages[iterationStageIndex].type == b2_stageSolve );
					b2ExecuteMainStage( stages + iterationStageIndex, context, syncBits );
					iterationStageIndex += 1;
				}
				graphSyncIndex += 1;
			}

			profile->solveImpulses += b2GetMillisecondsAndReset( &ticks );

			// Integrate positions
			B2_ASSERT( stages[iterationStageIndex].type == b2_stageIntegratePositions );
			syncBits = ( bodySyncIndex << 16 ) | iterationStageIndex;
			b2ExecuteMainStage( stages + iterationStageIndex, context, syncBits );
			iterationStageIndex += 1;
			bodySyncIndex += 1;

			profile->integratePositions += b2GetMillisecondsAndReset( &ticks );

			// Relax constraints
			useBias = false;
			for ( int j = 0; j < RELAX_ITERATIONS; ++j )
			{
				b2SolveJoints_Overflow( context, useBias );
				b2SolveContacts_Overflow( context );
				for ( int colorIndex = 0; colorIndex < activeColorCount; ++colorIndex )
				{
					syncBits = ( graphSyncIndex << 16 ) | iterationStageIndex;
					B2_ASSERT( stages[iterationStageIndex].type == b2_stageRelax );
					b2ExecuteMainStage( stages + iterationStageIndex, context, syncBits );
					iterationStageIndex += 1;
				}
				graphSyncIndex += 1;
			}

			profile->relaxImpulses += b2GetMillisecondsAndReset( &ticks );
		}

		// Advance the stage according to the sub-stepping tasks just completed
		// integrate velocities / warm start / solve / integrate positions / relax
		stageIndex += 1 + activeColorCount + ITERATIONS * activeColorCount + 1 + RELAX_ITERATIONS * activeColorCount;

		int restitutionIterations = context->world->restitutionIterations;
		if ( restitutionIterations > 0 && b2AtomicLoadInt( &context->anyRestitution ) != 0 )
		{
			for ( int j = 0; j < restitutionIterations; ++j )
			{
				b2ApplyRestitution_Overflow( context );

				int iterationStageIndex = stageIndex;
				for ( int colorIndex = 0; colorIndex < activeColorCount; ++colorIndex )
				{
					syncBits = ( graphSyncIndex << 16 ) | iterationStageIndex;
					B2_ASSERT( stages[iterationStageIndex].type == b2_stageRestitution );
					b2ExecuteMainStage( stages + iterationStageIndex, context, syncBits );
					iterationStageIndex += 1;
				}
				graphSyncIndex += 1;
			}

			profile->restitution += b2GetMillisecondsAndReset( &ticks );
		}

		stageIndex += activeColorCount;

		// Store impulses
		b2StoreImpulses_Overflow( context );

		syncBits = ( contactSyncIndex << 16 ) | stageIndex;
		B2_ASSERT( stages[stageIndex].type == b2_stageStoreImpulses );
		b2ExecuteMainStage( stages + stageIndex, context, syncBits );

		profile->storeImpulses += b2GetMillisecondsAndReset( &ticks );

		// Signal workers to finish
		b2AtomicStoreU32( &context->atomicSyncBits, UINT_MAX );

		B2_ASSERT( stageIndex + 1 == context->stageCount );
		return;
	}

	// Worker spins and waits for work
	uint32_t lastSyncBits = 0;
	// uint64_t maxSpinTime = 10;
	while ( true )
	{
		// Spin until main thread bumps changes the sync bits. This can waste significant time overall, but it is
		// necessary for parallel simulation with graph coloring. todo improve this spinner
		uint32_t syncBits;
		int spinCount = 0;
		while ( ( syncBits = b2AtomicLoadU32( &context->atomicSyncBits ) ) == lastSyncBits )
		{
			if ( spinCount > 64 )
			{
				b2Yield();
				spinCount = 0;
			}
			else
			{
				// Using the cycle counter helps to account for variation in mm_pause timing across different
				// CPUs. However, this is X64 only.
				// uint64_t prev = __rdtsc();
				// do
				//{
				//	_mm_pause();
				//}
				// while ((__rdtsc() - prev) < maxSpinTime);
				// maxSpinTime += 10;

				b2Pause();
				b2Pause();
				spinCount += 1;
			}
		}

		if ( syncBits == UINT_MAX )
		{
			// sentinel hit
			break;
		}

		int stageIndex = syncBits & 0xFFFF;
		B2_ASSERT( stageIndex < context->stageCount );

		int syncIndex = ( syncBits >> 16 ) & 0xFFFF;
		B2_ASSERT( syncIndex > 0 );

		int previousSyncIndex = syncIndex - 1;

		b2SolverStage* stage = stages + stageIndex;
		b2ExecuteStage( stage, context, previousSyncIndex, syncIndex, workerIndex );

		lastSyncBits = syncBits;
	}
}

static void b2BulletBodyTask( int startIndex, int endIndex, int workerIndex, void* context )
{
	b2TracyCZoneNC( bullet_body_task, "Bullet", b2_colorLightSkyBlue, true );

	b2StepContext* stepContext = context;
	b2TaskContext* taskContext = stepContext->world->taskContexts.data + workerIndex;

	B2_ASSERT( startIndex <= endIndex );

	for ( int i = startIndex; i < endIndex; ++i )
	{
		int simIndex = stepContext->bulletBodies[i];
		b2SolveContinuous( stepContext->world, simIndex, taskContext, stepContext->dt );
	}

	b2TracyCZoneEnd( bullet_body_task );
}

// Solve with graph coloring
bool b2BeginSolve( b2World* world, b2StepContext* stepContext )
{
	int simdShift = world->simdWidth == 8 ? 3 : 2;

	// Only count steps that advance the simulation
	world->stepIndex += 1;

	// Are there any awake bodies? This scenario should not be important for profiling.
	b2SolverSet* awakeSet = b2Array_Get( world->solverSets, b2_awakeSet );
	int awakeBodyCount = awakeSet->bodySims.count;
	if ( awakeBodyCount == 0 )
	{
		return false;
	}

	stepContext->awakeBodyCount = awakeBodyCount;

	// Solve constraints using graph coloring
	{
		b2TracyCZoneNC( solver_setup, "Solver Setup", b2_colorDarkOrange, true );
		uint64_t setupTicks = b2GetTicks();

		// Prepare buffers for bullets
		b2AtomicStoreInt( &stepContext->bulletBodyCount, 0 );
		stepContext->bulletBodies = b2StackAlloc( &world->stack, awakeBodyCount * sizeof( int ), "bullet bodies" );

		b2ConstraintGraph* graph = &world->constraintGraph;
		b2GraphColor* colors = graph->colors;

		// Reserve a read-only identity body state on a separate 64-byte cache line past the awake states
		// so wide gathers can index directly without per-lane null branches.
		int identityStateIndex = awakeBodyCount + 2;
		b2Array_Reserve( awakeSet->bodyStates, identityStateIndex + 1 );
		awakeSet->bodyStates.data[identityStateIndex] = b2_identityBodyState;

		stepContext->sims = awakeSet->bodySims.data;
		stepContext->states = awakeSet->bodyStates.data;
		stepContext->identityStateIndex = identityStateIndex;

		// count contacts, joints, and colors
		int activeColorCount = 0;
		for ( int i = 0; i < B2_GRAPH_COLOR_COUNT - 1; ++i )
		{
			int perColorContactCount = colors[i].contactSims.count;
			int perColorJointCount = colors[i].jointSims.count;
			int occupancyCount = perColorContactCount + perColorJointCount;
			activeColorCount += occupancyCount > 0 ? 1 : 0;
		}

		// prepare for move events
		b2Array_Resize( world->bodyMoveEvents, awakeBodyCount );

		int workerCount = world->workerCount;

		// Target 4 blocks per worker to allow work stealing
		const int maxBlockCount = 4 * workerCount;

		// Body blocks are for parallel iteration over bodies directly (integration, update transforms)
		int minBodiesPerBlock = 32;
		b2BlockDim bodyDim = b2ComputeBlockCount( awakeBodyCount, minBodiesPerBlock, maxBlockCount );

		const int minContactsPerBlock = 4;
		const int minJointsPerBlock = 4;

		// Configure blocks for tasks parallel-for each active graph color
		// The blocks are a mix of wide contact blocks and joint blocks
		int activeColorIndices[B2_GRAPH_COLOR_COUNT];
		int colorContactCounts[B2_GRAPH_COLOR_COUNT];
		int colorJointCounts[B2_GRAPH_COLOR_COUNT];
		b2BlockDim graphContactDims[B2_GRAPH_COLOR_COUNT];
		b2BlockDim graphJointDims[B2_GRAPH_COLOR_COUNT];
		int graphBlockCount = 0;

		// c is the active color index
		int wideContactCount = 0;
		int jointCount = 0;
		int c = 0;
		for ( int i = 0; i < B2_GRAPH_COLOR_COUNT - 1; ++i )
		{
			int colorContactCount = colors[i].contactSims.count;
			int colorJointCount = colors[i].jointSims.count;

			if ( colorContactCount + colorJointCount == 0 )
			{
				continue;
			}

			activeColorIndices[c] = i;

			// Ceiling for wide constraint count
			int colorContactCountW = colorContactCount > 0 ? ( ( colorContactCount - 1 ) >> simdShift ) + 1 : 0;
			wideContactCount += colorContactCountW;
			colorContactCounts[c] = colorContactCountW;

			colorJointCounts[c] = colorJointCount;
			jointCount += colorJointCount;

			// Graph solver block dimensions
			graphContactDims[c] = b2ComputeBlockCount( colorContactCountW, minContactsPerBlock, maxBlockCount );
			graphJointDims[c] = b2ComputeBlockCount( colorJointCount, minJointsPerBlock, maxBlockCount );
			graphBlockCount += graphContactDims[c].count + graphJointDims[c].count;

			c += 1;
		}
		activeColorCount = c;

		// Prepare and store run as a single stage per step whose chunks match the per-color
		// worker slices of graphColorBlocks so wide constraints stay resident in each worker's L2.
		int contactChunkCount = wideContactCount == 0 ? 0 : ( wideContactCount <= minContactsPerBlock ? 1 : maxBlockCount );
		b2BlockDim contactPrepareDim = { .size = 1, .count = contactChunkCount };
		b2BlockDim jointPrepareDim = b2ComputeBlockCount( jointCount, minJointsPerBlock, maxBlockCount );

		int wideContactConstraintByteCount = b2GetWideContactConstraintByteCount( world->simdWidth );
		void* wideContactConstraints =
			b2StackAlloc( &world->stack, wideContactCount * wideContactConstraintByteCount, "contact constraint" );

		int wideRestitutionByteCount = b2GetWideRestitutionConstraintByteCount( world->simdWidth );
		void* wideRestitutionConstraints =
			b2StackAlloc( &world->stack, wideContactCount * wideRestitutionByteCount, "restitution constraint" );

		b2GraphColor* overflow = colors + B2_OVERFLOW_INDEX;
		int overflowCount = overflow->contactSims.count;
		b2ContactConstraint* overflowContacts =
			b2StackAlloc( &world->stack, overflowCount * sizeof( b2ContactConstraint ), "overflow contact constraint" );
		overflow->overflowConstraints = overflowContacts;

		// Build the span table for the flat prepare/store parallel-for while I slice the
		// wide constraint buffer across colors. One entry per active color plus a sentinel
		// at wideContactCount.
		b2ContactPrepareSpan* contactPrepareSpans = stepContext->contactPrepareSpans;
		b2JointPrepareSpan* jointPrepareSpans = stepContext->jointPrepareSpans;

		// Distribute transient constraints to each graph color and prepare spans
		{
			int wideBase = 0;
			int jointBase = 0;
			for ( int i = 0; i < activeColorCount; ++i )
			{
				int j = activeColorIndices[i];
				b2GraphColor* color = colors + j;

				int colorContactCount = color->contactSims.count;
				contactPrepareSpans[i].start = wideBase;
				contactPrepareSpans[i].count = colorContactCount;
				contactPrepareSpans[i].blockSize = graphContactDims[i].size;
				contactPrepareSpans[i].blockCount = graphContactDims[i].count;
				contactPrepareSpans[i].contacts = color->contactSims.data;

				if ( colorContactCount == 0 )
				{
					color->wideConstraints = NULL;
					color->wideRestitution = NULL;
					color->wideConstraintCount = 0;
					contactPrepareSpans[i].wideCount = 0;
					contactPrepareSpans[i].wideConstraints = NULL;
					contactPrepareSpans[i].wideRestitution = NULL;
				}
				else
				{
					color->wideConstraints =
						(uint8_t*)wideContactConstraints + wideBase * wideContactConstraintByteCount;
					color->wideRestitution =
						(uint8_t*)wideRestitutionConstraints + wideBase * wideRestitutionByteCount;

					int colorContactCountW = ( ( colorContactCount - 1 ) >> simdShift ) + 1;
					color->wideConstraintCount = colorContactCountW;
					contactPrepareSpans[i].wideCount = colorContactCountW;
					contactPrepareSpans[i].wideConstraints = color->wideConstraints;
					contactPrepareSpans[i].wideRestitution = color->wideRestitution;

					// Zero remainder lanes in the tail wide slot so prepare workers don't need to
					// initialize them.
					if ( ( colorContactCount & ( world->simdWidth - 1 ) ) != 0 )
					{
						memset( (uint8_t*)color->wideConstraints +
									( colorContactCountW - 1 ) * wideContactConstraintByteCount,
								0, wideContactConstraintByteCount );
						memset( (uint8_t*)color->wideRestitution +
									( colorContactCountW - 1 ) * wideRestitutionByteCount,
								0, wideRestitutionByteCount );
					}

					wideBase += colorContactCountW;
				}

				jointPrepareSpans[i].start = jointBase;
				jointPrepareSpans[i].count = color->jointSims.count;
				jointPrepareSpans[i].joints = color->jointSims.data;
				jointBase += color->jointSims.count;
			}

			// Sentinel
			contactPrepareSpans[activeColorCount].start = wideContactCount;
			contactPrepareSpans[activeColorCount].count = 0;
			contactPrepareSpans[activeColorCount].wideCount = 0;
			contactPrepareSpans[activeColorCount].blockSize = 0;
			contactPrepareSpans[activeColorCount].blockCount = 0;
			contactPrepareSpans[activeColorCount].contacts = NULL;
			contactPrepareSpans[activeColorCount].wideConstraints = NULL;
			contactPrepareSpans[activeColorCount].wideRestitution = NULL;
			B2_ASSERT( wideBase == wideContactCount );

			jointPrepareSpans[activeColorCount].start = jointCount;
			jointPrepareSpans[activeColorCount].count = 0;
			jointPrepareSpans[activeColorCount].joints = NULL;
			B2_ASSERT( jointBase == jointCount );
		}

		int stageCount = 0;

		// b2_stagePrepareJoints
		stageCount += 1;
		// b2_stagePrepareContacts
		stageCount += 1;
		// b2_stageIntegrateVelocities
		stageCount += 1;
		// b2_stageWarmStart
		stageCount += activeColorCount;
		// b2_stageSolve
		stageCount += ITERATIONS * activeColorCount;
		// b2_stageIntegratePositions
		stageCount += 1;
		// b2_stageRelax
		stageCount += RELAX_ITERATIONS * activeColorCount;
		// b2_stageRestitution
		stageCount += activeColorCount;
		// b2_stageStoreImpulses
		stageCount += 1;

		b2SolverStage* stages = b2StackAlloc( &world->stack, stageCount * sizeof( b2SolverStage ), "stages" );
		b2SyncBlock* bodyBlocks = b2StackAlloc( &world->stack, bodyDim.count * sizeof( b2SyncBlock ), "body blocks" );
		b2SyncBlock* contactBlocks =
			b2StackAlloc( &world->stack, contactPrepareDim.count * sizeof( b2SyncBlock ), "contact blocks" );
		b2SyncBlock* jointBlocks =
			b2StackAlloc( &world->stack, jointPrepareDim.count * sizeof( b2SyncBlock ), "joint blocks" );
		b2SyncBlock* graphBlocks =
			b2StackAlloc( &world->stack, graphBlockCount * sizeof( b2SyncBlock ), "graph blocks" );

		// Prepare body blocks
		b2InitBlocks( bodyBlocks, bodyDim, awakeBodyCount, b2_bodyBlock, UINT8_MAX );

		// Prepare blocks as worker-aligned chunks across all active colors.
		b2InitBlocks( contactBlocks, contactPrepareDim, contactChunkCount, b2_contactBlock, UINT8_MAX );
		b2InitBlocks( jointBlocks, jointPrepareDim, jointCount, b2_jointBlock, UINT8_MAX );

		// Prepare graph work blocks. Each color gets joint blocks followed by contact blocks.
		b2SyncBlock* graphColorBlocks[B2_GRAPH_COLOR_COUNT] = { 0 };
		b2SyncBlock* baseGraphBlock = graphBlocks;
		int graphBlockCounts[B2_GRAPH_COLOR_COUNT] = { 0 };
		for ( int i = 0; i < activeColorCount; ++i )
		{
			graphColorBlocks[i] = baseGraphBlock;

			uint8_t colorIndex = (uint8_t)activeColorIndices[i];
			b2InitBlocks( baseGraphBlock, graphJointDims[i], colorJointCounts[i], b2_graphJointBlock, colorIndex );
			baseGraphBlock += graphJointDims[i].count;

			b2InitBlocks( baseGraphBlock, graphContactDims[i], colorContactCounts[i], b2_graphContactBlock,
						  colorIndex );
			baseGraphBlock += graphContactDims[i].count;

			graphBlockCounts[i] = graphJointDims[i].count + graphContactDims[i].count;
		}

		B2_ASSERT( (ptrdiff_t)( baseGraphBlock - graphBlocks ) == graphBlockCount );

		b2SolverStage* stage = stages;
		stage = b2InitStage( stage, b2_stagePrepareJoints, jointBlocks, jointPrepareDim.count, UINT8_MAX );
		stage = b2InitStage( stage, b2_stagePrepareContacts, contactBlocks, contactPrepareDim.count, UINT8_MAX );
		stage = b2InitStage( stage, b2_stageIntegrateVelocities, bodyBlocks, bodyDim.count, UINT8_MAX );
		stage = b2InitColorStages( stage, b2_stageWarmStart, 1, activeColorCount, graphColorBlocks, graphBlockCounts,
								   activeColorIndices );
		stage = b2InitColorStages( stage, b2_stageSolve, ITERATIONS, activeColorCount, graphColorBlocks,
								   graphBlockCounts, activeColorIndices );
		stage = b2InitStage( stage, b2_stageIntegratePositions, bodyBlocks, bodyDim.count, UINT8_MAX );
		stage = b2InitColorStages( stage, b2_stageRelax, RELAX_ITERATIONS, activeColorCount, graphColorBlocks,
								   graphBlockCounts, activeColorIndices );
		stage = b2InitColorStages( stage, b2_stageRestitution, 1, activeColorCount, graphColorBlocks, graphBlockCounts,
								   activeColorIndices );
		stage = b2InitStage( stage, b2_stageStoreImpulses, contactBlocks, contactPrepareDim.count, UINT8_MAX );

		B2_ASSERT( (int)( stage - stages ) == stageCount );

		B2_ASSERT( workerCount <= B2_MAX_WORKERS );

		stepContext->graph = graph;
		stepContext->activeColorCount = activeColorCount;
		stepContext->workerCount = workerCount;
		stepContext->stageCount = stageCount;
		stepContext->stages = stages;
		stepContext->wideContactConstraints = wideContactConstraints;
		stepContext->wideRestitutionConstraints = wideRestitutionConstraints;
		stepContext->wideContactCount = wideContactCount;
		stepContext->contactChunkCount = contactChunkCount;
		stepContext->bodyBlocks = bodyBlocks;
		stepContext->contactBlocks = contactBlocks;
		stepContext->jointBlocks = jointBlocks;
		stepContext->graphBlocks = graphBlocks;
		stepContext->overflowContacts = overflowContacts;
		stepContext->orchestratorIndex = B2_NULL_INDEX;
		b2AtomicStoreU32( &stepContext->atomicSyncBits, 0 );
		b2AtomicStoreInt( &stepContext->orchestratorClaimed, 0 );
		b2AtomicStoreInt( &stepContext->anyHitEvents, 0 );
		b2AtomicStoreInt( &stepContext->anyRollingResistance, 0 );
		b2AtomicStoreInt( &stepContext->anyTangentSpeed, 0 );

		int jointIdCapacity = b2GetIdCapacity( &world->jointIdPool );
		int contactIdCapacity = b2GetIdCapacity( &world->contactIdPool );
		for ( int i = 0; i < workerCount; ++i )
		{
			b2TaskContext* taskContext = b2Array_Get( world->taskContexts, i );
			b2SetBitCountAndClear( &taskContext->jointStateBitSet, jointIdCapacity );
			b2SetBitCountAndClear( &taskContext->hitEventBitSet, contactIdCapacity );
			taskContext->hasHitEvents = false;
		}

		// Split an awake island. This modifies:
		// - stack allocator
		// - world island array and solver set
		// - island indices on bodies, contacts, and joints
		// I'm squeezing this task in here because it may be expensive and this is a safe place to put it.
		// Note: cannot split islands in parallel with FinalizeBodies
		if ( world->splitIslandId != B2_NULL_INDEX )
		{
			b2AddTask( stepContext, b2_taskIslandSplit, &b2SplitIslandTask, world );
		}

		for ( int i = 0; i < workerCount; ++i )
		{
			b2WorkerContext* workerContext = stepContext->workerContexts + i;
			workerContext->context = stepContext;
			workerContext->workerIndex = i;
			b2AddTask( stepContext, b2_taskSolver, &b2SolverTask, workerContext );
		}

		world->profile.solverSetup = b2GetMillisecondsAndReset( &setupTicks );
		b2TracyCZoneEnd( solver_setup );

		stepContext->constraintTicks = b2GetTicks();
	}

	return true;
}

void b2BeginFinalize( b2World* world, b2StepContext* stepContext )
{
	world->splitIslandId = B2_NULL_INDEX;
	world->profile.constraints = b2GetMilliseconds( stepContext->constraintTicks );

	stepContext->transformTicks = b2GetTicks();

	b2SolverSet* awakeSet = b2Array_Get( world->solverSets, b2_awakeSet );
	int awakeBodyCount = stepContext->awakeBodyCount;
	B2_ASSERT( awakeBodyCount == awakeSet->bodySims.count );

	// Prepare contact, enlarged body, and island bit sets used in body finalization.
	int awakeIslandCount = awakeSet->islandSims.count;
	for ( int i = 0; i < world->workerCount; ++i )
	{
		b2TaskContext* taskContext = world->taskContexts.data + i;
		taskContext->sensorHits.count = 0;
		b2SetBitCountAndClear( &taskContext->enlargedSimBitSet, awakeBodyCount );
		b2SetBitCountAndClear( &taskContext->awakeIslandBitSet, awakeIslandCount );
		taskContext->splitIslandId = B2_NULL_INDEX;
		taskContext->splitSleepTime = 0.0f;
	}

	b2ValidateNoEnlarged( &world->broadPhase );

	// Finalize bodies. Must happen after the constraint solver and after island splitting.
	b2StageParallelFor( world, b2_taskFinalize, &b2FinalizeBodiesTask, awakeBodyCount, 64, stepContext );
}

void b2BeginBullets( b2World* world, b2StepContext* stepContext )
{
	b2StackFree( &world->stack, stepContext->graphBlocks );
	b2StackFree( &world->stack, stepContext->jointBlocks );
	b2StackFree( &world->stack, stepContext->contactBlocks );
	b2StackFree( &world->stack, stepContext->bodyBlocks );
	b2StackFree( &world->stack, stepContext->stages );
	b2StackFree( &world->stack, stepContext->overflowContacts );
	b2StackFree( &world->stack, stepContext->wideRestitutionConstraints );
	b2StackFree( &world->stack, stepContext->wideContactConstraints );
	stepContext->graphBlocks = NULL;
	stepContext->jointBlocks = NULL;
	stepContext->contactBlocks = NULL;
	stepContext->bodyBlocks = NULL;
	stepContext->stages = NULL;
	stepContext->overflowContacts = NULL;
	stepContext->wideRestitutionConstraints = NULL;
	stepContext->wideContactConstraints = NULL;

	world->profile.transforms = b2GetMilliseconds( stepContext->transformTicks );

	// Report joint events
	{
		b2TracyCZoneNC( joint_events, "Joint Events", b2_colorPeru, true );
		uint64_t jointEventTicks = b2GetTicks();

		// Gather bits for all joints that have force/torque events
		b2BitSet* jointStateBitSet = &world->taskContexts.data[0].jointStateBitSet;
		for ( int i = 1; i < world->workerCount; ++i )
		{
			b2InPlaceUnion( jointStateBitSet, &world->taskContexts.data[i].jointStateBitSet );
		}

		{
			uint32_t wordCount = jointStateBitSet->blockCount;
			uint64_t* bits = jointStateBitSet->bits;

			b2Joint* jointArray = world->joints.data;
			uint16_t worldIndex0 = world->worldId;

			for ( uint32_t k = 0; k < wordCount; ++k )
			{
				uint64_t word = bits[k];
				while ( word != 0 )
				{
					uint32_t ctz = b2CTZ64( word );
					int jointId = (int)( 64 * k + ctz );

					B2_ASSERT( jointId < world->joints.capacity );

					b2Joint* joint = jointArray + jointId;

					B2_ASSERT( joint->setIndex == b2_awakeSet );

					b2JointEvent event = {
						.jointId =
							{
								.index1 = jointId + 1,
								.world0 = worldIndex0,
								.generation = joint->generation,
							},
						.userData = joint->userData,
					};

					b2Array_Push( world->jointEvents, event );

					// Clear the smallest set bit
					word = word & ( word - 1 );
				}
			}
		}

		world->profile.jointEvents = b2GetMilliseconds( jointEventTicks );
		b2TracyCZoneEnd( joint_events );
	}

	// Report hit events
	{
		b2TracyCZoneNC( hit_events, "Hit Events", b2_colorRosyBrown, true );
		uint64_t hitTicks = b2GetTicks();

		B2_ASSERT( world->contactHitEvents.count == 0 );

		// Fast path: skip if no worker flagged any hit-event candidates during impulse storing.
		bool anyHitEvents = false;
		for ( int i = 0; i < world->workerCount; ++i )
		{
			if ( world->taskContexts.data[i].hasHitEvents )
			{
				anyHitEvents = true;
				break;
			}
		}

		if ( anyHitEvents )
		{
			// Union per-worker bits into worker 0's bit set.
			b2BitSet* hitEventBitSet = &world->taskContexts.data[0].hitEventBitSet;
			for ( int i = 1; i < world->workerCount; ++i )
			{
				if ( world->taskContexts.data[i].hasHitEvents )
				{
					b2InPlaceUnion( hitEventBitSet, &world->taskContexts.data[i].hitEventBitSet );
				}
			}

			float threshold = world->hitEventThreshold;
			b2GraphColor* colors = world->constraintGraph.colors;
			b2Contact* contactArray = world->contacts.data;
			b2Shape* shapeArray = world->shapes.data;
			uint16_t worldId = world->worldId;

			uint32_t wordCount = hitEventBitSet->blockCount;
			uint64_t* bits = hitEventBitSet->bits;
			for ( uint32_t k = 0; k < wordCount; ++k )
			{
				uint64_t word = bits[k];
				while ( word != 0 )
				{
					uint32_t ctz = b2CTZ64( word );
					int contactId = (int)( 64 * k + ctz );

					b2Contact* contact = contactArray + contactId;
					B2_ASSERT( contact->setIndex == b2_awakeSet && contact->colorIndex != B2_NULL_INDEX );

					b2GraphColor* color = colors + contact->colorIndex;
					b2ContactSim* contactSim = color->contactSims.data + contact->localIndex;

					b2ContactHitEvent event = { 0 };
					event.approachSpeed = threshold;

					b2ManifoldPoint* bestPoint = NULL;
					int pointCount = contactSim->manifold.pointCount;
					for ( int p = 0; p < pointCount; ++p )
					{
						b2ManifoldPoint* mp = contactSim->manifold.points + p;
						float approachSpeed = -mp->normalVelocity;

						// Need to check total impulse because the point may be speculative and not colliding
						if ( approachSpeed > event.approachSpeed && mp->totalNormalImpulse > 0.0f )
						{
							event.approachSpeed = approachSpeed;
							bestPoint = mp;
						}
					}

					B2_VALIDATE( bestPoint != NULL );

					if ( bestPoint != NULL )
					{
						event.normal = contactSim->manifold.normal;

						b2Shape* shapeA = shapeArray + contactSim->shapeIdA;
						b2Shape* shapeB = shapeArray + contactSim->shapeIdB;

						// World contact point reconstructed from a body center of mass and the matching
						// anchor. The anchors were built with the manifold, so a body that has moved since
						// drags the point with it. A static body has not moved, prefer one so the common
						// case of a fast body striking the world stays exact.
						b2Body* bodyA = b2Array_Get( world->bodies, shapeA->bodyId );
						b2Body* bodyB = b2Array_Get( world->bodies, shapeB->bodyId );
						if ( bodyA->type != b2_staticBody && bodyB->type == b2_staticBody )
						{
							b2BodySim* bodySimB = b2GetBodySim( world, bodyB );
							event.point = b2OffsetPos( bodySimB->center, bestPoint->anchorB );
						}
						else
						{
							b2BodySim* bodySimA = b2GetBodySim( world, bodyA );
							event.point = b2OffsetPos( bodySimA->center, bestPoint->anchorA );
						}

						event.shapeIdA = (b2ShapeId){ shapeA->id + 1, worldId, shapeA->generation };
						event.shapeIdB = (b2ShapeId){ shapeB->id + 1, worldId, shapeB->generation };

						event.contactId = (b2ContactId){
							.index1 = contact->contactId + 1,
							.world0 = worldId,
							.padding = 0,
							.generation = contact->generation,
						};

						b2Array_Push( world->contactHitEvents, event );
					}

					// Clear the smallest set bit
					word = word & ( word - 1 );
				}
			}
		}

		world->profile.hitEvents = b2GetMilliseconds( hitTicks );
		b2TracyCZoneEnd( hit_events );
	}

	{
		b2TracyCZoneNC( refit_bvh, "Refit BVH", b2_colorFireBrick, true );
		uint64_t refitTicks = b2GetTicks();

		b2BroadPhase* bp = &world->broadPhase;
		b2DynamicTree_Refit( bp->trees + b2_kinematicBody );
		b2DynamicTree_Refit( bp->trees + b2_dynamicBody );

		b2ValidateBroadphase( &world->broadPhase );

		world->profile.refit = b2GetMilliseconds( refitTicks );
		b2TracyCZoneEnd( refit_bvh );
	}

	// Bullets are processed after the broad-phase refit so they can query the
	// final non-bullet world.
	int bulletBodyCount = b2AtomicLoadInt( &stepContext->bulletBodyCount );
	if ( bulletBodyCount > 0 )
	{
		stepContext->bulletTicks = b2GetTicks();

		// Fast bullet bodies
		// Note: a bullet body may be moving slow
		int minRange = 8;
		b2StageParallelFor( world, b2_taskContinuous, &b2BulletBodyTask, bulletBodyCount, minRange, stepContext );
	}
}

void b2EndBullets( b2World* world, b2StepContext* stepContext )
{
	b2SolverSet* awakeSet = b2Array_Get( world->solverSets, b2_awakeSet );

	int bulletBodyCount = b2AtomicLoadInt( &stepContext->bulletBodyCount );
	if ( bulletBodyCount > 0 )
	{
		b2TracyCZoneNC( bullets, "Bullet Proxies", b2_colorLightYellow, true );

		b2BroadPhase* broadPhase = &world->broadPhase;
		b2DynamicTree* dynamicTree = broadPhase->trees + b2_dynamicBody;

		// Fast array access is important here
		b2Body* bodyArray = world->bodies.data;
		b2BodySim* bodySimArray = awakeSet->bodySims.data;
		b2Shape* shapeArray = world->shapes.data;
		int* bulletBodySimIndices = stepContext->bulletBodies;

		// Serially enlarge broad-phase proxies for bullet shapes.
		// This loop has non-deterministic order but it shouldn't affect the result.
		for ( int i = 0; i < bulletBodyCount; ++i )
		{
			b2BodySim* bulletBodySim = bodySimArray + bulletBodySimIndices[i];

			// It is worth tracking this flag because bullets may be moving slowly.
			if ( ( bulletBodySim->flags & b2_enlargeBulletBounds ) == 0 )
			{
				continue;
			}

			// Clear flag
			bulletBodySim->flags &= ~b2_enlargeBulletBounds;

			int bodyId = bulletBodySim->bodyId;
			B2_ASSERT( 0 <= bodyId && bodyId < world->bodies.count );
			b2Body* bulletBody = bodyArray + bodyId;

			int shapeId = bulletBody->headShapeId;
			while ( shapeId != B2_NULL_INDEX )
			{
				b2Shape* shape = shapeArray + shapeId;
				int proxyKey = shape->proxyKey;
				int proxyId = B2_PROXY_ID( proxyKey );
				B2_VALIDATE( B2_PROXY_TYPE( proxyKey ) == b2_dynamicBody );

				b2AABB treeAABB = b2DynamicTree_GetProxyBounds( dynamicTree, proxyId );
				b2AABB shapeFatAABB = world->fatAABBs.data[shapeId];

				// Double check containment because a bullet can have multiple
				// shapes and maybe just one needs an update.
				if ( b2AABB_Contains( treeAABB, shapeFatAABB ) == false )
				{
					b2DynamicTree_EnlargeProxy( dynamicTree, proxyId, shapeFatAABB );
				}

				shapeId = shape->nextShapeId;
			}
		}

		world->profile.bullets = b2GetMilliseconds( stepContext->bulletTicks );
		b2TracyCZoneEnd( bullets );
	}

	// Need to free this even if no bullets got processed.
	b2StackFree( &world->stack, stepContext->bulletBodies );
	stepContext->bulletBodies = NULL;
	b2AtomicStoreInt( &stepContext->bulletBodyCount, 0 );

	// Report sensor hits. This may include bullets sensor hits.
	{
		b2TracyCZoneNC( sensor_hits, "Sensor Hits", b2_colorPowderBlue, true );
		uint64_t sensorHitTicks = b2GetTicks();

		int workerCount = world->workerCount;
		B2_ASSERT( workerCount == world->taskContexts.count );

		for ( int i = 0; i < workerCount; ++i )
		{
			b2TaskContext* taskContext = world->taskContexts.data + i;
			int hitCount = taskContext->sensorHits.count;
			b2SensorHit* hits = taskContext->sensorHits.data;

			for ( int j = 0; j < hitCount; ++j )
			{
				b2SensorHit hit = hits[j];
				b2Shape* sensorShape = b2Array_Get( world->shapes, hit.sensorId );
				b2Shape* visitor = b2Array_Get( world->shapes, hit.visitorId );

				b2Sensor* sensor = b2Array_Get( world->sensors, sensorShape->sensorIndex );
				b2Visitor shapeRef = {
					.shapeId = hit.visitorId,
					.generation = visitor->generation,
				};
				b2Array_Push( sensor->hits, shapeRef );
			}
		}

		world->profile.sensorHits = b2GetMilliseconds( sensorHitTicks );
		b2TracyCZoneEnd( sensor_hits );
	}

	// Island sleeping
	// This must be done last because putting islands to sleep invalidates the enlarged body bits.
	// todo_erin figure out how to do this in parallel with tree refit
	if ( world->enableSleep == true )
	{
		b2TracyCZoneNC( sleep_islands, "Island Sleep", b2_colorLightSlateGray, true );
		uint64_t sleepTicks = b2GetTicks();

		// Collect split island candidate for the next time step. No need to split if sleeping is disabled.
		B2_ASSERT( world->splitIslandId == B2_NULL_INDEX );
		float splitSleepTimer = 0.0f;
		for ( int i = 0; i < world->workerCount; ++i )
		{
			b2TaskContext* taskContext = world->taskContexts.data + i;
			if ( taskContext->splitIslandId != B2_NULL_INDEX && taskContext->splitSleepTime >= splitSleepTimer )
			{
				B2_ASSERT( taskContext->splitSleepTime > 0.0f );

				// Tie breaking for determinism. Largest island id wins. Needed due to work stealing.
				if ( taskContext->splitSleepTime == splitSleepTimer &&
					 taskContext->splitIslandId < world->splitIslandId )
				{
					continue;
				}

				world->splitIslandId = taskContext->splitIslandId;
				splitSleepTimer = taskContext->splitSleepTime;
			}
		}

		b2BitSet* awakeIslandBitSet = &world->taskContexts.data[0].awakeIslandBitSet;
		for ( int i = 1; i < world->workerCount; ++i )
		{
			b2InPlaceUnion( awakeIslandBitSet, &world->taskContexts.data[i].awakeIslandBitSet );
		}

		// Need to process in reverse because this moves islands to sleeping solver sets.
		b2IslandSim* islands = awakeSet->islandSims.data;
		int count = awakeSet->islandSims.count;
		for ( int islandIndex = count - 1; islandIndex >= 0; islandIndex -= 1 )
		{
			if ( b2GetBit( awakeIslandBitSet, islandIndex ) == true )
			{
				// this island is still awake
				continue;
			}

			b2IslandSim* island = islands + islandIndex;
			int islandId = island->islandId;

			b2TrySleepIsland( world, islandId );
		}

		b2ValidateSolverSets( world );

		world->profile.sleepIslands = b2GetMilliseconds( sleepTicks );
		b2TracyCZoneEnd( sleep_islands );
	}
}
