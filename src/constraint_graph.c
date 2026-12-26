// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "constraint_graph.h"

#include "bitset.h"
#include "body.h"
#include "contact.h"
#include "joint.h"
#include "physics_world.h"
#include "solver_set.h"

#include <string.h>

// Solver using graph coloring. Islands are only used for sleep.
// High-Performance Physical Simulations on Next-Generation Architecture with Many Cores
// http://web.eecs.umich.edu/~msmelyan/papers/physsim_onmanycore_itj.pdf

// Kinematic bodies are colored like static bodies, so many constraints on one kinematic body can share a color and
// run on different threads. Unlike static bodies they have a body state because constraints need their velocity.
// This is only safe because every solver store, scalar or SIMD scatter, is skipped for bodies without the dynamic flag.
// A store to a kinematic body would be a data race and cause cache stalls, even though it writes back the same value.

// This is used for debugging by making all constraints be assigned to overflow.
// Don't expect the same result for overflow and graph colored. They have a different solve order.
#define B2_FORCE_OVERFLOW 0

static int b2GetLinearShare( int total, int rampCount, int rampIndex )
{
	int64_t weight = rampCount - rampIndex;
	int64_t weightSum = (int64_t)rampCount * ( rampCount + 1 ) / 2;
	return (int)( total * weight / weightSum );
}

void b2CreateGraph( b2ConstraintGraph* graph, const b2Capacity* capacity )
{
	_Static_assert( B2_GRAPH_COLOR_COUNT >= 2, "must have at least two constraint graph colors" );
	_Static_assert( B2_OVERFLOW_INDEX == B2_GRAPH_COLOR_COUNT - 1, "bad over flow index" );
	_Static_assert( B2_DYNAMIC_COLOR_COUNT >= 2, "need more dynamic colors" );

	*graph = (b2ConstraintGraph){ 0 };

	int bodyCapacity = b2MaxInt( capacity->staticBodyCount + capacity->dynamicBodyCount, 16 );

	int staticContactCount = capacity->contactCount / 8;
	int dynamicContactCount = capacity->contactCount - staticContactCount;
	int dynamicRampCount = B2_DYNAMIC_COLOR_COUNT / 2;
	int staticRampCount = B2_GRAPH_COLOR_COUNT - B2_DYNAMIC_COLOR_COUNT;

	// Initialize graph color bit set.
	// No bitset for overflow color.
	for ( int i = 0; i < B2_OVERFLOW_INDEX; ++i )
	{
		b2GraphColor* color = graph->colors + i;
		color->bodySet = b2CreateBitSet( bodyCapacity );
		b2SetBitCountAndClear( &color->bodySet, bodyCapacity );

		int contactCapacity = 0;
		if ( i < dynamicRampCount )
		{
			contactCapacity += b2GetLinearShare( dynamicContactCount, dynamicRampCount, i );
		}

		int staticRampIndex = B2_OVERFLOW_INDEX - 1 - i;
		if ( staticRampIndex < staticRampCount )
		{
			contactCapacity += b2GetLinearShare( staticContactCount, staticRampCount, staticRampIndex );
		}

		b2Array_Reserve( color->contactSims, b2MaxInt( 16, contactCapacity ) );
	}
}

void b2DestroyGraph( b2ConstraintGraph* graph )
{
	for ( int i = 0; i < B2_GRAPH_COLOR_COUNT; ++i )
	{
		b2GraphColor* color = graph->colors + i;

		// The bit set should never be used on the overflow color
		B2_ASSERT( i != B2_OVERFLOW_INDEX || color->bodySet.bits == NULL );

		b2DestroyBitSet( &color->bodySet );
		b2Array_Destroy( color->contactSims );
		b2Array_Destroy( color->jointSims );
	}
}

// Contacts are always created as non-touching. They get moved into the constraint
// graph once they are found to be touching.
void b2AddContactToGraph( b2World* world, b2ContactSim* contactSim, b2Contact* contact )
{
	B2_ASSERT( contactSim->manifold.pointCount > 0 );
	B2_ASSERT( contactSim->simFlags & b2_simTouchingFlag );
	B2_ASSERT( contact->flags & b2_contactTouchingFlag );

	b2ConstraintGraph* graph = &world->constraintGraph;
	int colorIndex = B2_OVERFLOW_INDEX;

	int bodyIdA = contact->edges[0].bodyId;
	int bodyIdB = contact->edges[1].bodyId;
	b2Body* bodyA = b2Array_Get( world->bodies, bodyIdA );
	b2Body* bodyB = b2Array_Get( world->bodies, bodyIdB );

	b2BodyType typeA = bodyA->type;
	b2BodyType typeB = bodyB->type;
	B2_ASSERT( typeA == b2_dynamicBody || typeB == b2_dynamicBody );

#if B2_FORCE_OVERFLOW == 0
	if ( typeA == b2_dynamicBody && typeB == b2_dynamicBody )
	{
		// Dynamic constraint colors cannot encroach on colors reserved for static constraints
		for ( int i = 0; i < B2_DYNAMIC_COLOR_COUNT; ++i )
		{
			b2GraphColor* color = graph->colors + i;
			if ( b2GetBit( &color->bodySet, bodyIdA ) || b2GetBit( &color->bodySet, bodyIdB ) )
			{
				continue;
			}

			b2SetBitGrow( &color->bodySet, bodyIdA );
			b2SetBitGrow( &color->bodySet, bodyIdB );
			colorIndex = i;
			break;
		}
	}
	else if ( typeA == b2_dynamicBody )
	{
		// Static constraint colors build from the end to get higher priority than dyn-dyn constraints
		for ( int i = B2_OVERFLOW_INDEX - 1; i >= 1; --i )
		{
			b2GraphColor* color = graph->colors + i;
			if ( b2GetBit( &color->bodySet, bodyIdA ) )
			{
				continue;
			}

			b2SetBitGrow( &color->bodySet, bodyIdA );
			colorIndex = i;
			break;
		}
	}
	else if ( typeB == b2_dynamicBody )
	{
		// Static constraint colors build from the end to get higher priority than dyn-dyn constraints
		for ( int i = B2_OVERFLOW_INDEX - 1; i >= 1; --i )
		{
			b2GraphColor* color = graph->colors + i;
			if ( b2GetBit( &color->bodySet, bodyIdB ) )
			{
				continue;
			}

			b2SetBitGrow( &color->bodySet, bodyIdB );
			colorIndex = i;
			break;
		}
	}
#endif

	b2GraphColor* color = graph->colors + colorIndex;
	contact->colorIndex = colorIndex;
	contact->localIndex = color->contactSims.count;

	b2ContactSim* newContact = b2Array_Emplace( color->contactSims );
	memcpy( newContact, contactSim, sizeof( b2ContactSim ) );

	// todo perhaps skip this if the contact is already awake

	if ( typeA == b2_staticBody )
	{
		newContact->encodedBodySimA = b2EncodeBodySimIndex( bodyA );
		newContact->invMassA = 0.0f;
		newContact->invIA = 0.0f;
	}
	else
	{
		B2_ASSERT( bodyA->setIndex == b2_awakeSet );
		b2SolverSet* awakeSet = b2Array_Get( world->solverSets, b2_awakeSet );

		int localIndex = bodyA->localIndex;
		newContact->encodedBodySimA = localIndex;

		b2BodySim* bodySimA = b2Array_Get( awakeSet->bodySims, localIndex );
		newContact->invMassA = bodySimA->invMass;
		newContact->invIA = bodySimA->invInertia;
	}

	if ( typeB == b2_staticBody )
	{
		newContact->encodedBodySimB = b2EncodeBodySimIndex( bodyB );
		newContact->invMassB = 0.0f;
		newContact->invIB = 0.0f;
	}
	else
	{
		B2_ASSERT( bodyB->setIndex == b2_awakeSet );
		b2SolverSet* awakeSet = b2Array_Get( world->solverSets, b2_awakeSet );

		int localIndex = bodyB->localIndex;
		newContact->encodedBodySimB = localIndex;

		b2BodySim* bodySimB = b2Array_Get( awakeSet->bodySims, localIndex );
		newContact->invMassB = bodySimB->invMass;
		newContact->invIB = bodySimB->invInertia;
	}
}

void b2RemoveContactFromGraph( b2World* world, int bodyIdA, int bodyIdB, int colorIndex, int localIndex )
{
	b2ConstraintGraph* graph = &world->constraintGraph;

	B2_ASSERT( 0 <= colorIndex && colorIndex < B2_GRAPH_COLOR_COUNT );
	b2GraphColor* color = graph->colors + colorIndex;

	if ( colorIndex != B2_OVERFLOW_INDEX )
	{
		// This might clear a bit for a kinematic or static body, but this has no effect
		b2ClearBit( &color->bodySet, bodyIdA );
		b2ClearBit( &color->bodySet, bodyIdB );
	}

	int movedIndex = b2Array_RemoveSwap( color->contactSims, localIndex );
	if ( movedIndex != B2_NULL_INDEX )
	{
		// Fix index on swapped contact
		b2ContactSim* movedContactSim = color->contactSims.data + localIndex;

		// Fix moved contact
		int movedId = movedContactSim->contactId;
		b2Contact* movedContact = b2Array_Get( world->contacts, movedId );
		B2_ASSERT( movedContact->setIndex == b2_awakeSet );
		B2_ASSERT( movedContact->colorIndex == colorIndex );
		B2_ASSERT( movedContact->localIndex == movedIndex );
		movedContact->localIndex = localIndex;
	}
}

// Notice that a joint cannot share the same color as a contact between the same two bodies. This means I can solve
// contacts and joints in parallel with each other within each color.
static int b2AssignJointColor( b2ConstraintGraph* graph, int bodyIdA, int bodyIdB, b2BodyType typeA, b2BodyType typeB )
{
	B2_ASSERT( typeA == b2_dynamicBody || typeB == b2_dynamicBody );

#if B2_FORCE_OVERFLOW == 0
	if ( typeA == b2_dynamicBody && typeB == b2_dynamicBody )
	{
		// Dynamic constraint colors cannot encroach on colors reserved for static constraints
		for ( int i = 0; i < B2_DYNAMIC_COLOR_COUNT; ++i )
		{
			b2GraphColor* color = graph->colors + i;
			if ( b2GetBit( &color->bodySet, bodyIdA ) || b2GetBit( &color->bodySet, bodyIdB ) )
			{
				continue;
			}

			b2SetBitGrow( &color->bodySet, bodyIdA );
			b2SetBitGrow( &color->bodySet, bodyIdB );
			return i;
		}
	}
	else if ( typeA == b2_dynamicBody )
	{
		// Static constraint colors build from the end to get higher priority than dyn-dyn constraints
		for ( int i = B2_OVERFLOW_INDEX - 1; i >= 1; --i )
		{
			b2GraphColor* color = graph->colors + i;
			if ( b2GetBit( &color->bodySet, bodyIdA ) )
			{
				continue;
			}

			b2SetBitGrow( &color->bodySet, bodyIdA );
			return i;
		}
	}
	else if ( typeB == b2_dynamicBody )
	{
		// Static constraint colors build from the end to get higher priority than dyn-dyn constraints
		for ( int i = B2_OVERFLOW_INDEX - 1; i >= 1; --i )
		{
			b2GraphColor* color = graph->colors + i;
			if ( b2GetBit( &color->bodySet, bodyIdB ) )
			{
				continue;
			}

			b2SetBitGrow( &color->bodySet, bodyIdB );
			return i;
		}
	}
#else
	B2_UNUSED( graph, bodyIdA, bodyIdB );
#endif

	return B2_OVERFLOW_INDEX;
}

b2JointSim* b2CreateJointInGraph( b2World* world, b2Joint* joint )
{
	b2ConstraintGraph* graph = &world->constraintGraph;

	int bodyIdA = joint->edges[0].bodyId;
	int bodyIdB = joint->edges[1].bodyId;
	b2Body* bodyA = b2Array_Get( world->bodies, bodyIdA );
	b2Body* bodyB = b2Array_Get( world->bodies, bodyIdB );

	int colorIndex = b2AssignJointColor( graph, bodyIdA, bodyIdB, bodyA->type, bodyB->type );

	b2JointSim* jointSim = b2Array_Emplace( graph->colors[colorIndex].jointSims );
	memset( jointSim, 0, sizeof( b2JointSim ) );

	joint->colorIndex = colorIndex;
	joint->localIndex = graph->colors[colorIndex].jointSims.count - 1;
	return jointSim;
}

void b2AddJointToGraph( b2World* world, b2JointSim* jointSim, b2Joint* joint )
{
	b2JointSim* jointDst = b2CreateJointInGraph( world, joint );
	memcpy( jointDst, jointSim, sizeof( b2JointSim ) );
}

void b2RemoveJointFromGraph( b2World* world, int bodyIdA, int bodyIdB, int colorIndex, int localIndex )
{
	b2ConstraintGraph* graph = &world->constraintGraph;

	B2_ASSERT( 0 <= colorIndex && colorIndex < B2_GRAPH_COLOR_COUNT );
	b2GraphColor* color = graph->colors + colorIndex;

	if ( colorIndex != B2_OVERFLOW_INDEX )
	{
		// May clear static bodies, no effect
		b2ClearBit( &color->bodySet, bodyIdA );
		b2ClearBit( &color->bodySet, bodyIdB );
	}

	int movedIndex = b2Array_RemoveSwap( color->jointSims, localIndex );
	if ( movedIndex != B2_NULL_INDEX )
	{
		// Fix moved joint
		b2JointSim* movedJointSim = color->jointSims.data + localIndex;
		int movedId = movedJointSim->jointId;
		b2Joint* movedJoint = b2Array_Get( world->joints, movedId );
		B2_ASSERT( movedJoint->setIndex == b2_awakeSet );
		B2_ASSERT( movedJoint->colorIndex == colorIndex );
		B2_ASSERT( movedJoint->localIndex == movedIndex );
		movedJoint->localIndex = localIndex;
	}
}

// The key is the lowest awake dynamic body index.
static inline int b2GetContactSortKey( const b2ContactSim* sim )
{
	int a = sim->encodedBodySimA;
	int b = sim->encodedBodySimB;
	B2_ASSERT( a >= 0 || b >= 0 );

	if ( b < 0 || ( a >= 0 && sim->invMassB == 0.0f && sim->invIB == 0.0f ) )
	{
		return a;
	}

	if ( a < 0 || ( sim->invMassA == 0.0f && sim->invIA == 0.0f ) )
	{
		return b;
	}

	return b2MinInt( a, b );
}

// Sort contacts so bodies hug an L2. Contacts enter a color in touch order. With enough churn, neighboring contacts use
// bodies that are far apart in memory. Workers solve contiguous slices of each color, so every worker ends up touching
// every body and the gathers become cross core cache misses. Sorting by body index gives each worker a compact range of
// bodies.
//
// This moves the contact sims instead of sorting an index array, so the other stages can still stream them.
//
// Constraints within a color don't share dynamic bodies, so the order doesn't affect the simulation. The order is part
// of the snapshot and the state hash though, so the choice to sort can only depend on the simulation state. It cannot
// depend on the worker count.
//
// Overflow constraints do share bodies and the result depends on their order, so they are not sorted.
//
// Uses counting sort with coarse buckets for the keys. Bodies only need to be nearby, so a full sort is not needed.
// https://en.wikipedia.org/wiki/Counting_sort
void b2SortGraphContacts( b2World* world )
{
	enum
	{
		B2_SORT_BUCKETS = 32,
		B2_SORT_SHIFT = 20
	};

	// The order degrades slowly, so don't pay for this every step.
	if ( world->stepIndex & 3 )
	{
		return;
	}

	b2SolverSet* awakeSet = b2Array_Get( world->solverSets, b2_awakeSet );
	int awakeBodyCount = awakeSet->bodySims.count;
	if ( awakeBodyCount <= 64 )
	{
		return;
	}

	b2ConstraintGraph* graph = &world->constraintGraph;
	b2Contact* contacts = world->contacts.data;

	// Fixed point to avoid a divide per contact.
	uint64_t scale = ( (uint64_t)B2_SORT_BUCKETS << B2_SORT_SHIFT ) / (uint32_t)awakeBodyCount;

	for ( int i = 0; i < B2_OVERFLOW_INDEX; ++i )
	{
		b2GraphColor* color = graph->colors + i;
		int count = color->contactSims.count;
		if ( count <= 64 )
		{
			continue;
		}

		b2ContactSim* sims = color->contactSims.data;

		// Cheap strided check to skip already-ordered colors without scanning the whole array.
		int prevBucket = 0;
		int outOfOrder = 0;
		int samples = 0;
		for ( int k = 0; k < count; k += 8 )
		{
			int key = b2GetContactSortKey( sims + k );
			int bucket = (int)( ( (uint64_t)(uint32_t)key * scale ) >> B2_SORT_SHIFT );
			B2_ASSERT( 0 <= bucket && bucket < B2_SORT_BUCKETS );
			outOfOrder += bucket < prevBucket ? 1 : 0;
			prevBucket = bucket;
			samples += 1;
		}

		// Tolerate some disorder. A random order has about half the samples out of order.
		if ( outOfOrder * 8 < samples )
		{
			continue;
		}

		int counts[B2_SORT_BUCKETS] = { 0 };
		for ( int k = 0; k < count; ++k )
		{
			int key = b2GetContactSortKey( sims + k );
			int bucket = (int)( ( (uint64_t)(uint32_t)key * scale ) >> B2_SORT_SHIFT );
			B2_ASSERT( 0 <= bucket && bucket < B2_SORT_BUCKETS );
			counts[bucket] += 1;
		}

		int offsets[B2_SORT_BUCKETS];
		int sum = 0;
		for ( int b = 0; b < B2_SORT_BUCKETS; ++b )
		{
			offsets[b] = sum;
			sum += counts[b];
		}

		// Stable counting sort, so sorting again doesn't shuffle the contacts within a bucket.
		b2ContactSim* temp = b2StackAlloc( &world->stack, count * sizeof( b2ContactSim ), "sort contacts" );
		for ( int k = 0; k < count; ++k )
		{
			int key = b2GetContactSortKey( sims + k );
			int bucket = (int)( ( (uint64_t)(uint32_t)key * scale ) >> B2_SORT_SHIFT );
			B2_ASSERT( 0 <= bucket && bucket < B2_SORT_BUCKETS );
			int dst = offsets[bucket]++;
			temp[dst] = sims[k];
			contacts[sims[k].contactId].localIndex = dst;
		}

		memcpy( sims, temp, count * sizeof( b2ContactSim ) );
		b2StackFree( &world->stack, temp );
	}
}

static const b2HexColor b2_graphColors[B2_GRAPH_COLOR_COUNT] = {
	b2_colorRed,	   b2_colorOrange,		b2_colorYellow,			b2_colorLimeGreen,		 b2_colorSpringGreen,
	b2_colorAqua,	   b2_colorDodgerBlue,	b2_colorBlueViolet,		b2_colorMagenta,		 b2_colorDeepPink,
	b2_colorCrimson,   b2_colorCoral,		b2_colorGold,			b2_colorGreenYellow,	 b2_colorMediumSeaGreen,
	b2_colorTurquoise, b2_colorDeepSkyBlue, b2_colorCornflowerBlue, b2_colorMediumSlateBlue, b2_colorMediumOrchid,
	b2_colorHotPink,   b2_colorTomato,		b2_colorKhaki,			b2_colorSilver,
};

b2HexColor b2GetGraphColor( int index )
{
	B2_ASSERT( 0 <= index && index < B2_GRAPH_COLOR_COUNT );
	return b2_graphColors[index];
}
