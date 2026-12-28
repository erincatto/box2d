// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "solver.h"

typedef struct b2ContactSim b2ContactSim;

// Contact points get this separation the step after a TOI capture. This puts the contact in the speculative zone
// which is more rigid.
#define B2_TOI_RIGID_SEPARATION ( 0.01f * B2_LINEAR_SLOP )

// This prevents deep contacts from getting tweaked into the speculative zone.
#define B2_TOI_RIGID_SEPARATION_LIMIT ( -B2_LINEAR_SLOP )

typedef struct b2ContactConstraintPoint
{
	b2Vec2 anchorA, anchorB;
	float baseSeparation;
	float relativeVelocity;
	float normalImpulse;
	float tangentImpulse;
	float totalNormalImpulse;
	float restitutionImpulse;
	float normalMass;
	float tangentMass;
} b2ContactConstraintPoint;

typedef struct b2ContactConstraint
{
	// base-1, 0 for null
	int indexA;
	int indexB;
	b2ContactConstraintPoint points[2];
	b2Vec2 normal;
	float invMassA, invMassB;
	float invIA, invIB;
	float friction;
	float restitution;
	float tangentSpeed;
	float rollingResistance;
	float rollingMass;
	float rollingImpulse;
	b2Softness softness;
	int pointCount;
} b2ContactConstraint;

// This function allows hiding SIMD intrinsics in the source file to improve compilation performance.
int b2GetWideContactConstraintByteCount( int simdWidth );
int b2GetWideRestitutionConstraintByteCount( int simdWidth );

// Overflow contacts don't fit into the constraint graph coloring
void b2PrepareContacts_Overflow( b2StepContext* context );
void b2WarmStartContacts_Overflow( b2StepContext* context );
void b2PushContacts_Overflow( b2StepContext* context );
void b2SolveContacts_Overflow( b2StepContext* context );
void b2ApplyRestitution_Overflow( b2StepContext* context );
void b2StoreImpulses_Overflow( b2StepContext* context );

// Contacts that live within the constraint graph coloring
void b2PrepareContacts_Wide( b2SolverBlock block, b2StepContext* context );
void b2WarmStartContacts_Wide( b2SolverBlock block, b2StepContext* context );
void b2PushContacts_Wide( b2SolverBlock block, b2StepContext* context );
void b2SolveContacts_Wide( b2SolverBlock block, b2StepContext* context );
void b2ApplyRestitution_Wide( b2SolverBlock block, b2StepContext* context );
void b2StoreImpulses_Wide( b2SolverBlock block, b2StepContext* context, int workerIndex );
void b2IntegratePositions_Wide( b2SolverBlock block, b2StepContext* context );

void b2PrepareContacts_WideW4( b2SolverBlock block, b2StepContext* context );
void b2WarmStartContacts_WideW4( b2SolverBlock block, b2StepContext* context );
void b2PushContacts_WideW4( b2SolverBlock block, b2StepContext* context );
void b2SolveContacts_WideW4( b2SolverBlock block, b2StepContext* context );
void b2ApplyRestitution_WideW4( b2SolverBlock block, b2StepContext* context );
void b2StoreImpulses_WideW4( b2SolverBlock block, b2StepContext* context, int workerIndex );
void b2IntegratePositions_WideW4( b2SolverBlock block, b2StepContext* context );
int b2GetWideContactConstraintByteCountW4( void );
int b2GetWideRestitutionConstraintByteCountW4( void );

void b2PrepareContacts_WideW8( b2SolverBlock block, b2StepContext* context );
void b2WarmStartContacts_WideW8( b2SolverBlock block, b2StepContext* context );
void b2PushContacts_WideW8( b2SolverBlock block, b2StepContext* context );
void b2SolveContacts_WideW8( b2SolverBlock block, b2StepContext* context );
void b2ApplyRestitution_WideW8( b2SolverBlock block, b2StepContext* context );
void b2StoreImpulses_WideW8( b2SolverBlock block, b2StepContext* context, int workerIndex );
void b2IntegratePositions_WideW8( b2SolverBlock block, b2StepContext* context );
int b2GetWideContactConstraintByteCountW8( void );
int b2GetWideRestitutionConstraintByteCountW8( void );
