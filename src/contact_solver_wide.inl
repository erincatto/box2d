// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "body.h"
#include "constraint_graph.h"
#include "contact.h"
#include "contact_solver.h"
#include "core.h"
#include "physics_world.h"
#include "platform.h"
#include "solver_set.h"

#include <stddef.h>

#if B2_SIMD_WIDTH == 8
#define B2_WIDE( name ) name##W8
#define B2_SIMD_SHIFT 3
#elif B2_SIMD_WIDTH == 4
#define B2_WIDE( name ) name##W4
#define B2_SIMD_SHIFT 2
#else
#error "B2_SIMD_WIDTH must be 4 or 8"
#endif

#define b2FloatW B2_WIDE( b2Float )
#define b2Vec2W B2_WIDE( b2Vec2 )
#define b2RotW B2_WIDE( b2Rot )
#define b2BodyStateW B2_WIDE( b2BodyState )
#define b2ContactConstraintWide B2_WIDE( b2ContactConstraint )
#define b2ContactRestitutionWide B2_WIDE( b2ContactRestitution )

#if B2_SIMD_WIDTH == 8

#include <immintrin.h>

// wide float holds 8 numbers
typedef __m256 b2FloatW;

#elif defined( B2_SIMD_NEON )

#include <arm_neon.h>

// wide float holds 4 numbers
typedef float32x4_t b2FloatW;

#elif defined( B2_SIMD_SSE2 )

#include <emmintrin.h>

// wide float holds 4 numbers
typedef __m128 b2FloatW;

#else

// scalar math
typedef struct b2FloatW
{
	float x, y, z, w;
} b2FloatW;

#endif

// Wide vec2
typedef struct b2Vec2W
{
	b2FloatW X, Y;
} b2Vec2W;

// Wide rotation
typedef struct b2RotW
{
	b2FloatW C, S;
} b2RotW;

#if B2_SIMD_WIDTH == 8

static inline b2FloatW b2ZeroW( void )
{
	return _mm256_setzero_ps();
}

static inline b2FloatW b2SplatW( float scalar )
{
	return _mm256_set1_ps( scalar );
}

static inline b2FloatW b2SetW( float a, float b, float c, float d, float e, float f, float g, float h )
{
	return _mm256_setr_ps( a, b, c, d, e, f, g, h );
}

static inline b2FloatW b2NegW( b2FloatW a )
{
	// Create a mask with the sign bit set for each element
	__m256 mask = _mm256_set1_ps( -0.0f );

	// XOR the input with the mask to negate each element
	return _mm256_xor_ps( a, mask );
}

static inline b2FloatW b2AddW( b2FloatW a, b2FloatW b )
{
	return _mm256_add_ps( a, b );
}

static inline b2FloatW b2SubW( b2FloatW a, b2FloatW b )
{
	return _mm256_sub_ps( a, b );
}

static inline b2FloatW b2MulW( b2FloatW a, b2FloatW b )
{
	return _mm256_mul_ps( a, b );
}

static inline b2FloatW b2DivW( b2FloatW a, b2FloatW b )
{
	return _mm256_div_ps( a, b );
}

static inline b2FloatW b2MulAddW( b2FloatW a, b2FloatW b, b2FloatW c )
{
	// FMA can be emulated: https://github.com/lattera/glibc/blob/master/sysdeps/ieee754/dbl-64/s_fmaf.c#L34
	// return _mm256_fmadd_ps( b, c, a );
	return _mm256_add_ps( _mm256_mul_ps( b, c ), a );
}

static inline b2FloatW b2MulSubW( b2FloatW a, b2FloatW b, b2FloatW c )
{
	// return _mm256_fnmadd_ps(b, c, a);
	return _mm256_sub_ps( a, _mm256_mul_ps( b, c ) );
}

static inline b2FloatW b2MinW( b2FloatW a, b2FloatW b )
{
	return _mm256_min_ps( a, b );
}

static inline b2FloatW b2MaxW( b2FloatW a, b2FloatW b )
{
	return _mm256_max_ps( a, b );
}

// a = clamp(a, -b, b)
static inline b2FloatW b2SymClampW( b2FloatW a, b2FloatW b )
{
	__m256 mask = _mm256_set1_ps( -0.0f );
	__m256 nb = _mm256_xor_ps( b, mask );
	return _mm256_max_ps( nb, _mm256_min_ps( a, b ) );
}

static inline b2FloatW b2AndW( b2FloatW a, b2FloatW b )
{
	return _mm256_and_ps( a, b );
}

static inline b2FloatW b2GreaterThanW( b2FloatW a, b2FloatW b )
{
	return _mm256_cmp_ps( a, b, _CMP_GT_OQ );
}

static inline b2FloatW b2LessThanW( b2FloatW a, b2FloatW b )
{
	return _mm256_cmp_ps( a, b, _CMP_LT_OQ );
}

static inline bool b2AnyTrueW( b2FloatW mask )
{
	return _mm256_movemask_ps( mask ) != 0;
}

static inline bool b2AllZeroW( b2FloatW a )
{
	// Compare each element with zero
	b2FloatW zero = _mm256_setzero_ps();
	b2FloatW cmp = _mm256_cmp_ps( a, zero, _CMP_EQ_OQ );

	// Create a mask from the comparison results
	int mask = _mm256_movemask_ps( cmp );

	// If all elements are zero, the mask will be 0xFF (11111111 in binary)
	return mask == 0xFF;
}

// component-wise returns mask ? b : a
static inline b2FloatW b2BlendW( b2FloatW a, b2FloatW b, b2FloatW mask )
{
	return _mm256_blendv_ps( a, b, mask );
}

// Unaligned load.
static inline b2FloatW b2LoadU( const float* data )
{
	return _mm256_loadu_ps( data );
}

// data must be 32-byte aligned
static inline void b2StoreW( float* data, b2FloatW a )
{
	_mm256_store_ps( data, a );
}

static inline b2FloatW b2SoftMaskW( const int* indexA, const int* indexB, int identityStateIndex )
{
	__m256i identity = _mm256_set1_epi32( identityStateIndex );
	__m256i a = _mm256_cmpeq_epi32( _mm256_load_si256( (const __m256i*)indexA ), identity );
	__m256i b = _mm256_cmpeq_epi32( _mm256_load_si256( (const __m256i*)indexB ), identity );
	return _mm256_castsi256_ps( _mm256_or_si256( a, b ) );
}

#elif defined( B2_SIMD_NEON )

static inline b2FloatW b2ZeroW( void )
{
	return vdupq_n_f32( 0.0f );
}

static inline b2FloatW b2SplatW( float scalar )
{
	return vdupq_n_f32( scalar );
}

static inline b2FloatW b2SetW( float a, float b, float c, float d )
{
	float32_t array[4] = { a, b, c, d };
	return vld1q_f32( array );
}

static inline b2FloatW b2NegW( b2FloatW a )
{
	return vnegq_f32( a );
}

static inline b2FloatW b2AddW( b2FloatW a, b2FloatW b )
{
	return vaddq_f32( a, b );
}

static inline b2FloatW b2SubW( b2FloatW a, b2FloatW b )
{
	return vsubq_f32( a, b );
}

static inline b2FloatW b2MulW( b2FloatW a, b2FloatW b )
{
	return vmulq_f32( a, b );
}

static inline b2FloatW b2DivW( b2FloatW a, b2FloatW b )
{
	return vdivq_f32( a, b );
}

static inline b2FloatW b2MulAddW( b2FloatW a, b2FloatW b, b2FloatW c )
{
	return vaddq_f32( a, vmulq_f32( b, c ) );
}

static inline b2FloatW b2MulSubW( b2FloatW a, b2FloatW b, b2FloatW c )
{
	return vsubq_f32( a, vmulq_f32( b, c ) );
}

static inline b2FloatW b2MinW( b2FloatW a, b2FloatW b )
{
	return vminq_f32( a, b );
}

static inline b2FloatW b2MaxW( b2FloatW a, b2FloatW b )
{
	return vmaxq_f32( a, b );
}

// a = clamp(a, -b, b)
static inline b2FloatW b2SymClampW( b2FloatW a, b2FloatW b )
{
	b2FloatW nb = vnegq_f32( b );
	return vmaxq_f32( nb, vminq_f32( a, b ) );
}

static inline b2FloatW b2AndW( b2FloatW a, b2FloatW b )
{
	return vreinterpretq_f32_u32( vandq_u32( vreinterpretq_u32_f32( a ), vreinterpretq_u32_f32( b ) ) );
}

static inline b2FloatW b2GreaterThanW( b2FloatW a, b2FloatW b )
{
	return vreinterpretq_f32_u32( vcgtq_f32( a, b ) );
}

static inline b2FloatW b2LessThanW( b2FloatW a, b2FloatW b )
{
	return vreinterpretq_f32_u32( vcltq_f32( a, b ) );
}

static inline bool b2AnyTrueW( b2FloatW mask )
{
	return vmaxvq_u32( vreinterpretq_u32_f32( mask ) ) != 0;
}

static inline bool b2AllZeroW( b2FloatW a )
{
	// Create a zero vector for comparison
	b2FloatW zero = vdupq_n_f32( 0.0f );

	// Compare the input vector with zero
	uint32x4_t cmp_result = vceqq_f32( a, zero );

	// Check if all comparison results are non-zero using vminvq
	return vminvq_u32( cmp_result ) != 0;
}

// component-wise returns mask ? b : a
static inline b2FloatW b2BlendW( b2FloatW a, b2FloatW b, b2FloatW mask )
{
	uint32x4_t mask32 = vreinterpretq_u32_f32( mask );
	return vbslq_f32( mask32, b, a );
}

static inline b2FloatW b2LoadU( const float32_t* data )
{
	return vld1q_f32( data );
}

static inline void b2StoreW( float32_t* data, b2FloatW a )
{
	vst1q_f32( data, a );
}

static inline b2FloatW b2UnpackLoW( b2FloatW a, b2FloatW b )
{
	return vzip1q_f32( a, b );
}

static inline b2FloatW b2UnpackHiW( b2FloatW a, b2FloatW b )
{
	return vzip2q_f32( a, b );
}

static inline b2FloatW b2SoftMaskW( const int* indexA, const int* indexB, int identityStateIndex )
{
	int32x4_t identity = vdupq_n_s32( identityStateIndex );
	uint32x4_t a = vceqq_s32( vld1q_s32( indexA ), identity );
	uint32x4_t b = vceqq_s32( vld1q_s32( indexB ), identity );
	return vreinterpretq_f32_u32( vorrq_u32( a, b ) );
}

#elif defined( B2_SIMD_SSE2 )

static inline b2FloatW b2ZeroW( void )
{
	return _mm_setzero_ps();
}

static inline b2FloatW b2SplatW( float scalar )
{
	return _mm_set1_ps( scalar );
}

static inline b2FloatW b2SetW( float a, float b, float c, float d )
{
	return _mm_setr_ps( a, b, c, d );
}

static inline b2FloatW b2NegW( b2FloatW a )
{
	// Create a mask with the sign bit set for each element
	__m128 mask = _mm_set1_ps( -0.0f );

	// XOR the input with the mask to negate each element
	return _mm_xor_ps( a, mask );
}

static inline b2FloatW b2AddW( b2FloatW a, b2FloatW b )
{
	return _mm_add_ps( a, b );
}

static inline b2FloatW b2SubW( b2FloatW a, b2FloatW b )
{
	return _mm_sub_ps( a, b );
}

static inline b2FloatW b2MulW( b2FloatW a, b2FloatW b )
{
	return _mm_mul_ps( a, b );
}

static inline b2FloatW b2DivW( b2FloatW a, b2FloatW b )
{
	return _mm_div_ps( a, b );
}

static inline b2FloatW b2MulAddW( b2FloatW a, b2FloatW b, b2FloatW c )
{
	return _mm_add_ps( a, _mm_mul_ps( b, c ) );
}

static inline b2FloatW b2MulSubW( b2FloatW a, b2FloatW b, b2FloatW c )
{
	return _mm_sub_ps( a, _mm_mul_ps( b, c ) );
}

static inline b2FloatW b2MinW( b2FloatW a, b2FloatW b )
{
	return _mm_min_ps( a, b );
}

static inline b2FloatW b2MaxW( b2FloatW a, b2FloatW b )
{
	return _mm_max_ps( a, b );
}

// a = clamp(a, -b, b)
static inline b2FloatW b2SymClampW( b2FloatW a, b2FloatW b )
{
	// Create a mask with the sign bit set for each element
	__m128 mask = _mm_set1_ps( -0.0f );

	// XOR the input with the mask to negate each element
	__m128 nb = _mm_xor_ps( b, mask );

	return _mm_max_ps( nb, _mm_min_ps( a, b ) );
}

static inline b2FloatW b2AndW( b2FloatW a, b2FloatW b )
{
	return _mm_and_ps( a, b );
}

static inline b2FloatW b2GreaterThanW( b2FloatW a, b2FloatW b )
{
	return _mm_cmpgt_ps( a, b );
}

static inline b2FloatW b2LessThanW( b2FloatW a, b2FloatW b )
{
	return _mm_cmplt_ps( a, b );
}

static inline bool b2AnyTrueW( b2FloatW mask )
{
	return _mm_movemask_ps( mask ) != 0;
}

static inline bool b2AllZeroW( b2FloatW a )
{
	// Compare each element with zero
	b2FloatW zero = _mm_setzero_ps();
	b2FloatW cmp = _mm_cmpeq_ps( a, zero );

	// Create a mask from the comparison results
	int mask = _mm_movemask_ps( cmp );

	// If all elements are zero, the mask will be 0xF (1111 in binary)
	return mask == 0xF;
}

// component-wise returns mask ? b : a
static inline b2FloatW b2BlendW( b2FloatW a, b2FloatW b, b2FloatW mask )
{
	return _mm_or_ps( _mm_and_ps( mask, b ), _mm_andnot_ps( mask, a ) );
}

static inline b2FloatW b2LoadU( const float* data )
{
	return _mm_loadu_ps( data );
}

static inline void b2StoreW( float* data, b2FloatW a )
{
	_mm_store_ps( data, a );
}

static inline b2FloatW b2UnpackLoW( b2FloatW a, b2FloatW b )
{
	return _mm_unpacklo_ps( a, b );
}

static inline b2FloatW b2UnpackHiW( b2FloatW a, b2FloatW b )
{
	return _mm_unpackhi_ps( a, b );
}

static inline b2FloatW b2SoftMaskW( const int* indexA, const int* indexB, int identityStateIndex )
{
	__m128i identity = _mm_set1_epi32( identityStateIndex );
	__m128i a = _mm_cmpeq_epi32( _mm_load_si128( (const __m128i*)indexA ), identity );
	__m128i b = _mm_cmpeq_epi32( _mm_load_si128( (const __m128i*)indexB ), identity );
	return _mm_castsi128_ps( _mm_or_si128( a, b ) );
}

#else

static inline b2FloatW b2ZeroW( void )
{
	return (b2FloatW){ 0.0f, 0.0f, 0.0f, 0.0f };
}

static inline b2FloatW b2SplatW( float scalar )
{
	return (b2FloatW){ scalar, scalar, scalar, scalar };
}

static inline b2FloatW b2SetW( float a, float b, float c, float d )
{
	return (b2FloatW){ a, b, c, d };
}

static inline b2FloatW b2NegW( b2FloatW a )
{
	return (b2FloatW){ -a.x, -a.y, -a.z, -a.w };
}

static inline b2FloatW b2AddW( b2FloatW a, b2FloatW b )
{
	return (b2FloatW){ a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w };
}

static inline b2FloatW b2SubW( b2FloatW a, b2FloatW b )
{
	return (b2FloatW){ a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w };
}

static inline b2FloatW b2MulW( b2FloatW a, b2FloatW b )
{
	return (b2FloatW){ a.x * b.x, a.y * b.y, a.z * b.z, a.w * b.w };
}

static inline b2FloatW b2DivW( b2FloatW a, b2FloatW b )
{
	return (b2FloatW){ a.x / b.x, a.y / b.y, a.z / b.z, a.w / b.w };
}

static inline b2FloatW b2MulAddW( b2FloatW a, b2FloatW b, b2FloatW c )
{
	return (b2FloatW){ a.x + b.x * c.x, a.y + b.y * c.y, a.z + b.z * c.z, a.w + b.w * c.w };
}

static inline b2FloatW b2MulSubW( b2FloatW a, b2FloatW b, b2FloatW c )
{
	return (b2FloatW){ a.x - b.x * c.x, a.y - b.y * c.y, a.z - b.z * c.z, a.w - b.w * c.w };
}

static inline b2FloatW b2MinW( b2FloatW a, b2FloatW b )
{
	b2FloatW r;
	r.x = a.x <= b.x ? a.x : b.x;
	r.y = a.y <= b.y ? a.y : b.y;
	r.z = a.z <= b.z ? a.z : b.z;
	r.w = a.w <= b.w ? a.w : b.w;
	return r;
}

static inline b2FloatW b2MaxW( b2FloatW a, b2FloatW b )
{
	b2FloatW r;
	r.x = a.x >= b.x ? a.x : b.x;
	r.y = a.y >= b.y ? a.y : b.y;
	r.z = a.z >= b.z ? a.z : b.z;
	r.w = a.w >= b.w ? a.w : b.w;
	return r;
}

// a = clamp(a, -b, b)
static inline b2FloatW b2SymClampW( b2FloatW a, b2FloatW b )
{
	b2FloatW r;
	r.x = b2ClampFloat( a.x, -b.x, b.x );
	r.y = b2ClampFloat( a.y, -b.y, b.y );
	r.z = b2ClampFloat( a.z, -b.z, b.z );
	r.w = b2ClampFloat( a.w, -b.w, b.w );
	return r;
}

static inline b2FloatW b2AndW( b2FloatW a, b2FloatW b )
{
	b2FloatW r;
	r.x = a.x != 0.0f && b.x != 0.0f ? 1.0f : 0.0f;
	r.y = a.y != 0.0f && b.y != 0.0f ? 1.0f : 0.0f;
	r.z = a.z != 0.0f && b.z != 0.0f ? 1.0f : 0.0f;
	r.w = a.w != 0.0f && b.w != 0.0f ? 1.0f : 0.0f;
	return r;
}

static inline b2FloatW b2GreaterThanW( b2FloatW a, b2FloatW b )
{
	b2FloatW r;
	r.x = a.x > b.x ? 1.0f : 0.0f;
	r.y = a.y > b.y ? 1.0f : 0.0f;
	r.z = a.z > b.z ? 1.0f : 0.0f;
	r.w = a.w > b.w ? 1.0f : 0.0f;
	return r;
}

static inline b2FloatW b2LessThanW( b2FloatW a, b2FloatW b )
{
	b2FloatW r;
	r.x = a.x < b.x ? 1.0f : 0.0f;
	r.y = a.y < b.y ? 1.0f : 0.0f;
	r.z = a.z < b.z ? 1.0f : 0.0f;
	r.w = a.w < b.w ? 1.0f : 0.0f;
	return r;
}

static inline bool b2AnyTrueW( b2FloatW mask )
{
	return mask.x != 0.0f || mask.y != 0.0f || mask.z != 0.0f || mask.w != 0.0f;
}

static inline bool b2AllZeroW( b2FloatW a )
{
	return a.x == 0.0f && a.y == 0.0f && a.z == 0.0f && a.w == 0.0f;
}

static inline b2FloatW b2LoadU( const float* data )
{
	return (b2FloatW){ data[0], data[1], data[2], data[3] };
}

static inline void b2StoreW( float* data, b2FloatW a )
{
	data[0] = a.x;
	data[1] = a.y;
	data[2] = a.z;
	data[3] = a.w;
}

// component-wise returns mask ? b : a
static inline b2FloatW b2BlendW( b2FloatW a, b2FloatW b, b2FloatW mask )
{
	b2FloatW r;
	r.x = mask.x != 0.0f ? b.x : a.x;
	r.y = mask.y != 0.0f ? b.y : a.y;
	r.z = mask.z != 0.0f ? b.z : a.z;
	r.w = mask.w != 0.0f ? b.w : a.w;
	return r;
}

static inline b2FloatW b2UnpackLoW( b2FloatW a, b2FloatW b )
{
	return (b2FloatW){ a.x, b.x, a.y, b.y };
}

static inline b2FloatW b2UnpackHiW( b2FloatW a, b2FloatW b )
{
	return (b2FloatW){ a.z, b.z, a.w, b.w };
}

static inline b2FloatW b2SoftMaskW( const int* indexA, const int* indexB, int identityStateIndex )
{
	b2FloatW r;
	r.x = indexA[0] == identityStateIndex || indexB[0] == identityStateIndex ? 1.0f : 0.0f;
	r.y = indexA[1] == identityStateIndex || indexB[1] == identityStateIndex ? 1.0f : 0.0f;
	r.z = indexA[2] == identityStateIndex || indexB[2] == identityStateIndex ? 1.0f : 0.0f;
	r.w = indexA[3] == identityStateIndex || indexB[3] == identityStateIndex ? 1.0f : 0.0f;
	return r;
}
#endif

// a - b
static inline b2Vec2W b2SubVW( b2Vec2W a, b2Vec2W b )
{
	return (b2Vec2W){
		.X = b2SubW( a.X, b.X ),
		.Y = b2SubW( a.Y, b.Y ),
	};
}

static inline b2Vec2W b2RightPerpW( b2Vec2W a )
{
	return (b2Vec2W){ .X = a.Y, .Y = b2NegW( a.X ) };
}

static inline b2FloatW b2DotW( b2Vec2W a, b2Vec2W b )
{
	return b2AddW( b2MulW( a.X, b.X ), b2MulW( a.Y, b.Y ) );
}

static inline b2FloatW b2CrossW( b2Vec2W a, b2Vec2W b )
{
	return b2SubW( b2MulW( a.X, b.Y ), b2MulW( a.Y, b.X ) );
}

static inline b2Vec2W b2RotateVectorW( b2RotW q, b2Vec2W v )
{
	return (b2Vec2W){ b2SubW( b2MulW( q.C, v.X ), b2MulW( q.S, v.Y ) ),
					  b2AddW( b2MulW( q.S, v.X ), b2MulW( q.C, v.Y ) ) };
}

// Soft contact constraints with sub-stepping support.
// Uses fixed anchors for Jacobians for better behavior on rolling shapes (circles & capsules).
// http://mmacklin.com/smallsteps.pdf
// https://box2d.org/files/ErinCatto_SoftConstraints_GDC2011.pdf

typedef struct b2ContactConstraintWide
{
	// Read common
	int indexA[B2_SIMD_WIDTH];
	int indexB[B2_SIMD_WIDTH];

	b2FloatW invMassA, invMassB;
	b2FloatW invIA, invIB;
	b2Vec2W normal;
	b2Vec2W anchorA1, anchorB1;
	b2Vec2W anchorA2, anchorB2;
	b2FloatW normalMass1, normalMass2;
	b2FloatW baseSeparation1;
	b2FloatW baseSeparation2;

	// Write in push and solve
	b2FloatW normalImpulse1, normalImpulse2;
	b2FloatW totalNormalImpulse1, totalNormalImpulse2;

	// Write in solve
	b2FloatW tangentImpulse1, tangentImpulse2;
	b2FloatW rollingImpulse;

	// Read in solve
	b2FloatW friction;
	b2FloatW tangentSpeed;
	b2FloatW rollingResistance;
	b2FloatW tangentMass1, tangentMass2;

} b2ContactConstraintWide;

// Separate from contacts to improve bandwidth.
typedef struct b2ContactRestitutionWide
{
	b2FloatW restitution;
	b2FloatW relativeVelocity1, relativeVelocity2;
	b2FloatW restitutionImpulse1, restitutionImpulse2;
} b2ContactRestitutionWide;

int B2_WIDE( b2GetWideContactConstraintByteCount )( void )
{
	return sizeof( b2ContactConstraintWide );
}

int B2_WIDE( b2GetWideRestitutionConstraintByteCount )( void )
{
	return sizeof( b2ContactRestitutionWide );
}

// Wide version of b2BodyState.
typedef struct b2BodyStateW
{
	b2Vec2W v;
	b2FloatW w;
	b2FloatW flags;
	b2Vec2W dp;
	b2RotW dq;
} b2BodyStateW;

// Custom gather/scatter for each SIMD type.
#if B2_SIMD_WIDTH == 8

// This is a load and 8x8 transpose. Static/padding lanes point to the read-only identity sentinel.
B2_FORCE_INLINE b2BodyStateW b2GatherBodies( const b2BodyState* B2_RESTRICT states, const int* B2_RESTRICT indices )
{
	_Static_assert( sizeof( b2BodyState ) == 32, "b2BodyState not 32 bytes" );
	B2_ASSERT( ( (uintptr_t)states & 0x1F ) == 0 );

	b2FloatW b0 = _mm256_load_ps( (const float*)( states + indices[0] ) );
	b2FloatW b1 = _mm256_load_ps( (const float*)( states + indices[1] ) );
	b2FloatW b2 = _mm256_load_ps( (const float*)( states + indices[2] ) );
	b2FloatW b3 = _mm256_load_ps( (const float*)( states + indices[3] ) );
	b2FloatW b4 = _mm256_load_ps( (const float*)( states + indices[4] ) );
	b2FloatW b5 = _mm256_load_ps( (const float*)( states + indices[5] ) );
	b2FloatW b6 = _mm256_load_ps( (const float*)( states + indices[6] ) );
	b2FloatW b7 = _mm256_load_ps( (const float*)( states + indices[7] ) );

	b2FloatW t0 = _mm256_unpacklo_ps( b0, b1 );
	b2FloatW t1 = _mm256_unpackhi_ps( b0, b1 );
	b2FloatW t2 = _mm256_unpacklo_ps( b2, b3 );
	b2FloatW t3 = _mm256_unpackhi_ps( b2, b3 );
	b2FloatW t4 = _mm256_unpacklo_ps( b4, b5 );
	b2FloatW t5 = _mm256_unpackhi_ps( b4, b5 );
	b2FloatW t6 = _mm256_unpacklo_ps( b6, b7 );
	b2FloatW t7 = _mm256_unpackhi_ps( b6, b7 );
	b2FloatW tt0 = _mm256_shuffle_ps( t0, t2, _MM_SHUFFLE( 1, 0, 1, 0 ) );
	b2FloatW tt1 = _mm256_shuffle_ps( t0, t2, _MM_SHUFFLE( 3, 2, 3, 2 ) );
	b2FloatW tt2 = _mm256_shuffle_ps( t1, t3, _MM_SHUFFLE( 1, 0, 1, 0 ) );
	b2FloatW tt3 = _mm256_shuffle_ps( t1, t3, _MM_SHUFFLE( 3, 2, 3, 2 ) );
	b2FloatW tt4 = _mm256_shuffle_ps( t4, t6, _MM_SHUFFLE( 1, 0, 1, 0 ) );
	b2FloatW tt5 = _mm256_shuffle_ps( t4, t6, _MM_SHUFFLE( 3, 2, 3, 2 ) );
	b2FloatW tt6 = _mm256_shuffle_ps( t5, t7, _MM_SHUFFLE( 1, 0, 1, 0 ) );
	b2FloatW tt7 = _mm256_shuffle_ps( t5, t7, _MM_SHUFFLE( 3, 2, 3, 2 ) );

	b2BodyStateW simdBody;
	simdBody.v.X = _mm256_permute2f128_ps( tt0, tt4, 0x20 );
	simdBody.v.Y = _mm256_permute2f128_ps( tt1, tt5, 0x20 );
	simdBody.w = _mm256_permute2f128_ps( tt2, tt6, 0x20 );
	simdBody.flags = _mm256_permute2f128_ps( tt3, tt7, 0x20 );
	simdBody.dp.X = _mm256_permute2f128_ps( tt0, tt4, 0x31 );
	simdBody.dp.Y = _mm256_permute2f128_ps( tt1, tt5, 0x31 );
	simdBody.dq.C = _mm256_permute2f128_ps( tt2, tt6, 0x31 );
	simdBody.dq.S = _mm256_permute2f128_ps( tt3, tt7, 0x31 );
	return simdBody;
}

// This writes back only the velocities (and the unchanged flags). The contact solver does not modify dp and dq,
// so only the low 16 bytes of each b2BodyState are stored.
B2_FORCE_INLINE void b2ScatterBodies( b2BodyState* B2_RESTRICT states, const int* B2_RESTRICT indices,
									  const b2BodyStateW* B2_RESTRICT simdBody )
{
	_Static_assert( sizeof( b2BodyState ) == 32, "b2BodyState not 32 bytes" );
	_Static_assert( offsetof( b2BodyState, flags ) == 12, "b2BodyState layout" );
	B2_ASSERT( ( (uintptr_t)states & 0x1F ) == 0 );

	// 4x4 transpose within each 128-bit lane
	b2FloatW t0 = _mm256_unpacklo_ps( simdBody->v.X, simdBody->v.Y );
	b2FloatW t1 = _mm256_unpackhi_ps( simdBody->v.X, simdBody->v.Y );
	b2FloatW t2 = _mm256_unpacklo_ps( simdBody->w, simdBody->flags );
	b2FloatW t3 = _mm256_unpackhi_ps( simdBody->w, simdBody->flags );

	// [body0 | body4], [body1 | body5], [body2 | body6], [body3 | body7]
	b2FloatW b04 = _mm256_shuffle_ps( t0, t2, _MM_SHUFFLE( 1, 0, 1, 0 ) );
	b2FloatW b15 = _mm256_shuffle_ps( t0, t2, _MM_SHUFFLE( 3, 2, 3, 2 ) );
	b2FloatW b26 = _mm256_shuffle_ps( t1, t3, _MM_SHUFFLE( 1, 0, 1, 0 ) );
	b2FloatW b37 = _mm256_shuffle_ps( t1, t3, _MM_SHUFFLE( 3, 2, 3, 2 ) );

	_Static_assert( b2_dynamicFlag == ( 1 << 9 ), "dynamic flag must be bit 9" );
	int dynamicMask = _mm256_movemask_ps(
		_mm256_castsi256_ps( _mm256_slli_epi32( _mm256_castps_si256( simdBody->flags ), 31 - 9 ) ) );

	// The identity sentinel has flags == 0, so dynamicMask never writes to it.
	if ( dynamicMask & 1 )
	{
		_mm_store_ps( (float*)( states + indices[0] ), _mm256_castps256_ps128( b04 ) );
	}

	if ( dynamicMask & 2 )
	{
		_mm_store_ps( (float*)( states + indices[1] ), _mm256_castps256_ps128( b15 ) );
	}

	if ( dynamicMask & 4 )
	{
		_mm_store_ps( (float*)( states + indices[2] ), _mm256_castps256_ps128( b26 ) );
	}

	if ( dynamicMask & 8 )
	{
		_mm_store_ps( (float*)( states + indices[3] ), _mm256_castps256_ps128( b37 ) );
	}

	if ( dynamicMask & 16 )
	{
		_mm_store_ps( (float*)( states + indices[4] ), _mm256_extractf128_ps( b04, 1 ) );
	}

	if ( dynamicMask & 32 )
	{
		_mm_store_ps( (float*)( states + indices[5] ), _mm256_extractf128_ps( b15, 1 ) );
	}

	if ( dynamicMask & 64 )
	{
		_mm_store_ps( (float*)( states + indices[6] ), _mm256_extractf128_ps( b26, 1 ) );
	}

	if ( dynamicMask & 128 )
	{
		_mm_store_ps( (float*)( states + indices[7] ), _mm256_extractf128_ps( b37, 1 ) );
	}
}

// Gather only the velocities and flags (low 16 bytes of b2BodyState). Used where dp and dq are not needed.
// Static bodies use a state at the end only for reading.
B2_FORCE_INLINE b2BodyStateW b2GatherVelocities( const b2BodyState* B2_RESTRICT states, const int* B2_RESTRICT indices )
{
	B2_ASSERT( ( (uintptr_t)states & 0x1F ) == 0 );

	__m128 a0 = _mm_load_ps( (const float*)( states + indices[0] ) );
	__m128 a1 = _mm_load_ps( (const float*)( states + indices[1] ) );
	__m128 a2 = _mm_load_ps( (const float*)( states + indices[2] ) );
	__m128 a3 = _mm_load_ps( (const float*)( states + indices[3] ) );
	__m128 a4 = _mm_load_ps( (const float*)( states + indices[4] ) );
	__m128 a5 = _mm_load_ps( (const float*)( states + indices[5] ) );
	__m128 a6 = _mm_load_ps( (const float*)( states + indices[6] ) );
	__m128 a7 = _mm_load_ps( (const float*)( states + indices[7] ) );

	b2FloatW b04 = _mm256_insertf128_ps( _mm256_castps128_ps256( a0 ), a4, 1 );
	b2FloatW b15 = _mm256_insertf128_ps( _mm256_castps128_ps256( a1 ), a5, 1 );
	b2FloatW b26 = _mm256_insertf128_ps( _mm256_castps128_ps256( a2 ), a6, 1 );
	b2FloatW b37 = _mm256_insertf128_ps( _mm256_castps128_ps256( a3 ), a7, 1 );

	// 4x4 transpose within each 128-bit lane
	b2FloatW t0 = _mm256_unpacklo_ps( b04, b15 ); // vx0 vx1 vy0 vy1
	b2FloatW t1 = _mm256_unpackhi_ps( b04, b15 ); // w0 w1 f0 f1
	b2FloatW t2 = _mm256_unpacklo_ps( b26, b37 ); // vx2 vx3 vy2 vy3
	b2FloatW t3 = _mm256_unpackhi_ps( b26, b37 ); // w2 w3 f2 f3

	b2BodyStateW simdBody;
	simdBody.v.X = _mm256_shuffle_ps( t0, t2, _MM_SHUFFLE( 1, 0, 1, 0 ) );
	simdBody.v.Y = _mm256_shuffle_ps( t0, t2, _MM_SHUFFLE( 3, 2, 3, 2 ) );
	simdBody.w = _mm256_shuffle_ps( t1, t3, _MM_SHUFFLE( 1, 0, 1, 0 ) );
	simdBody.flags = _mm256_shuffle_ps( t1, t3, _MM_SHUFFLE( 3, 2, 3, 2 ) );
	simdBody.dp = (b2Vec2W){ _mm256_setzero_ps(), _mm256_setzero_ps() };
	simdBody.dq = (b2RotW){ _mm256_set1_ps( 1.0f ), _mm256_setzero_ps() };
	return simdBody;
}

#elif defined( B2_SIMD_NEON )

// This is a load and transpose. Static bodies read from a single state at the end.
B2_FORCE_INLINE b2BodyStateW b2GatherBodies( const b2BodyState* B2_RESTRICT states, const int* B2_RESTRICT indices )
{
	_Static_assert( sizeof( b2BodyState ) == 32, "b2BodyState not 32 bytes" );
	B2_ASSERT( ( (uintptr_t)states & 0x1F ) == 0 );

	b2FloatW b1a = vld1q_f32( (const float*)( states + indices[0] ) + 0 );
	b2FloatW b1b = vld1q_f32( (const float*)( states + indices[0] ) + 4 );
	b2FloatW b2a = vld1q_f32( (const float*)( states + indices[1] ) + 0 );
	b2FloatW b2b = vld1q_f32( (const float*)( states + indices[1] ) + 4 );
	b2FloatW b3a = vld1q_f32( (const float*)( states + indices[2] ) + 0 );
	b2FloatW b3b = vld1q_f32( (const float*)( states + indices[2] ) + 4 );
	b2FloatW b4a = vld1q_f32( (const float*)( states + indices[3] ) + 0 );
	b2FloatW b4b = vld1q_f32( (const float*)( states + indices[3] ) + 4 );

	// [vx1 vx3 vy1 vy3]
	b2FloatW t1a = b2UnpackLoW( b1a, b3a );

	// [vx2 vx4 vy2 vy4]
	b2FloatW t2a = b2UnpackLoW( b2a, b4a );

	// [w1 w3 f1 f3]
	b2FloatW t3a = b2UnpackHiW( b1a, b3a );

	// [w2 w4 f2 f4]
	b2FloatW t4a = b2UnpackHiW( b2a, b4a );

	b2BodyStateW simdBody;
	simdBody.v.X = b2UnpackLoW( t1a, t2a );
	simdBody.v.Y = b2UnpackHiW( t1a, t2a );
	simdBody.w = b2UnpackLoW( t3a, t4a );
	simdBody.flags = b2UnpackHiW( t3a, t4a );

	b2FloatW t1b = b2UnpackLoW( b1b, b3b );
	b2FloatW t2b = b2UnpackLoW( b2b, b4b );
	b2FloatW t3b = b2UnpackHiW( b1b, b3b );
	b2FloatW t4b = b2UnpackHiW( b2b, b4b );

	simdBody.dp.X = b2UnpackLoW( t1b, t2b );
	simdBody.dp.Y = b2UnpackHiW( t1b, t2b );
	simdBody.dq.C = b2UnpackLoW( t3b, t4b );
	simdBody.dq.S = b2UnpackHiW( t3b, t4b );

	return simdBody;
}

// This writes only the velocities back to the solver bodies
// https://developer.arm.com/documentation/102107a/0100/Floating-point-4x4-matrix-transposition
B2_FORCE_INLINE void b2ScatterBodies( b2BodyState* B2_RESTRICT states, const int* B2_RESTRICT indices,
									  const b2BodyStateW* B2_RESTRICT simdBody )
{
	_Static_assert( sizeof( b2BodyState ) == 32, "b2BodyState not 32 bytes" );
	B2_ASSERT( ( (uintptr_t)states & 0x1F ) == 0 );

	//	b2FloatW x = b2SetW(0.0f, 1.0f, 2.0f, 3.0f);
	//	b2FloatW y = b2SetW(4.0f, 5.0f, 6.0f, 7.0f);
	//	b2FloatW z = b2SetW(8.0f, 9.0f, 10.0f, 11.0f);
	//	b2FloatW w = b2SetW(12.0f, 13.0f, 14.0f, 15.0f);
	//
	//	float32x4x2_t rr1 = vtrnq_f32( x, y );
	//	float32x4x2_t rr2 = vtrnq_f32( z, w );
	//
	//	float32x4_t b1 = vcombine_f32(vget_low_f32(rr1.val[0]), vget_low_f32(rr2.val[0]));
	//	float32x4_t b2 = vcombine_f32(vget_low_f32(rr1.val[1]), vget_low_f32(rr2.val[1]));
	//	float32x4_t b3 = vcombine_f32(vget_high_f32(rr1.val[0]), vget_high_f32(rr2.val[0]));
	//	float32x4_t b4 = vcombine_f32(vget_high_f32(rr1.val[1]), vget_high_f32(rr2.val[1]));

	// transpose
	float32x4x2_t r1 = vtrnq_f32( simdBody->v.X, simdBody->v.Y );
	float32x4x2_t r2 = vtrnq_f32( simdBody->w, simdBody->flags );

	int i1 = indices[0];
	int i2 = indices[1];
	int i3 = indices[2];
	int i4 = indices[3];

	if ( ( states[i1].flags & b2_dynamicFlag ) != 0 )
	{
		float32x4_t body1 = vcombine_f32( vget_low_f32( r1.val[0] ), vget_low_f32( r2.val[0] ) );
		b2StoreW( (float*)( states + i1 ), body1 );
	}

	if ( ( states[i2].flags & b2_dynamicFlag ) != 0 )
	{
		float32x4_t body2 = vcombine_f32( vget_low_f32( r1.val[1] ), vget_low_f32( r2.val[1] ) );
		b2StoreW( (float*)( states + i2 ), body2 );
	}

	if ( ( states[i3].flags & b2_dynamicFlag ) != 0 )
	{
		float32x4_t body3 = vcombine_f32( vget_high_f32( r1.val[0] ), vget_high_f32( r2.val[0] ) );
		b2StoreW( (float*)( states + i3 ), body3 );
	}

	if ( ( states[i4].flags & b2_dynamicFlag ) != 0 )
	{
		float32x4_t body4 = vcombine_f32( vget_high_f32( r1.val[1] ), vget_high_f32( r2.val[1] ) );
		b2StoreW( (float*)( states + i4 ), body4 );
	}
}

#elif defined( B2_SIMD_SSE2 )

// This is a load and transpose. Static bodies read from a single dummy state at the end.
// Force inline is a big win on MSVC, but Clang already inlined it.
B2_FORCE_INLINE b2BodyStateW b2GatherBodies( const b2BodyState* B2_RESTRICT states, const int* B2_RESTRICT indices )
{
	_Static_assert( sizeof( b2BodyState ) == 32, "b2BodyState not 32 bytes" );
	B2_ASSERT( ( (uintptr_t)states & 0x1F ) == 0 );
	B2_VALIDATE( indices[0] >= 0 && indices[1] >= 0 && indices[2] >= 0 && indices[3] >= 0 );

	b2FloatW b1a = _mm_load_ps( (const float*)( states + indices[0] ) + 0 );
	b2FloatW b1b = _mm_load_ps( (const float*)( states + indices[0] ) + 4 );
	b2FloatW b2a = _mm_load_ps( (const float*)( states + indices[1] ) + 0 );
	b2FloatW b2b = _mm_load_ps( (const float*)( states + indices[1] ) + 4 );
	b2FloatW b3a = _mm_load_ps( (const float*)( states + indices[2] ) + 0 );
	b2FloatW b3b = _mm_load_ps( (const float*)( states + indices[2] ) + 4 );
	b2FloatW b4a = _mm_load_ps( (const float*)( states + indices[3] ) + 0 );
	b2FloatW b4b = _mm_load_ps( (const float*)( states + indices[3] ) + 4 );

	// [vx1 vx3 vy1 vy3]
	b2FloatW t1a = b2UnpackLoW( b1a, b3a );

	// [vx2 vx4 vy2 vy4]
	b2FloatW t2a = b2UnpackLoW( b2a, b4a );

	// [w1 w3 f1 f3]
	b2FloatW t3a = b2UnpackHiW( b1a, b3a );

	// [w2 w4 f2 f4]
	b2FloatW t4a = b2UnpackHiW( b2a, b4a );

	b2BodyStateW simdBody;
	simdBody.v.X = b2UnpackLoW( t1a, t2a );
	simdBody.v.Y = b2UnpackHiW( t1a, t2a );
	simdBody.w = b2UnpackLoW( t3a, t4a );
	simdBody.flags = b2UnpackHiW( t3a, t4a );

	b2FloatW t1b = b2UnpackLoW( b1b, b3b );
	b2FloatW t2b = b2UnpackLoW( b2b, b4b );
	b2FloatW t3b = b2UnpackHiW( b1b, b3b );
	b2FloatW t4b = b2UnpackHiW( b2b, b4b );

	simdBody.dp.X = b2UnpackLoW( t1b, t2b );
	simdBody.dp.Y = b2UnpackHiW( t1b, t2b );
	simdBody.dq.C = b2UnpackLoW( t3b, t4b );
	simdBody.dq.S = b2UnpackHiW( t3b, t4b );

	return simdBody;
}

// This writes only the velocities back to the solver bodies. Force inline is a big win on MSVC, but Clang already
// inlined it.
B2_FORCE_INLINE void b2ScatterBodies( b2BodyState* B2_RESTRICT states, const int* B2_RESTRICT indices,
									  const b2BodyStateW* B2_RESTRICT simdBody )
{
	_Static_assert( sizeof( b2BodyState ) == 32, "b2BodyState not 32 bytes" );
	B2_ASSERT( ( (uintptr_t)states & 0x1F ) == 0 );
	B2_VALIDATE( indices[0] >= 0 && indices[1] >= 0 && indices[2] >= 0 && indices[3] >= 0 );

	// [vx1 vy1 vx2 vy2]
	b2FloatW t1 = b2UnpackLoW( simdBody->v.X, simdBody->v.Y );
	// [vx3 vy3 vx4 vy4]
	b2FloatW t2 = b2UnpackHiW( simdBody->v.X, simdBody->v.Y );
	// [w1 f1 w2 f2]
	b2FloatW t3 = b2UnpackLoW( simdBody->w, simdBody->flags );
	// [w3 f3 w4 f4]
	b2FloatW t4 = b2UnpackHiW( simdBody->w, simdBody->flags );

	_Static_assert( b2_dynamicFlag == ( 1 << 9 ), "dynamic flag must be bit 9" );
	int dynamicMask =
		_mm_movemask_ps( _mm_castsi128_ps( _mm_slli_epi32( _mm_castps_si128( simdBody->flags ), 31 - 9 ) ) );

	if ( dynamicMask & 1 )
	{
		// [t1.x t1.y t3.x t3.y]
		b2StoreW( (float*)( states + indices[0] ), _mm_shuffle_ps( t1, t3, _MM_SHUFFLE( 1, 0, 1, 0 ) ) );
	}

	if ( dynamicMask & 2 )
	{
		// [t1.z t1.w t3.z t3.w]
		b2StoreW( (float*)( states + indices[1] ), _mm_shuffle_ps( t1, t3, _MM_SHUFFLE( 3, 2, 3, 2 ) ) );
	}

	if ( dynamicMask & 4 )
	{
		// [t2.x t2.y t4.x t4.y]
		b2StoreW( (float*)( states + indices[2] ), _mm_shuffle_ps( t2, t4, _MM_SHUFFLE( 1, 0, 1, 0 ) ) );
	}

	if ( dynamicMask & 8 )
	{
		// [t2.z t2.w t4.z t4.w]
		b2StoreW( (float*)( states + indices[3] ), _mm_shuffle_ps( t2, t4, _MM_SHUFFLE( 3, 2, 3, 2 ) ) );
	}
}

#else

// This is a load and transpose
B2_FORCE_INLINE b2BodyStateW b2GatherBodies( const b2BodyState* B2_RESTRICT states, const int* B2_RESTRICT indices )
{
	B2_VALIDATE( indices[0] >= 0 && indices[1] >= 0 && indices[2] >= 0 && indices[3] >= 0 );

	b2BodyState s1 = states[indices[0]];
	b2BodyState s2 = states[indices[1]];
	b2BodyState s3 = states[indices[2]];
	b2BodyState s4 = states[indices[3]];

	b2BodyStateW simdBody;
	simdBody.v.X = (b2FloatW){ s1.linearVelocity.x, s2.linearVelocity.x, s3.linearVelocity.x, s4.linearVelocity.x };
	simdBody.v.Y = (b2FloatW){ s1.linearVelocity.y, s2.linearVelocity.y, s3.linearVelocity.y, s4.linearVelocity.y };
	simdBody.w = (b2FloatW){ s1.angularVelocity, s2.angularVelocity, s3.angularVelocity, s4.angularVelocity };
	simdBody.flags = (b2FloatW){ (float)s1.flags, (float)s2.flags, (float)s3.flags, (float)s4.flags };
	simdBody.dp.X = (b2FloatW){ s1.deltaPosition.x, s2.deltaPosition.x, s3.deltaPosition.x, s4.deltaPosition.x };
	simdBody.dp.Y = (b2FloatW){ s1.deltaPosition.y, s2.deltaPosition.y, s3.deltaPosition.y, s4.deltaPosition.y };
	simdBody.dq.C = (b2FloatW){ s1.deltaRotation.c, s2.deltaRotation.c, s3.deltaRotation.c, s4.deltaRotation.c };
	simdBody.dq.S = (b2FloatW){ s1.deltaRotation.s, s2.deltaRotation.s, s3.deltaRotation.s, s4.deltaRotation.s };

	return simdBody;
}

// This writes only the velocities back to the solver bodies
B2_FORCE_INLINE void b2ScatterBodies( b2BodyState* B2_RESTRICT states, const int* B2_RESTRICT indices,
									  const b2BodyStateW* B2_RESTRICT simdBody )
{
	B2_VALIDATE( indices[0] >= 0 && indices[1] >= 0 && indices[2] >= 0 && indices[3] >= 0 );

	int i1 = indices[0];
	int i2 = indices[1];
	int i3 = indices[2];
	int i4 = indices[3];

	if ( ( states[i1].flags & b2_dynamicFlag ) != 0 )
	{
		b2BodyState* state = states + i1;
		state->linearVelocity.x = simdBody->v.X.x;
		state->linearVelocity.y = simdBody->v.Y.x;
		state->angularVelocity = simdBody->w.x;
	}

	if ( ( states[i2].flags & b2_dynamicFlag ) != 0 )
	{
		b2BodyState* state = states + i2;
		state->linearVelocity.x = simdBody->v.X.y;
		state->linearVelocity.y = simdBody->v.Y.y;
		state->angularVelocity = simdBody->w.y;
	}

	if ( ( states[i3].flags & b2_dynamicFlag ) != 0 )
	{
		b2BodyState* state = states + i3;
		state->linearVelocity.x = simdBody->v.X.z;
		state->linearVelocity.y = simdBody->v.Y.z;
		state->angularVelocity = simdBody->w.z;
	}

	if ( ( states[i4].flags & b2_dynamicFlag ) != 0 )
	{
		b2BodyState* state = states + i4;
		state->linearVelocity.x = simdBody->v.X.w;
		state->linearVelocity.y = simdBody->v.Y.w;
		state->angularVelocity = simdBody->w.w;
	}
}

#endif

#if B2_SIMD_WIDTH != 8
// Other SIMD widths gather the full body state
#define b2GatherVelocities b2GatherBodies
#endif

// Prefetch the body states of a wide constraint.
static inline void b2PrefetchBodies( const b2BodyState* states, const int* indices )
{
	for ( int k = 0; k < B2_SIMD_WIDTH; ++k )
	{
		b2Prefetch( states + indices[k] );
	}
}

static b2ContactSim b2_zeroContactSim = { 0 };

// Macro for gathering contact data across lanes.
#if B2_SIMD_WIDTH == 4
#define B2_GATHER_LANES( wide, scalar )                                                                                \
	wide = b2SetW( contactLanes[0]->scalar, contactLanes[1]->scalar, contactLanes[2]->scalar, contactLanes[3]->scalar )
#elif B2_SIMD_WIDTH == 8
#define B2_GATHER_LANES( wide, scalar )                                                                                \
	wide =                                                                                                             \
		b2SetW( contactLanes[0]->scalar, contactLanes[1]->scalar, contactLanes[2]->scalar, contactLanes[3]->scalar,    \
				contactLanes[4]->scalar, contactLanes[5]->scalar, contactLanes[6]->scalar, contactLanes[7]->scalar )
#else
#error "Unsupported B2_SIMD_WIDTH"
#endif

// Layout needed for transpose gathers
_Static_assert( offsetof( b2ManifoldPoint, anchorA ) == 0, "manifold point layout" );
_Static_assert( offsetof( b2ManifoldPoint, anchorB ) == 8, "manifold point layout" );
_Static_assert( offsetof( b2ManifoldPoint, separation ) == 16, "manifold point layout" );
_Static_assert( offsetof( b2ManifoldPoint, normalImpulse ) == 20, "manifold point layout" );
_Static_assert( offsetof( b2ManifoldPoint, tangentImpulse ) == 24, "manifold point layout" );
_Static_assert( sizeof( b2ManifoldPoint ) >= 32, "manifold point layout" );

// Get the wide contacts in a color for a prepare/store chunk according to the target worker index.
//
// Prepare and store process all colors in a single stage. This avoids a sync point per color. Each worker has a fixed
// number of chunks and each chunk has at most one graph block from every color. The blocks are chosen so that a worker
// prepares and stores the same blocks it starts with in the warm start, push, and solve stages. This keeps the wide
// constraints in the L2 cache of that worker.
//
// Work stealing means this is only a locality hint. It is less effective in a color with many joints because the joint
// blocks come first in the solver stages and shift the contact blocks to other workers.
//
// Every block must be in exactly one chunk, otherwise some contacts are not prepared. This requires that a color never
// has more blocks than there are chunks.
static inline bool b2GetContactChunkRange( int chunkIndex, int chunkCount, int workerCount, int blockSize,
										   int blockCount, int wideCount, int* startOut, int* endOut )
{
	// Too few contacts to split up.
	if ( chunkCount == 1 )
	{
		*startOut = 0;
		*endOut = wideCount;
		return wideCount > 0;
	}

	int chunksPerWorker = chunkCount / workerCount;
	int targetWorkerIndex = chunkIndex / chunksPerWorker;
	int localChunk = chunkIndex % chunksPerWorker;

	// The blocks the target worker starts with in the solver stages
	int localStart = b2GetWorkerStartIndex( targetWorkerIndex, blockCount, workerCount );
	int localCount = b2GetWorkerStartIndex( targetWorkerIndex + 1, blockCount, workerCount ) - localStart;
	B2_ASSERT( localCount <= chunksPerWorker );

	if ( localChunk >= localCount )
	{
		return false;
	}

	int blockIndex = localStart + localChunk;
	*startOut = blockIndex * blockSize;
	*endOut = b2MinInt( *startOut + blockSize, wideCount );
	return true;
}

// Prepare wide contact constraints.
// Potential optimization: for SSE2 load 4 manifold points and transpose, like the body gather/scatter.
// I would need to reorder the manifold point so that constraint data comes first.
void B2_WIDE( b2PrepareContacts_Wide )( b2SolverBlock block, b2StepContext* context )
{
	b2TracyCZoneNC( prepare_contact, "Prepare Contact", b2_colorYellow, true );
	b2World* world = context->world;
	b2BodyState* states = context->states;
	int identityStateIndex = context->identityStateIndex;
	b2ContactPrepareSpan* spans = context->contactPrepareSpans;

#if B2_ENABLE_VALIDATION
	b2Body* bodies = world->bodies.data;
#endif

	b2FloatW zeroW = b2ZeroW();
	b2FloatW oneW = b2SplatW( 1.0f );
	b2FloatW warmStartScale = world->enableWarmStarting ? oneW : zeroW;
	bool anyRestitution = false;
	bool anyHitEvents = false;
	bool anyRollingResistance = false;
	bool anyTangentSpeed = false;
	bool propagateRestitution = world->enableRestitutionPropagation;

	int chunkIndex = block.startIndex;
	int chunkCount = context->contactChunkCount;
	int workerCount = context->workerCount;
	int activeColorCount = context->activeColorCount;

	for ( int colorIndex = 0; colorIndex < activeColorCount; ++colorIndex )
	{
		int localStart, localEnd;

		bool haveRange =
			b2GetContactChunkRange( chunkIndex, chunkCount, workerCount, spans[colorIndex].blockSize,
									spans[colorIndex].blockCount, spans[colorIndex].wideCount, &localStart, &localEnd );

		if ( haveRange == false )
		{
			continue;
		}

		int colorContactCount = spans[colorIndex].count;
		b2ContactSim* contactSims = spans[colorIndex].contacts;
		b2ContactConstraintWide* colorWide = spans[colorIndex].wideConstraints;
		b2ContactRestitutionWide* colorRestitution = spans[colorIndex].wideRestitution;

		// Loop over this worker's slice of the color
		for ( int localWideIndex = localStart; localWideIndex < localEnd; ++localWideIndex )
		{
			b2ContactConstraintWide* cw = colorWide + localWideIndex;
			b2ContactRestitutionWide* rw = colorRestitution + localWideIndex;

			b2ContactSim* contactLanes[B2_SIMD_WIDTH];
			uint32_t hitEvents = 0;
			uint32_t toiFlags = 0;

			for ( int laneIndex = 0; laneIndex < B2_SIMD_WIDTH; ++laneIndex )
			{
				int contactIndex = B2_SIMD_WIDTH * localWideIndex + laneIndex;
				if ( contactIndex < colorContactCount )
				{
					b2ContactSim* c = contactSims + contactIndex;
					contactLanes[laneIndex] = c;

					// Direct index into states; static/null bodies point to the read-only identity sentinel
					int indexA = b2DecodeAwakeIndex( c->encodedBodySimA );
					int indexB = b2DecodeAwakeIndex( c->encodedBodySimB );
					cw->indexA[laneIndex] = indexA >= 0 ? indexA : identityStateIndex;
					cw->indexB[laneIndex] = indexB >= 0 ? indexB : identityStateIndex;
					hitEvents |= ( c->simFlags & b2_simEnableHitEvent );
					toiFlags |= ( c->simFlags & b2_simHadTimeOfImpact );

#if B2_ENABLE_VALIDATION
					b2Body* bodyA = bodies + c->bodyIdA;
					b2Body* bodyB = bodies + c->bodyIdB;
					B2_ASSERT( c->encodedBodySimA == b2EncodeBodySimIndex( bodyA ) );
					B2_ASSERT( c->encodedBodySimB == b2EncodeBodySimIndex( bodyB ) );
#endif
				}
				else
				{
					contactLanes[laneIndex] = &b2_zeroContactSim;
					cw->indexA[laneIndex] = identityStateIndex;
					cw->indexB[laneIndex] = identityStateIndex;
				}
			}

			b2FloatW invMassA, invMassB, invIA, invIB;
			b2Vec2W normal;
			B2_GATHER_LANES( invMassA, invMassA );
			B2_GATHER_LANES( invMassB, invMassB );
			B2_GATHER_LANES( invIA, invIA );
			B2_GATHER_LANES( invIB, invIB );
			B2_GATHER_LANES( normal.X, manifold.normal.x );
			B2_GATHER_LANES( normal.Y, manifold.normal.y );
			cw->invMassA = invMassA;
			cw->invMassB = invMassB;
			cw->invIA = invIA;
			cw->invIB = invIB;
			cw->normal = normal;
			b2FloatW invMassSum = b2AddW( invMassA, invMassB );

			B2_GATHER_LANES( cw->friction, friction );
			b2FloatW tangentSpeed, rollingResistance, rollingImpulse;
			B2_GATHER_LANES( tangentSpeed, tangentSpeed );
			B2_GATHER_LANES( rollingResistance, rollingResistance );
			B2_GATHER_LANES( rollingImpulse, manifold.rollingImpulse );
			cw->tangentSpeed = tangentSpeed;
			cw->rollingResistance = rollingResistance;
			cw->rollingImpulse = b2MulW( warmStartScale, rollingImpulse );
			anyTangentSpeed = anyTangentSpeed || ( b2AllZeroW( tangentSpeed ) == false );
			anyRollingResistance = anyRollingResistance || ( b2AllZeroW( rollingResistance ) == false );

			b2FloatW restitution;
			B2_GATHER_LANES( restitution, restitution );

			b2Vec2W tangent = b2RightPerpW( normal );

			b2FloatW pointCounts;
#if B2_SIMD_WIDTH == 4
			pointCounts =
				b2SetW( (float)contactLanes[0]->manifold.pointCount, (float)contactLanes[1]->manifold.pointCount,
						(float)contactLanes[2]->manifold.pointCount, (float)contactLanes[3]->manifold.pointCount );
#elif B2_SIMD_WIDTH == 8
			pointCounts =
				b2SetW( (float)contactLanes[0]->manifold.pointCount, (float)contactLanes[1]->manifold.pointCount,
						(float)contactLanes[2]->manifold.pointCount, (float)contactLanes[3]->manifold.pointCount,
						(float)contactLanes[4]->manifold.pointCount, (float)contactLanes[5]->manifold.pointCount,
						(float)contactLanes[6]->manifold.pointCount, (float)contactLanes[7]->manifold.pointCount );
#endif
			b2FloatW twoPointMask = b2GreaterThanW( pointCounts, oneW );

			// Separation tweak to make contacts more rigid after a TOI event.
			b2FloatW separationFloor = b2SplatW( -FLT_MAX );
			if ( toiFlags != 0 )
			{
				float floors[B2_SIMD_WIDTH];
				for ( int laneIndex = 0; laneIndex < B2_SIMD_WIDTH; ++laneIndex )
				{
					bool hadToi = ( contactLanes[laneIndex]->simFlags & b2_simHadTimeOfImpact ) != 0;
					floors[laneIndex] = hadToi ? B2_TOI_RIGID_SEPARATION : -FLT_MAX;
				}

#if B2_SIMD_WIDTH == 4
				separationFloor = b2SetW( floors[0], floors[1], floors[2], floors[3] );
#elif B2_SIMD_WIDTH == 8
				separationFloor =
					b2SetW( floors[0], floors[1], floors[2], floors[3], floors[4], floors[5], floors[6], floors[7] );
#endif
			}

			b2Vec2W anchorA1, anchorB1;
			{
				b2FloatW baseSeparation1, normalImpulse1, tangentImpulse1;
				// Optimized transpose gather. Similar to b2GatherBodies.
#if B2_SIMD_WIDTH == 4
				b2FloatW m1a = b2LoadU( (float*)( contactLanes[0]->manifold.points + 0 ) + 0 );
				b2FloatW m1b = b2LoadU( (float*)( contactLanes[0]->manifold.points + 0 ) + 4 );
				b2FloatW m2a = b2LoadU( (float*)( contactLanes[1]->manifold.points + 0 ) + 0 );
				b2FloatW m2b = b2LoadU( (float*)( contactLanes[1]->manifold.points + 0 ) + 4 );
				b2FloatW m3a = b2LoadU( (float*)( contactLanes[2]->manifold.points + 0 ) + 0 );
				b2FloatW m3b = b2LoadU( (float*)( contactLanes[2]->manifold.points + 0 ) + 4 );
				b2FloatW m4a = b2LoadU( (float*)( contactLanes[3]->manifold.points + 0 ) + 0 );
				b2FloatW m4b = b2LoadU( (float*)( contactLanes[3]->manifold.points + 0 ) + 4 );

				b2FloatW t1a = b2UnpackLoW( m1a, m3a );
				b2FloatW t2a = b2UnpackLoW( m2a, m4a );
				b2FloatW t3a = b2UnpackHiW( m1a, m3a );
				b2FloatW t4a = b2UnpackHiW( m2a, m4a );
				b2FloatW t1b = b2UnpackLoW( m1b, m3b );
				b2FloatW t2b = b2UnpackLoW( m2b, m4b );
				b2FloatW t3b = b2UnpackHiW( m1b, m3b );
				b2FloatW t4b = b2UnpackHiW( m2b, m4b );

				anchorA1.X = b2UnpackLoW( t1a, t2a );
				anchorA1.Y = b2UnpackHiW( t1a, t2a );
				anchorB1.X = b2UnpackLoW( t3a, t4a );
				anchorB1.Y = b2UnpackHiW( t3a, t4a );
				baseSeparation1 = b2UnpackLoW( t1b, t2b );
				normalImpulse1 = b2UnpackHiW( t1b, t2b );
				tangentImpulse1 = b2UnpackLoW( t3b, t4b );
#elif B2_SIMD_WIDTH == 8
				b2FloatW m1 = b2LoadU( (float*)( contactLanes[0]->manifold.points + 0 ) );
				b2FloatW m2 = b2LoadU( (float*)( contactLanes[1]->manifold.points + 0 ) );
				b2FloatW m3 = b2LoadU( (float*)( contactLanes[2]->manifold.points + 0 ) );
				b2FloatW m4 = b2LoadU( (float*)( contactLanes[3]->manifold.points + 0 ) );
				b2FloatW m5 = b2LoadU( (float*)( contactLanes[4]->manifold.points + 0 ) );
				b2FloatW m6 = b2LoadU( (float*)( contactLanes[5]->manifold.points + 0 ) );
				b2FloatW m7 = b2LoadU( (float*)( contactLanes[6]->manifold.points + 0 ) );
				b2FloatW m8 = b2LoadU( (float*)( contactLanes[7]->manifold.points + 0 ) );

				b2FloatW t1 = _mm256_unpacklo_ps( m1, m2 );
				b2FloatW t2 = _mm256_unpackhi_ps( m1, m2 );
				b2FloatW t3 = _mm256_unpacklo_ps( m3, m4 );
				b2FloatW t4 = _mm256_unpackhi_ps( m3, m4 );
				b2FloatW t5 = _mm256_unpacklo_ps( m5, m6 );
				b2FloatW t6 = _mm256_unpackhi_ps( m5, m6 );
				b2FloatW t7 = _mm256_unpacklo_ps( m7, m8 );
				b2FloatW t8 = _mm256_unpackhi_ps( m7, m8 );
				b2FloatW tt1 = _mm256_shuffle_ps( t1, t3, _MM_SHUFFLE( 1, 0, 1, 0 ) );
				b2FloatW tt2 = _mm256_shuffle_ps( t1, t3, _MM_SHUFFLE( 3, 2, 3, 2 ) );
				b2FloatW tt3 = _mm256_shuffle_ps( t2, t4, _MM_SHUFFLE( 1, 0, 1, 0 ) );
				b2FloatW tt4 = _mm256_shuffle_ps( t2, t4, _MM_SHUFFLE( 3, 2, 3, 2 ) );
				b2FloatW tt5 = _mm256_shuffle_ps( t5, t7, _MM_SHUFFLE( 1, 0, 1, 0 ) );
				b2FloatW tt6 = _mm256_shuffle_ps( t5, t7, _MM_SHUFFLE( 3, 2, 3, 2 ) );
				b2FloatW tt7 = _mm256_shuffle_ps( t6, t8, _MM_SHUFFLE( 1, 0, 1, 0 ) );
				b2FloatW tt8 = _mm256_shuffle_ps( t6, t8, _MM_SHUFFLE( 3, 2, 3, 2 ) );

				anchorA1.X = _mm256_permute2f128_ps( tt1, tt5, 0x20 );
				anchorA1.Y = _mm256_permute2f128_ps( tt2, tt6, 0x20 );
				anchorB1.X = _mm256_permute2f128_ps( tt3, tt7, 0x20 );
				anchorB1.Y = _mm256_permute2f128_ps( tt4, tt8, 0x20 );
				baseSeparation1 = _mm256_permute2f128_ps( tt1, tt5, 0x31 );
				normalImpulse1 = _mm256_permute2f128_ps( tt2, tt6, 0x31 );
				tangentImpulse1 = _mm256_permute2f128_ps( tt3, tt7, 0x31 );
#endif
				cw->anchorA1 = anchorA1;
				cw->anchorB1 = anchorB1;

				if ( toiFlags != 0 )
				{
					b2FloatW liftMask = b2GreaterThanW( baseSeparation1, b2SplatW( B2_TOI_RIGID_SEPARATION_LIMIT ) );
					baseSeparation1 = b2BlendW( baseSeparation1, b2MaxW( baseSeparation1, separationFloor ), liftMask );
				}

				b2FloatW offset = b2DotW( b2SubVW( anchorB1, anchorA1 ), normal );
				cw->baseSeparation1 = b2SubW( baseSeparation1, offset );
				cw->normalImpulse1 = b2MulW( warmStartScale, normalImpulse1 );
				cw->tangentImpulse1 = b2MulW( warmStartScale, tangentImpulse1 );
				cw->totalNormalImpulse1 = zeroW;

				// Effective mass along normal.
				{
					b2FloatW rnA = b2CrossW( anchorA1, normal );
					b2FloatW rnB = b2CrossW( anchorB1, normal );
					b2FloatW k = b2MulAddW( invMassSum, invIA, b2MulW( rnA, rnA ) );
					k = b2MulAddW( k, invIB, b2MulW( rnB, rnB ) );
					b2FloatW test = b2GreaterThanW( k, zeroW );
					cw->normalMass1 = b2BlendW( zeroW, b2DivW( oneW, k ), test );
				}

				// Effective mass along tangent.
				{
					b2FloatW rtA = b2CrossW( anchorA1, tangent );
					b2FloatW rtB = b2CrossW( anchorB1, tangent );
					b2FloatW k = b2MulAddW( invMassSum, invIA, b2MulW( rtA, rtA ) );
					k = b2MulAddW( k, invIB, b2MulW( rtB, rtB ) );
					b2FloatW test = b2GreaterThanW( k, zeroW );
					cw->tangentMass1 = b2BlendW( zeroW, b2DivW( oneW, k ), test );
				}
			}

			b2Vec2W anchorA2, anchorB2;
			{
				b2FloatW baseSeparation2, normalImpulse2, tangentImpulse2;
#if B2_SIMD_WIDTH == 4
				b2FloatW m1a = b2LoadU( (float*)( contactLanes[0]->manifold.points + 1 ) + 0 );
				b2FloatW m1b = b2LoadU( (float*)( contactLanes[0]->manifold.points + 1 ) + 4 );
				b2FloatW m2a = b2LoadU( (float*)( contactLanes[1]->manifold.points + 1 ) + 0 );
				b2FloatW m2b = b2LoadU( (float*)( contactLanes[1]->manifold.points + 1 ) + 4 );
				b2FloatW m3a = b2LoadU( (float*)( contactLanes[2]->manifold.points + 1 ) + 0 );
				b2FloatW m3b = b2LoadU( (float*)( contactLanes[2]->manifold.points + 1 ) + 4 );
				b2FloatW m4a = b2LoadU( (float*)( contactLanes[3]->manifold.points + 1 ) + 0 );
				b2FloatW m4b = b2LoadU( (float*)( contactLanes[3]->manifold.points + 1 ) + 4 );

				b2FloatW t1a = b2UnpackLoW( m1a, m3a );
				b2FloatW t2a = b2UnpackLoW( m2a, m4a );
				b2FloatW t3a = b2UnpackHiW( m1a, m3a );
				b2FloatW t4a = b2UnpackHiW( m2a, m4a );
				b2FloatW t1b = b2UnpackLoW( m1b, m3b );
				b2FloatW t2b = b2UnpackLoW( m2b, m4b );
				b2FloatW t3b = b2UnpackHiW( m1b, m3b );
				b2FloatW t4b = b2UnpackHiW( m2b, m4b );

				anchorA2.X = b2UnpackLoW( t1a, t2a );
				anchorA2.Y = b2UnpackHiW( t1a, t2a );
				anchorB2.X = b2UnpackLoW( t3a, t4a );
				anchorB2.Y = b2UnpackHiW( t3a, t4a );
				baseSeparation2 = b2UnpackLoW( t1b, t2b );
				normalImpulse2 = b2UnpackHiW( t1b, t2b );
				tangentImpulse2 = b2UnpackLoW( t3b, t4b );
#elif B2_SIMD_WIDTH == 8
				b2FloatW m1 = b2LoadU( (float*)( contactLanes[0]->manifold.points + 1 ) );
				b2FloatW m2 = b2LoadU( (float*)( contactLanes[1]->manifold.points + 1 ) );
				b2FloatW m3 = b2LoadU( (float*)( contactLanes[2]->manifold.points + 1 ) );
				b2FloatW m4 = b2LoadU( (float*)( contactLanes[3]->manifold.points + 1 ) );
				b2FloatW m5 = b2LoadU( (float*)( contactLanes[4]->manifold.points + 1 ) );
				b2FloatW m6 = b2LoadU( (float*)( contactLanes[5]->manifold.points + 1 ) );
				b2FloatW m7 = b2LoadU( (float*)( contactLanes[6]->manifold.points + 1 ) );
				b2FloatW m8 = b2LoadU( (float*)( contactLanes[7]->manifold.points + 1 ) );

				b2FloatW t1 = _mm256_unpacklo_ps( m1, m2 );
				b2FloatW t2 = _mm256_unpackhi_ps( m1, m2 );
				b2FloatW t3 = _mm256_unpacklo_ps( m3, m4 );
				b2FloatW t4 = _mm256_unpackhi_ps( m3, m4 );
				b2FloatW t5 = _mm256_unpacklo_ps( m5, m6 );
				b2FloatW t6 = _mm256_unpackhi_ps( m5, m6 );
				b2FloatW t7 = _mm256_unpacklo_ps( m7, m8 );
				b2FloatW t8 = _mm256_unpackhi_ps( m7, m8 );
				b2FloatW tt1 = _mm256_shuffle_ps( t1, t3, _MM_SHUFFLE( 1, 0, 1, 0 ) );
				b2FloatW tt2 = _mm256_shuffle_ps( t1, t3, _MM_SHUFFLE( 3, 2, 3, 2 ) );
				b2FloatW tt3 = _mm256_shuffle_ps( t2, t4, _MM_SHUFFLE( 1, 0, 1, 0 ) );
				b2FloatW tt4 = _mm256_shuffle_ps( t2, t4, _MM_SHUFFLE( 3, 2, 3, 2 ) );
				b2FloatW tt5 = _mm256_shuffle_ps( t5, t7, _MM_SHUFFLE( 1, 0, 1, 0 ) );
				b2FloatW tt6 = _mm256_shuffle_ps( t5, t7, _MM_SHUFFLE( 3, 2, 3, 2 ) );
				b2FloatW tt7 = _mm256_shuffle_ps( t6, t8, _MM_SHUFFLE( 1, 0, 1, 0 ) );
				b2FloatW tt8 = _mm256_shuffle_ps( t6, t8, _MM_SHUFFLE( 3, 2, 3, 2 ) );

				anchorA2.X = _mm256_permute2f128_ps( tt1, tt5, 0x20 );
				anchorA2.Y = _mm256_permute2f128_ps( tt2, tt6, 0x20 );
				anchorB2.X = _mm256_permute2f128_ps( tt3, tt7, 0x20 );
				anchorB2.Y = _mm256_permute2f128_ps( tt4, tt8, 0x20 );
				baseSeparation2 = _mm256_permute2f128_ps( tt1, tt5, 0x31 );
				normalImpulse2 = _mm256_permute2f128_ps( tt2, tt6, 0x31 );
				tangentImpulse2 = _mm256_permute2f128_ps( tt3, tt7, 0x31 );
#endif
				cw->anchorA2 = anchorA2;
				cw->anchorB2 = anchorB2;

				if ( toiFlags != 0 )
				{
					b2FloatW liftMask = b2GreaterThanW( baseSeparation2, b2SplatW( B2_TOI_RIGID_SEPARATION_LIMIT ) );
					baseSeparation2 = b2BlendW( baseSeparation2, b2MaxW( baseSeparation2, separationFloor ), liftMask );
				}

				b2FloatW offset = b2DotW( b2SubVW( anchorB2, anchorA2 ), normal );
				cw->baseSeparation2 = b2SubW( baseSeparation2, offset );
				cw->normalImpulse2 = b2MulW( warmStartScale, normalImpulse2 );
				cw->tangentImpulse2 = b2MulW( warmStartScale, tangentImpulse2 );
				cw->totalNormalImpulse2 = zeroW;

				// Effective mass along normal.
				b2FloatW normalMass2;
				{
					b2FloatW rnA = b2CrossW( anchorA2, normal );
					b2FloatW rnB = b2CrossW( anchorB2, normal );
					b2FloatW k = b2MulAddW( invMassSum, invIA, b2MulW( rnA, rnA ) );
					k = b2MulAddW( k, invIB, b2MulW( rnB, rnB ) );
					b2FloatW test = b2GreaterThanW( k, zeroW );
					normalMass2 = b2BlendW( zeroW, b2DivW( oneW, k ), test );
				}

				// Effective mass along tangent.
				b2FloatW tangentMass2;
				{
					b2FloatW rtA = b2CrossW( anchorA2, tangent );
					b2FloatW rtB = b2CrossW( anchorB2, tangent );
					b2FloatW k = b2MulAddW( invMassSum, invIA, b2MulW( rtA, rtA ) );
					k = b2MulAddW( k, invIB, b2MulW( rtB, rtB ) );
					b2FloatW test = b2GreaterThanW( k, zeroW );
					tangentMass2 = b2BlendW( zeroW, b2DivW( oneW, k ), test );
				}

				// Zero effective mass on lanes that only have one point.
				cw->normalMass2 = b2BlendW( zeroW, normalMass2, twoPointMask );
				cw->tangentMass2 = b2BlendW( zeroW, tangentMass2, twoPointMask );
			}

			// Only populate the cold restitution array when restitution or propagation is active.
			b2FloatW restitutionMask = b2GreaterThanW( restitution, zeroW );
			bool haveRestitution = b2AnyTrueW( restitutionMask );
			anyRestitution = anyRestitution || haveRestitution;
			anyHitEvents = anyHitEvents || ( hitEvents != 0 );

			rw->restitution = restitution;
			if ( haveRestitution || propagateRestitution )
			{
				rw->relativeVelocity1 = zeroW;
				rw->relativeVelocity2 = zeroW;
				rw->restitutionImpulse1 = zeroW;
				rw->restitutionImpulse2 = zeroW;
			}

			if ( ( hitEvents & b2_simEnableHitEvent ) || haveRestitution )
			{
				b2BodyStateW bA = b2GatherBodies( states, cw->indexA );
				b2BodyStateW bB = b2GatherBodies( states, cw->indexB );

				{
					b2Vec2W rA = anchorA1;
					b2Vec2W rB = anchorB1;

					// Relative velocity at contact
					b2FloatW dvx =
						b2SubW( b2SubW( bB.v.X, b2MulW( bB.w, rB.Y ) ), b2SubW( bA.v.X, b2MulW( bA.w, rA.Y ) ) );
					b2FloatW dvy =
						b2SubW( b2AddW( bB.v.Y, b2MulW( bB.w, rB.X ) ), b2AddW( bA.v.Y, b2MulW( bA.w, rA.X ) ) );
					b2FloatW vn = b2AddW( b2MulW( dvx, normal.X ), b2MulW( dvy, normal.Y ) );
					rw->relativeVelocity1 = vn;

					_Alignas( 32 ) float normalVelocities[B2_SIMD_WIDTH];
					b2StoreW( normalVelocities, vn );

					for ( int lane = 0; lane < B2_SIMD_WIDTH; ++lane )
					{
						// Check the point count to avoid a race writing to b2_zeroContactSim.
						if ( contactLanes[lane]->manifold.pointCount > 0 )
						{
							contactLanes[lane]->manifold.points[0].normalVelocity = normalVelocities[lane];
						}
					}
				}

				{
					b2Vec2W rA = anchorA2;
					b2Vec2W rB = anchorB2;

					// Relative velocity at contact
					b2FloatW dvx =
						b2SubW( b2SubW( bB.v.X, b2MulW( bB.w, rB.Y ) ), b2SubW( bA.v.X, b2MulW( bA.w, rA.Y ) ) );
					b2FloatW dvy =
						b2SubW( b2AddW( bB.v.Y, b2MulW( bB.w, rB.X ) ), b2AddW( bA.v.Y, b2MulW( bA.w, rA.X ) ) );
					b2FloatW vn = b2AddW( b2MulW( dvx, normal.X ), b2MulW( dvy, normal.Y ) );
					rw->relativeVelocity2 = vn;

					_Alignas( 32 ) float normalVelocities[B2_SIMD_WIDTH];
					b2StoreW( normalVelocities, vn );

					for ( int lane = 0; lane < B2_SIMD_WIDTH; ++lane )
					{
						if ( contactLanes[lane]->manifold.pointCount > 1 )
						{
							contactLanes[lane]->manifold.points[1].normalVelocity = normalVelocities[lane];
						}
					}
				}
			}
		}
	}

	if ( anyRestitution )
	{
		b2AtomicStoreInt( &context->anyRestitution, 1 );
	}

	if ( anyHitEvents )
	{
		b2AtomicStoreInt( &context->anyHitEvents, 1 );
	}

	if ( anyRollingResistance )
	{
		b2AtomicStoreInt( &context->anyRollingResistance, 1 );
	}

	if ( anyTangentSpeed )
	{
		b2AtomicStoreInt( &context->anyTangentSpeed, 1 );
	}

	b2TracyCZoneEnd( prepare_contact );
}

void B2_WIDE( b2WarmStartContacts_Wide )( b2SolverBlock block, b2StepContext* context )
{
	b2TracyCZoneNC( warm_start_contact, "Warm Start", b2_colorGreen, true );

	b2BodyState* states = context->states;
	b2ContactConstraintWide* constraints = context->graph->colors[block.colorIndex].wideConstraints;
	bool hasRolling = b2AtomicLoadInt( &context->anyRollingResistance ) != 0;

	for ( int i = block.startIndex; i < block.startIndex + block.count; ++i )
	{
		b2ContactConstraintWide* c = constraints + i;

		if ( i + 1 < block.startIndex + block.count )
		{
			b2PrefetchBodies( states, c[1].indexA );
			b2PrefetchBodies( states, c[1].indexB );
		}

		// Warm starting only needs the velocities
		b2BodyStateW bA = b2GatherVelocities( states, c->indexA );
		b2BodyStateW bB = b2GatherVelocities( states, c->indexB );

		b2FloatW tangentX = c->normal.Y;
		b2FloatW tangentY = b2SubW( b2ZeroW(), c->normal.X );

		{
			// fixed anchors
			b2Vec2W rA = c->anchorA1;
			b2Vec2W rB = c->anchorB1;

			b2Vec2W P;
			P.X = b2AddW( b2MulW( c->normalImpulse1, c->normal.X ), b2MulW( c->tangentImpulse1, tangentX ) );
			P.Y = b2AddW( b2MulW( c->normalImpulse1, c->normal.Y ), b2MulW( c->tangentImpulse1, tangentY ) );
			bA.w = b2MulSubW( bA.w, c->invIA, b2CrossW( rA, P ) );
			bA.v.X = b2MulSubW( bA.v.X, c->invMassA, P.X );
			bA.v.Y = b2MulSubW( bA.v.Y, c->invMassA, P.Y );
			bB.w = b2MulAddW( bB.w, c->invIB, b2CrossW( rB, P ) );
			bB.v.X = b2MulAddW( bB.v.X, c->invMassB, P.X );
			bB.v.Y = b2MulAddW( bB.v.Y, c->invMassB, P.Y );

			c->totalNormalImpulse1 = b2AddW( c->totalNormalImpulse1, c->normalImpulse1 );
		}

		{
			// fixed anchors
			b2Vec2W rA = c->anchorA2;
			b2Vec2W rB = c->anchorB2;

			b2Vec2W P;
			P.X = b2AddW( b2MulW( c->normalImpulse2, c->normal.X ), b2MulW( c->tangentImpulse2, tangentX ) );
			P.Y = b2AddW( b2MulW( c->normalImpulse2, c->normal.Y ), b2MulW( c->tangentImpulse2, tangentY ) );
			bA.w = b2MulSubW( bA.w, c->invIA, b2CrossW( rA, P ) );
			bA.v.X = b2MulSubW( bA.v.X, c->invMassA, P.X );
			bA.v.Y = b2MulSubW( bA.v.Y, c->invMassA, P.Y );
			bB.w = b2MulAddW( bB.w, c->invIB, b2CrossW( rB, P ) );
			bB.v.X = b2MulAddW( bB.v.X, c->invMassB, P.X );
			bB.v.Y = b2MulAddW( bB.v.Y, c->invMassB, P.Y );

			c->totalNormalImpulse2 = b2AddW( c->totalNormalImpulse2, c->normalImpulse2 );
		}

		if ( hasRolling )
		{
			bA.w = b2MulSubW( bA.w, c->invIA, c->rollingImpulse );
			bB.w = b2MulAddW( bB.w, c->invIB, c->rollingImpulse );
		}

		b2ScatterBodies( states, c->indexA, &bA );
		b2ScatterBodies( states, c->indexB, &bB );
	}

	b2TracyCZoneEnd( warm_start_contact );
}

void B2_WIDE( b2PushContacts_Wide )( b2SolverBlock block, b2StepContext* context )
{
	b2TracyCZoneNC( solve_contact, "Solve Contact", b2_colorAliceBlue, true );

	b2BodyState* states = context->states;
	int identityStateIndex = context->identityStateIndex;
	b2GraphColor* color = context->graph->colors + block.colorIndex;
	b2ContactConstraintWide* constraints = color->wideConstraints;
	b2FloatW inv_h = b2SplatW( context->inv_h );
	b2FloatW contactSpeed = b2SplatW( -context->world->contactSpeed );
	b2FloatW oneW = b2SplatW( 1.0f );
	b2FloatW zeroW = b2ZeroW();

	b2FloatW dynamicBiasRate = b2SplatW( context->contactSoftness.massScale * context->contactSoftness.biasRate );
	b2FloatW dynamicMassScale = b2SplatW( context->contactSoftness.massScale );
	b2FloatW dynamicImpulseScale = b2SplatW( context->contactSoftness.impulseScale );
	b2FloatW staticBiasRate = b2SplatW( context->staticSoftness.massScale * context->staticSoftness.biasRate );
	b2FloatW staticMassScale = b2SplatW( context->staticSoftness.massScale );
	b2FloatW staticImpulseScale = b2SplatW( context->staticSoftness.impulseScale );

	for ( int wideIndex = block.startIndex; wideIndex < block.startIndex + block.count; ++wideIndex )
	{
		b2ContactConstraintWide* c = constraints + wideIndex;

		b2BodyStateW bA = b2GatherBodies( states, c->indexA );
		b2BodyStateW bB = b2GatherBodies( states, c->indexB );

		b2FloatW softMask = b2SoftMaskW( c->indexA, c->indexB, identityStateIndex );
		b2FloatW biasRate = b2BlendW( dynamicBiasRate, staticBiasRate, softMask );
		b2FloatW massScale = b2BlendW( dynamicMassScale, staticMassScale, softMask );
		b2FloatW impulseScale = b2BlendW( dynamicImpulseScale, staticImpulseScale, softMask );

		b2Vec2W normal = c->normal;
		b2Vec2W dp = { b2SubW( bB.dp.X, bA.dp.X ), b2SubW( bB.dp.Y, bA.dp.Y ) };

		b2FloatW velocityBias1, massScale1, impulseScale1;
		{
			// Moving anchors for current separation
			b2Vec2W rsA = b2RotateVectorW( bA.dq, c->anchorA1 );
			b2Vec2W rsB = b2RotateVectorW( bB.dq, c->anchorB1 );

			// compute current separation
			// this is subject to round-off error if the anchor is far from the body center of mass
			b2Vec2W ds = { b2AddW( dp.X, b2SubW( rsB.X, rsA.X ) ), b2AddW( dp.Y, b2SubW( rsB.Y, rsA.Y ) ) };
			b2FloatW s = b2AddW( b2DotW( normal, ds ), c->baseSeparation1 );

			// Apply speculative bias if separation is greater than zero, otherwise apply soft constraint bias
			// The contactSpeed is meant to limit stiffness, not increase it.
			b2FloatW separated = b2GreaterThanW( s, zeroW );

			// Speculative bias - positive
			b2FloatW specBias = b2MulW( s, inv_h );

			// Overlap bias - negative when overlapped
			b2FloatW overlapBias = b2MaxW( b2MulW( biasRate, s ), contactSpeed );

			// velocity bias = s > 0 ? spec : overlap
			velocityBias1 = b2BlendW( overlapBias, specBias, separated );

			massScale1 = b2BlendW( massScale, oneW, separated );
			impulseScale1 = b2BlendW( impulseScale, zeroW, separated );
		}

		b2FloatW velocityBias2, massScale2, impulseScale2;
		{
			b2Vec2W rsA = b2RotateVectorW( bA.dq, c->anchorA2 );
			b2Vec2W rsB = b2RotateVectorW( bB.dq, c->anchorB2 );

			b2Vec2W ds = { b2AddW( dp.X, b2SubW( rsB.X, rsA.X ) ), b2AddW( dp.Y, b2SubW( rsB.Y, rsA.Y ) ) };
			b2FloatW s = b2AddW( b2DotW( normal, ds ), c->baseSeparation2 );

			b2FloatW separated = b2GreaterThanW( s, zeroW );
			b2FloatW specBias = b2MulW( s, inv_h );
			b2FloatW overlapBias = b2MaxW( b2MulW( biasRate, s ), contactSpeed );
			velocityBias2 = b2BlendW( overlapBias, specBias, separated );

			massScale2 = b2BlendW( massScale, oneW, separated );
			impulseScale2 = b2BlendW( impulseScale, zeroW, separated );
		}

		b2FloatW rnA1 = b2CrossW( c->anchorA1, normal );
		b2FloatW rnB1 = b2CrossW( c->anchorB1, normal );
		b2FloatW rnA2 = b2CrossW( c->anchorA2, normal );
		b2FloatW rnB2 = b2CrossW( c->anchorB2, normal );

		b2FloatW k21 = b2AddW( b2AddW( c->invMassA, c->invMassB ), b2AddW( b2MulW( b2MulW( c->invIA, rnA1 ), rnA2 ),
																		   b2MulW( b2MulW( c->invIB, rnB1 ), rnB2 ) ) );

		b2FloatW dn = b2DotW( b2SubVW( bB.v, bA.v ), normal );
		b2FloatW vn1 = b2AddW( dn, b2SubW( b2MulW( bB.w, rnB1 ), b2MulW( bA.w, rnA1 ) ) );
		b2FloatW vn2 = b2AddW( dn, b2SubW( b2MulW( bB.w, rnB2 ), b2MulW( bA.w, rnA2 ) ) );

		b2FloatW negImpulse1 = b2AddW( b2MulW( c->normalMass1, b2AddW( b2MulW( massScale1, vn1 ), velocityBias1 ) ),
									   b2MulW( impulseScale1, c->normalImpulse1 ) );
		b2FloatW impulse1 = b2MaxW( b2NegW( negImpulse1 ), b2NegW( c->normalImpulse1 ) );
		c->normalImpulse1 = b2AddW( c->normalImpulse1, impulse1 );
		c->totalNormalImpulse1 = b2AddW( c->totalNormalImpulse1, impulse1 );

		vn2 = b2MulAddW( vn2, k21, impulse1 );

		b2FloatW negImpulse2 = b2AddW( b2MulW( c->normalMass2, b2AddW( b2MulW( massScale2, vn2 ), velocityBias2 ) ),
									   b2MulW( impulseScale2, c->normalImpulse2 ) );
		b2FloatW impulse2 = b2MaxW( b2NegW( negImpulse2 ), b2NegW( c->normalImpulse2 ) );
		c->normalImpulse2 = b2AddW( c->normalImpulse2, impulse2 );
		c->totalNormalImpulse2 = b2AddW( c->totalNormalImpulse2, impulse2 );

		b2FloatW impulse = b2AddW( impulse1, impulse2 );
		b2FloatW Px = b2MulW( impulse, normal.X );
		b2FloatW Py = b2MulW( impulse, normal.Y );
		b2FloatW angularA = b2AddW( b2MulW( impulse1, rnA1 ), b2MulW( impulse2, rnA2 ) );
		b2FloatW angularB = b2AddW( b2MulW( impulse1, rnB1 ), b2MulW( impulse2, rnB2 ) );

		bA.v.X = b2MulSubW( bA.v.X, c->invMassA, Px );
		bA.v.Y = b2MulSubW( bA.v.Y, c->invMassA, Py );
		bA.w = b2MulSubW( bA.w, c->invIA, angularA );

		bB.v.X = b2MulAddW( bB.v.X, c->invMassB, Px );
		bB.v.Y = b2MulAddW( bB.v.Y, c->invMassB, Py );
		bB.w = b2MulAddW( bB.w, c->invIB, angularB );

		b2ScatterBodies( states, c->indexA, &bA );
		b2ScatterBodies( states, c->indexB, &bB );
	}

	b2TracyCZoneEnd( solve_contact );
}

// Solve the normal constraint, friction, and rolling resistance.
void B2_WIDE( b2SolveContacts_Wide )( b2SolverBlock block, b2StepContext* context )
{
	b2TracyCZoneNC( solve_contact, "Solve Contact", b2_colorAliceBlue, true );

	b2BodyState* states = context->states;
	b2GraphColor* color = context->graph->colors + block.colorIndex;
	b2ContactConstraintWide* constraints = color->wideConstraints;
	b2FloatW inv_h = b2SplatW( context->inv_h );
	b2FloatW zeroW = b2ZeroW();
	bool hasRolling = b2AtomicLoadInt( &context->anyRollingResistance ) != 0;
	bool hasTangentSpeed = b2AtomicLoadInt( &context->anyTangentSpeed ) != 0;

	for ( int wideIndex = block.startIndex; wideIndex < block.startIndex + block.count; ++wideIndex )
	{
		b2ContactConstraintWide* c = constraints + wideIndex;

		b2BodyStateW bA = b2GatherBodies( states, c->indexA );
		b2BodyStateW bB = b2GatherBodies( states, c->indexB );

		b2Vec2W normal = c->normal;
		b2Vec2W dp = { b2SubW( bB.dp.X, bA.dp.X ), b2SubW( bB.dp.Y, bA.dp.Y ) };

		// Phase 1: speculative separation bias and normal impulse solve.
		// Applying normal impulses directly to bA/bB before tangent solve cuts live YMM registers
		// in half and avoids precomputing the 4x4 cross-coupling terms k31..k42.
		b2FloatW velocityBias1;
		{
			// Moving anchors for current separation
			b2Vec2W rsA = b2RotateVectorW( bA.dq, c->anchorA1 );
			b2Vec2W rsB = b2RotateVectorW( bB.dq, c->anchorB1 );

			// compute current separation
			// this is subject to round-off error if the anchor is far from the body center of mass
			b2Vec2W ds = { b2AddW( dp.X, b2SubW( rsB.X, rsA.X ) ), b2AddW( dp.Y, b2SubW( rsB.Y, rsA.Y ) ) };
			b2FloatW s = b2AddW( b2DotW( normal, ds ), c->baseSeparation1 );

			// Speculative bias, positive if separated and zero if overlapped
			velocityBias1 = b2MaxW( zeroW, b2MulW( s, inv_h ) );
		}

		b2FloatW velocityBias2;
		{
			b2Vec2W rsA = b2RotateVectorW( bA.dq, c->anchorA2 );
			b2Vec2W rsB = b2RotateVectorW( bB.dq, c->anchorB2 );
			b2Vec2W ds = { b2AddW( dp.X, b2SubW( rsB.X, rsA.X ) ), b2AddW( dp.Y, b2SubW( rsB.Y, rsA.Y ) ) };
			b2FloatW s = b2AddW( b2DotW( normal, ds ), c->baseSeparation2 );
			velocityBias2 = b2MaxW( zeroW, b2MulW( s, inv_h ) );
		}

		b2FloatW invMassSum = b2AddW( c->invMassA, c->invMassB );

		{
			b2FloatW rnA1 = b2CrossW( c->anchorA1, normal );
			b2FloatW rnB1 = b2CrossW( c->anchorB1, normal );
			b2FloatW rnA2 = b2CrossW( c->anchorA2, normal );
			b2FloatW rnB2 = b2CrossW( c->anchorB2, normal );

			b2FloatW k21 = b2AddW( invMassSum, b2AddW( b2MulW( b2MulW( c->invIA, rnA1 ), rnA2 ),
													   b2MulW( b2MulW( c->invIB, rnB1 ), rnB2 ) ) );

			b2FloatW dn = b2DotW( b2SubVW( bB.v, bA.v ), normal );
			b2FloatW vn1 = b2AddW( dn, b2SubW( b2MulW( bB.w, rnB1 ), b2MulW( bA.w, rnA1 ) ) );
			b2FloatW vn2 = b2AddW( dn, b2SubW( b2MulW( bB.w, rnB2 ), b2MulW( bA.w, rnA2 ) ) );

			b2FloatW normalImpulse1 =
				b2MaxW( b2NegW( b2MulW( c->normalMass1, b2AddW( vn1, velocityBias1 ) ) ), b2NegW( c->normalImpulse1 ) );
			c->normalImpulse1 = b2AddW( c->normalImpulse1, normalImpulse1 );
			c->totalNormalImpulse1 = b2AddW( c->totalNormalImpulse1, normalImpulse1 );

			vn2 = b2MulAddW( vn2, k21, normalImpulse1 );

			b2FloatW normalImpulse2 =
				b2MaxW( b2NegW( b2MulW( c->normalMass2, b2AddW( vn2, velocityBias2 ) ) ), b2NegW( c->normalImpulse2 ) );
			c->normalImpulse2 = b2AddW( c->normalImpulse2, normalImpulse2 );
			c->totalNormalImpulse2 = b2AddW( c->totalNormalImpulse2, normalImpulse2 );

			b2FloatW normalImpulse = b2AddW( normalImpulse1, normalImpulse2 );
			b2FloatW Px = b2MulW( normalImpulse, normal.X );
			b2FloatW Py = b2MulW( normalImpulse, normal.Y );
			b2FloatW angularA = b2AddW( b2MulW( normalImpulse1, rnA1 ), b2MulW( normalImpulse2, rnA2 ) );
			b2FloatW angularB = b2AddW( b2MulW( normalImpulse1, rnB1 ), b2MulW( normalImpulse2, rnB2 ) );

			bA.v.X = b2MulSubW( bA.v.X, c->invMassA, Px );
			bA.v.Y = b2MulSubW( bA.v.Y, c->invMassA, Py );
			bA.w = b2MulSubW( bA.w, c->invIA, angularA );

			bB.v.X = b2MulAddW( bB.v.X, c->invMassB, Px );
			bB.v.Y = b2MulAddW( bB.v.Y, c->invMassB, Py );
			bB.w = b2MulAddW( bB.w, c->invIB, angularB );
		}

		// Phase 2: rolling resistance (only if enabled in step) and tangent friction solve.
		if ( hasRolling && b2AllZeroW( c->rollingResistance ) == false )
		{
			b2FloatW relativeW = b2SubW( bA.w, bB.w );
			b2FloatW k = b2AddW( c->invIA, c->invIB );
			b2FloatW mask = b2GreaterThanW( k, zeroW );
			b2FloatW deltaLambda = b2BlendW( zeroW, b2DivW( relativeW, k ), mask );
			b2FloatW lambda = c->rollingImpulse;
			b2FloatW maxLambda = b2MulW( c->rollingResistance, b2AddW( c->normalImpulse1, c->normalImpulse2 ) );
			c->rollingImpulse = b2SymClampW( b2AddW( lambda, deltaLambda ), maxLambda );
			deltaLambda = b2SubW( c->rollingImpulse, lambda );

			bA.w = b2MulSubW( bA.w, c->invIA, deltaLambda );
			bB.w = b2MulAddW( bB.w, c->invIB, deltaLambda );
		}

		{
			b2Vec2W tangent = b2RightPerpW( normal );
			b2FloatW rtA1 = b2CrossW( c->anchorA1, tangent );
			b2FloatW rtB1 = b2CrossW( c->anchorB1, tangent );
			b2FloatW rtA2 = b2CrossW( c->anchorA2, tangent );
			b2FloatW rtB2 = b2CrossW( c->anchorB2, tangent );

			b2FloatW k43 = b2AddW( invMassSum, b2AddW( b2MulW( b2MulW( c->invIA, rtA1 ), rtA2 ),
													   b2MulW( b2MulW( c->invIB, rtB1 ), rtB2 ) ) );

			b2FloatW dt = b2DotW( b2SubVW( bB.v, bA.v ), tangent );
			if ( hasTangentSpeed )
			{
				dt = b2SubW( dt, c->tangentSpeed );
			}

			b2FloatW vt1 = b2AddW( dt, b2SubW( b2MulW( bB.w, rtB1 ), b2MulW( bA.w, rtA1 ) ) );
			b2FloatW vt2 = b2AddW( dt, b2SubW( b2MulW( bB.w, rtB2 ), b2MulW( bA.w, rtA2 ) ) );

			b2FloatW maxFriction1 = b2MulW( c->friction, c->normalImpulse1 );
			b2FloatW tangentImpulse1 = b2NegW( b2MulW( c->tangentMass1, vt1 ) );
			tangentImpulse1 = b2MaxW( b2SubW( b2NegW( maxFriction1 ), c->tangentImpulse1 ),
									  b2MinW( tangentImpulse1, b2SubW( maxFriction1, c->tangentImpulse1 ) ) );
			c->tangentImpulse1 = b2AddW( c->tangentImpulse1, tangentImpulse1 );

			vt2 = b2MulAddW( vt2, k43, tangentImpulse1 );

			b2FloatW maxFriction2 = b2MulW( c->friction, c->normalImpulse2 );
			b2FloatW tangentImpulse2 = b2NegW( b2MulW( c->tangentMass2, vt2 ) );
			tangentImpulse2 = b2MaxW( b2SubW( b2NegW( maxFriction2 ), c->tangentImpulse2 ),
									  b2MinW( tangentImpulse2, b2SubW( maxFriction2, c->tangentImpulse2 ) ) );
			c->tangentImpulse2 = b2AddW( c->tangentImpulse2, tangentImpulse2 );

			b2FloatW tangentImpulse = b2AddW( tangentImpulse1, tangentImpulse2 );
			b2FloatW Px = b2MulW( tangentImpulse, tangent.X );
			b2FloatW Py = b2MulW( tangentImpulse, tangent.Y );
			b2FloatW angularA = b2AddW( b2MulW( tangentImpulse1, rtA1 ), b2MulW( tangentImpulse2, rtA2 ) );
			b2FloatW angularB = b2AddW( b2MulW( tangentImpulse1, rtB1 ), b2MulW( tangentImpulse2, rtB2 ) );

			bA.v.X = b2MulSubW( bA.v.X, c->invMassA, Px );
			bA.v.Y = b2MulSubW( bA.v.Y, c->invMassA, Py );
			bA.w = b2MulSubW( bA.w, c->invIA, angularA );

			bB.v.X = b2MulAddW( bB.v.X, c->invMassB, Px );
			bB.v.Y = b2MulAddW( bB.v.Y, c->invMassB, Py );
			bB.w = b2MulAddW( bB.w, c->invIB, angularB );
		}

		b2ScatterBodies( states, c->indexA, &bA );
		b2ScatterBodies( states, c->indexB, &bB );
	}

	b2TracyCZoneEnd( solve_contact );
}

void B2_WIDE( b2ApplyRestitution_Wide )( b2SolverBlock block, b2StepContext* context )
{
	b2TracyCZoneNC( restitution, "Restitution", b2_colorDodgerBlue, true );

	b2BodyState* states = context->states;
	b2GraphColor* color = context->graph->colors + block.colorIndex;
	b2ContactConstraintWide* constraints = color->wideConstraints;
	b2ContactRestitutionWide* restitutions = color->wideRestitution;
	b2FloatW inv_h = b2SplatW( context->inv_h );
	b2FloatW negRestitutionThreshold = b2SplatW( -context->world->restitutionThreshold );
	b2FloatW zeroW = b2ZeroW();
	bool propagate = context->world->enableRestitutionPropagation;

	for ( int wideIndex = block.startIndex; wideIndex < block.startIndex + block.count; ++wideIndex )
	{
		b2ContactConstraintWide* c = constraints + wideIndex;
		b2ContactRestitutionWide* r = restitutions + wideIndex;
		if ( propagate == false && b2AllZeroW( r->restitution ) )
		{
			continue;
		}

		b2BodyStateW bA = b2GatherBodies( states, c->indexA );
		b2BodyStateW bB = b2GatherBodies( states, c->indexB );

		b2FloatW restitutionMask = b2GreaterThanW( r->restitution, zeroW );
		b2FloatW normalMass1 = propagate ? c->normalMass1 : b2BlendW( zeroW, c->normalMass1, restitutionMask );
		b2FloatW normalMass2 = propagate ? c->normalMass2 : b2BlendW( zeroW, c->normalMass2, restitutionMask );
		b2Vec2W dp = { b2SubW( bB.dp.X, bA.dp.X ), b2SubW( bB.dp.Y, bA.dp.Y ) };

		{
			b2Vec2W rA = c->anchorA1;
			b2Vec2W rB = c->anchorB1;

			b2FloatW compressionImpulse = b2SubW( c->totalNormalImpulse1, r->restitutionImpulse1 );
			b2FloatW armed =
				b2AndW( b2AndW( restitutionMask, b2LessThanW( r->relativeVelocity1, negRestitutionThreshold ) ),
						b2GreaterThanW( compressionImpulse, zeroW ) );

			b2Vec2W rsA = b2RotateVectorW( bA.dq, rA );
			b2Vec2W rsB = b2RotateVectorW( bB.dq, rB );
			b2Vec2W ds = { b2AddW( dp.X, b2SubW( rsB.X, rsA.X ) ), b2AddW( dp.Y, b2SubW( rsB.Y, rsA.Y ) ) };
			b2FloatW s = b2AddW( b2DotW( c->normal, ds ), c->baseSeparation1 );

			b2FloatW specBias = b2MaxW( zeroW, b2MulW( s, inv_h ) );
			b2FloatW velocityBias = b2BlendW( specBias, b2MulW( r->restitution, r->relativeVelocity1 ), armed );

			b2FloatW dvx = b2SubW( b2SubW( bB.v.X, b2MulW( bB.w, rB.Y ) ), b2SubW( bA.v.X, b2MulW( bA.w, rA.Y ) ) );
			b2FloatW dvy = b2SubW( b2AddW( bB.v.Y, b2MulW( bB.w, rB.X ) ), b2AddW( bA.v.Y, b2MulW( bA.w, rA.X ) ) );
			b2FloatW vn = b2AddW( b2MulW( dvx, c->normal.X ), b2MulW( dvy, c->normal.Y ) );

			b2FloatW negImpulse = b2MulW( normalMass1, b2AddW( vn, velocityBias ) );

			b2FloatW newImpulse = b2MaxW( b2SubW( c->normalImpulse1, negImpulse ), zeroW );
			b2FloatW impulse = b2SubW( newImpulse, c->normalImpulse1 );

			b2FloatW approachImpulse =
				b2MinW( b2MaxW( b2NegW( b2MulW( normalMass1, vn ) ), zeroW ), b2MaxW( impulse, zeroW ) );
			b2FloatW allowance = b2SubW( b2MulW( r->restitution, b2AddW( compressionImpulse, approachImpulse ) ),
										 r->restitutionImpulse1 );
			b2FloatW maxImpulse = b2AddW( approachImpulse, b2MaxW( allowance, zeroW ) );
			impulse = b2BlendW( impulse, b2MinW( impulse, maxImpulse ), armed );

			c->normalImpulse1 = b2AddW( c->normalImpulse1, impulse );
			r->restitutionImpulse1 = b2AddW( r->restitutionImpulse1, b2SubW( impulse, approachImpulse ) );
			c->totalNormalImpulse1 = b2AddW( c->totalNormalImpulse1, impulse );

			b2FloatW Px = b2MulW( impulse, c->normal.X );
			b2FloatW Py = b2MulW( impulse, c->normal.Y );

			bA.v.X = b2MulSubW( bA.v.X, c->invMassA, Px );
			bA.v.Y = b2MulSubW( bA.v.Y, c->invMassA, Py );
			bA.w = b2MulSubW( bA.w, c->invIA, b2SubW( b2MulW( rA.X, Py ), b2MulW( rA.Y, Px ) ) );

			bB.v.X = b2MulAddW( bB.v.X, c->invMassB, Px );
			bB.v.Y = b2MulAddW( bB.v.Y, c->invMassB, Py );
			bB.w = b2MulAddW( bB.w, c->invIB, b2SubW( b2MulW( rB.X, Py ), b2MulW( rB.Y, Px ) ) );
		}

		{
			b2Vec2W rA = c->anchorA2;
			b2Vec2W rB = c->anchorB2;

			b2FloatW compressionImpulse = b2SubW( c->totalNormalImpulse2, r->restitutionImpulse2 );
			b2FloatW armed =
				b2AndW( b2AndW( restitutionMask, b2LessThanW( r->relativeVelocity2, negRestitutionThreshold ) ),
						b2GreaterThanW( compressionImpulse, zeroW ) );

			b2Vec2W rsA = b2RotateVectorW( bA.dq, rA );
			b2Vec2W rsB = b2RotateVectorW( bB.dq, rB );
			b2Vec2W ds = { b2AddW( dp.X, b2SubW( rsB.X, rsA.X ) ), b2AddW( dp.Y, b2SubW( rsB.Y, rsA.Y ) ) };
			b2FloatW s = b2AddW( b2DotW( c->normal, ds ), c->baseSeparation2 );

			b2FloatW specBias = b2MaxW( zeroW, b2MulW( s, inv_h ) );
			b2FloatW velocityBias = b2BlendW( specBias, b2MulW( r->restitution, r->relativeVelocity2 ), armed );

			b2FloatW dvx = b2SubW( b2SubW( bB.v.X, b2MulW( bB.w, rB.Y ) ), b2SubW( bA.v.X, b2MulW( bA.w, rA.Y ) ) );
			b2FloatW dvy = b2SubW( b2AddW( bB.v.Y, b2MulW( bB.w, rB.X ) ), b2AddW( bA.v.Y, b2MulW( bA.w, rA.X ) ) );
			b2FloatW vn = b2AddW( b2MulW( dvx, c->normal.X ), b2MulW( dvy, c->normal.Y ) );

			b2FloatW negImpulse = b2MulW( normalMass2, b2AddW( vn, velocityBias ) );

			b2FloatW newImpulse = b2MaxW( b2SubW( c->normalImpulse2, negImpulse ), zeroW );
			b2FloatW impulse = b2SubW( newImpulse, c->normalImpulse2 );

			b2FloatW approachImpulse =
				b2MinW( b2MaxW( b2NegW( b2MulW( normalMass2, vn ) ), zeroW ), b2MaxW( impulse, zeroW ) );
			b2FloatW allowance = b2SubW( b2MulW( r->restitution, b2AddW( compressionImpulse, approachImpulse ) ),
										 r->restitutionImpulse2 );
			b2FloatW maxImpulse = b2AddW( approachImpulse, b2MaxW( allowance, zeroW ) );
			impulse = b2BlendW( impulse, b2MinW( impulse, maxImpulse ), armed );

			c->normalImpulse2 = b2AddW( c->normalImpulse2, impulse );
			r->restitutionImpulse2 = b2AddW( r->restitutionImpulse2, b2SubW( impulse, approachImpulse ) );
			c->totalNormalImpulse2 = b2AddW( c->totalNormalImpulse2, impulse );

			b2FloatW Px = b2MulW( impulse, c->normal.X );
			b2FloatW Py = b2MulW( impulse, c->normal.Y );

			bA.v.X = b2MulSubW( bA.v.X, c->invMassA, Px );
			bA.v.Y = b2MulSubW( bA.v.Y, c->invMassA, Py );
			bA.w = b2MulSubW( bA.w, c->invIA, b2SubW( b2MulW( rA.X, Py ), b2MulW( rA.Y, Px ) ) );

			bB.v.X = b2MulAddW( bB.v.X, c->invMassB, Px );
			bB.v.Y = b2MulAddW( bB.v.Y, c->invMassB, Py );
			bB.w = b2MulAddW( bB.w, c->invIB, b2SubW( b2MulW( rB.X, Py ), b2MulW( rB.Y, Px ) ) );
		}

		b2ScatterBodies( states, c->indexA, &bA );
		b2ScatterBodies( states, c->indexB, &bB );
	}

	b2TracyCZoneEnd( restitution );
}

// I tried adding this to the last relax iterations but it was slower.
//
// Runs as a flat parallel-for over the whole wide constraint range. Per-color
// contact sims are looked up through the prepareSpans cursor rather than the
// block's colorIndex, matching the layout of b2PrepareContacts_Wide.
//
// I could store the manifold pointer in the b2ContactConstraintWide to simplify
// this. But it is important to keep the constraint small.
void B2_WIDE( b2StoreImpulses_Wide )( b2SolverBlock block, b2StepContext* context, int workerIndex )
{
	b2TracyCZoneNC( store_impulses, "Store", b2_colorFireBrick, true );

	b2World* world = context->world;
	const b2ContactPrepareSpan* spans = context->contactPrepareSpans;
	b2TaskContext* taskContext = world->taskContexts.data + workerIndex;
	b2BitSet* hitEventBitSet = &taskContext->hitEventBitSet;
	bool hasHitEvents = taskContext->hasHitEvents;
	bool checkHitEvents = b2AtomicLoadInt( &context->anyHitEvents ) != 0;
	float negHitThreshold = -world->hitEventThreshold;

	int chunkIndex = block.startIndex;
	int chunkCount = context->contactChunkCount;
	int workerCount = context->workerCount;
	int activeColorCount = context->activeColorCount;

	for ( int colorIndex = 0; colorIndex < activeColorCount; ++colorIndex )
	{
		int localStart, localEnd;

		bool haveRange =
			b2GetContactChunkRange( chunkIndex, chunkCount, workerCount, spans[colorIndex].blockSize,
									spans[colorIndex].blockCount, spans[colorIndex].wideCount, &localStart, &localEnd );

		if ( haveRange == false )
		{
			continue;
		}

		int colorContactCount = spans[colorIndex].count;
		b2ContactSim* contactSims = spans[colorIndex].contacts;
		const b2ContactConstraintWide* colorWide = spans[colorIndex].wideConstraints;

		for ( int localWideIndex = localStart; localWideIndex < localEnd; ++localWideIndex )
		{
			const b2ContactConstraintWide* c = colorWide + localWideIndex;
			const float* rollingImpulse = (float*)&c->rollingImpulse;
			const float* normalImpulse1 = (float*)&c->normalImpulse1;
			const float* normalImpulse2 = (float*)&c->normalImpulse2;
			const float* tangentImpulse1 = (float*)&c->tangentImpulse1;
			const float* tangentImpulse2 = (float*)&c->tangentImpulse2;
			const float* totalNormalImpulse1 = (float*)&c->totalNormalImpulse1;
			const float* totalNormalImpulse2 = (float*)&c->totalNormalImpulse2;

			int baseIndex = B2_SIMD_WIDTH * localWideIndex;
			int laneCount = b2MinInt( B2_SIMD_WIDTH, colorContactCount - baseIndex );

			if ( checkHitEvents == false )
			{
				for ( int laneIndex = 0; laneIndex < laneCount; ++laneIndex )
				{
					b2Manifold* m = &contactSims[baseIndex + laneIndex].manifold;
					m->rollingImpulse = rollingImpulse[laneIndex];

					m->points[0].normalImpulse = normalImpulse1[laneIndex];
					m->points[0].tangentImpulse = tangentImpulse1[laneIndex];
					m->points[0].totalNormalImpulse = totalNormalImpulse1[laneIndex];

					m->points[1].normalImpulse = normalImpulse2[laneIndex];
					m->points[1].tangentImpulse = tangentImpulse2[laneIndex];
					m->points[1].totalNormalImpulse = totalNormalImpulse2[laneIndex];
				}
			}
			else
			{
				for ( int laneIndex = 0; laneIndex < laneCount; ++laneIndex )
				{
					b2ContactSim* contactSim = contactSims + baseIndex + laneIndex;
					b2Manifold* m = &contactSim->manifold;
					m->rollingImpulse = rollingImpulse[laneIndex];

					m->points[0].normalImpulse = normalImpulse1[laneIndex];
					m->points[0].tangentImpulse = tangentImpulse1[laneIndex];
					m->points[0].totalNormalImpulse = totalNormalImpulse1[laneIndex];

					m->points[1].normalImpulse = normalImpulse2[laneIndex];
					m->points[1].tangentImpulse = tangentImpulse2[laneIndex];
					m->points[1].totalNormalImpulse = totalNormalImpulse2[laneIndex];

					// Check for hit events to speed up serial processing later in the step
					if ( ( contactSim->simFlags & b2_simEnableHitEvent ) != 0 )
					{
						for ( int k = 0; k < contactSim->manifold.pointCount; ++k )
						{
							b2ManifoldPoint* mp = m->points + k;

							// Need to check total impulse because the point may be speculative and not colliding
							if ( mp->normalVelocity < negHitThreshold && mp->totalNormalImpulse > 0.0f )
							{
								b2SetBit( hitEventBitSet, contactSim->contactId );
								hasHitEvents = true;
								break;
							}
						}
					}
				}
			}
		}
	}

	taskContext->hasHitEvents = hasHitEvents;

	b2TracyCZoneEnd( store_impulses );
}

void B2_WIDE( b2IntegratePositions_Wide )( b2SolverBlock block, b2StepContext* context )
{
	b2TracyCZoneNC( integrate_positions, "IntPos", b2_colorDarkSeaGreen, true );

	B2_VALIDATE( block.startIndex + block.count <= context->world->solverSets.data[b2_awakeSet].bodyStates.count );

	b2BodyState* states = context->states;
	float h = context->h;
	float maxLinearSpeed = context->maxLinearVelocity;
	float maxAngularSpeed = B2_MAX_ROTATION * context->inv_dt;
	float maxLinearSpeedSquared = maxLinearSpeed * maxLinearSpeed;
	float maxAngularSpeedSquared = maxAngularSpeed * maxAngularSpeed;

	int i = block.startIndex;
	int end = block.startIndex + block.count;

#if B2_SIMD_WIDTH == 8
	b2FloatW zeroW = b2ZeroW();
	b2FloatW oneW = b2SplatW( 1.0f );
	b2FloatW hW = b2SplatW( h );
	b2FloatW maxLinSqW = b2SplatW( maxLinearSpeedSquared );
	b2FloatW maxAngSqW = b2SplatW( maxAngularSpeedSquared );

	for ( ; i + 8 <= end; i += 8 )
	{
		b2FloatW b0 = _mm256_load_ps( (const float*)( states + i + 0 ) );
		b2FloatW b1 = _mm256_load_ps( (const float*)( states + i + 1 ) );
		b2FloatW b2 = _mm256_load_ps( (const float*)( states + i + 2 ) );
		b2FloatW b3 = _mm256_load_ps( (const float*)( states + i + 3 ) );
		b2FloatW b4 = _mm256_load_ps( (const float*)( states + i + 4 ) );
		b2FloatW b5 = _mm256_load_ps( (const float*)( states + i + 5 ) );
		b2FloatW b6 = _mm256_load_ps( (const float*)( states + i + 6 ) );
		b2FloatW b7 = _mm256_load_ps( (const float*)( states + i + 7 ) );

		b2FloatW t0 = _mm256_unpacklo_ps( b0, b1 );
		b2FloatW t1 = _mm256_unpackhi_ps( b0, b1 );
		b2FloatW t2 = _mm256_unpacklo_ps( b2, b3 );
		b2FloatW t3 = _mm256_unpackhi_ps( b2, b3 );
		b2FloatW t4 = _mm256_unpacklo_ps( b4, b5 );
		b2FloatW t5 = _mm256_unpackhi_ps( b4, b5 );
		b2FloatW t6 = _mm256_unpacklo_ps( b6, b7 );
		b2FloatW t7 = _mm256_unpackhi_ps( b6, b7 );
		b2FloatW tt0 = _mm256_shuffle_ps( t0, t2, _MM_SHUFFLE( 1, 0, 1, 0 ) );
		b2FloatW tt1 = _mm256_shuffle_ps( t0, t2, _MM_SHUFFLE( 3, 2, 3, 2 ) );
		b2FloatW tt2 = _mm256_shuffle_ps( t1, t3, _MM_SHUFFLE( 1, 0, 1, 0 ) );
		b2FloatW tt3 = _mm256_shuffle_ps( t1, t3, _MM_SHUFFLE( 3, 2, 3, 2 ) );
		b2FloatW tt4 = _mm256_shuffle_ps( t4, t6, _MM_SHUFFLE( 1, 0, 1, 0 ) );
		b2FloatW tt5 = _mm256_shuffle_ps( t4, t6, _MM_SHUFFLE( 3, 2, 3, 2 ) );
		b2FloatW tt6 = _mm256_shuffle_ps( t5, t7, _MM_SHUFFLE( 1, 0, 1, 0 ) );
		b2FloatW tt7 = _mm256_shuffle_ps( t5, t7, _MM_SHUFFLE( 3, 2, 3, 2 ) );

		b2FloatW vx = _mm256_permute2f128_ps( tt0, tt4, 0x20 );
		b2FloatW vy = _mm256_permute2f128_ps( tt1, tt5, 0x20 );
		b2FloatW w = _mm256_permute2f128_ps( tt2, tt6, 0x20 );
		b2FloatW dpx = _mm256_permute2f128_ps( tt0, tt4, 0x31 );
		b2FloatW dpy = _mm256_permute2f128_ps( tt1, tt5, 0x31 );
		b2FloatW dqc = _mm256_permute2f128_ps( tt2, tt6, 0x31 );
		b2FloatW dqs = _mm256_permute2f128_ps( tt3, tt7, 0x31 );

		b2FloatW v2 = b2AddW( b2MulW( vx, vx ), b2MulW( vy, vy ) );
		b2FloatW w2 = b2MulW( w, w );
		b2FloatW overSpeed = _mm256_or_ps( b2GreaterThanW( v2, maxLinSqW ), b2GreaterThanW( w2, maxAngSqW ) );

		if ( b2AnyTrueW( overSpeed ) )
		{
			for ( int k = 0; k < 8; ++k )
			{
				b2BodyState* state = states + i + k;
				b2Vec2 v = state->linearVelocity;
				float wk = state->angularVelocity;

				// Clamp to max linear speed
				if ( b2Dot( v, v ) > maxLinearSpeedSquared )
				{
					float ratio = maxLinearSpeed / b2Length( v );
					v = b2MulSV( ratio, v );
					state->flags |= b2_isSpeedCapped;
				}

				// Clamp to max angular speed
				if ( wk * wk > maxAngularSpeedSquared && ( state->flags & b2_allowFastRotation ) == 0 )
				{
					float ratio = maxAngularSpeed / b2AbsFloat( wk );
					wk *= ratio;
					state->flags |= b2_isSpeedCapped;
				}

				state->linearVelocity = v;
				state->angularVelocity = wk;
				state->deltaPosition = b2MulAdd( state->deltaPosition, h, v );
				state->deltaRotation = b2IntegrateRotation( state->deltaRotation, h * wk );
			}
			continue;
		}

		dpx = b2MulAddW( dpx, hW, vx );
		dpy = b2MulAddW( dpy, hW, vy );

		b2FloatW da = b2MulW( hW, w );
		b2FloatW c2 = b2MulSubW( dqc, da, dqs );
		b2FloatW s2 = b2MulAddW( dqs, da, dqc );
		b2FloatW mag = _mm256_sqrt_ps( b2AddW( b2MulW( s2, s2 ), b2MulW( c2, c2 ) ) );
		b2FloatW invMag = b2BlendW( zeroW, b2DivW( oneW, mag ), b2GreaterThanW( mag, zeroW ) );
		dqc = b2MulW( c2, invMag );
		dqs = b2MulW( s2, invMag );

		// Transpose [dpx, dpy, dqc, dqs] within each 128-bit lane and store high 16 bytes
		b2FloatW o0 = _mm256_unpacklo_ps( dpx, dpy );
		b2FloatW o1 = _mm256_unpackhi_ps( dpx, dpy );
		b2FloatW o2 = _mm256_unpacklo_ps( dqc, dqs );
		b2FloatW o3 = _mm256_unpackhi_ps( dqc, dqs );

		b2FloatW r04 = _mm256_shuffle_ps( o0, o2, _MM_SHUFFLE( 1, 0, 1, 0 ) );
		b2FloatW r15 = _mm256_shuffle_ps( o0, o2, _MM_SHUFFLE( 3, 2, 3, 2 ) );
		b2FloatW r26 = _mm256_shuffle_ps( o1, o3, _MM_SHUFFLE( 1, 0, 1, 0 ) );
		b2FloatW r37 = _mm256_shuffle_ps( o1, o3, _MM_SHUFFLE( 3, 2, 3, 2 ) );

		_mm_store_ps( (float*)( states + i + 0 ) + 4, _mm256_castps256_ps128( r04 ) );
		_mm_store_ps( (float*)( states + i + 1 ) + 4, _mm256_castps256_ps128( r15 ) );
		_mm_store_ps( (float*)( states + i + 2 ) + 4, _mm256_castps256_ps128( r26 ) );
		_mm_store_ps( (float*)( states + i + 3 ) + 4, _mm256_castps256_ps128( r37 ) );
		_mm_store_ps( (float*)( states + i + 4 ) + 4, _mm256_extractf128_ps( r04, 1 ) );
		_mm_store_ps( (float*)( states + i + 5 ) + 4, _mm256_extractf128_ps( r15, 1 ) );
		_mm_store_ps( (float*)( states + i + 6 ) + 4, _mm256_extractf128_ps( r26, 1 ) );
		_mm_store_ps( (float*)( states + i + 7 ) + 4, _mm256_extractf128_ps( r37, 1 ) );
	}
#endif

	for ( ; i < end; ++i )
	{
		b2BodyState* state = states + i;

		b2Vec2 v = state->linearVelocity;
		float w = state->angularVelocity;

		// Clamp to max linear speed
		if ( b2Dot( v, v ) > maxLinearSpeedSquared )
		{
			float ratio = maxLinearSpeed / b2Length( v );
			v = b2MulSV( ratio, v );
			state->flags |= b2_isSpeedCapped;
		}

		// Clamp to max angular speed
		if ( w * w > maxAngularSpeedSquared && ( state->flags & b2_allowFastRotation ) == 0 )
		{
			float ratio = maxAngularSpeed / b2AbsFloat( w );
			w *= ratio;
			state->flags |= b2_isSpeedCapped;
		}

		state->linearVelocity = v;
		state->angularVelocity = w;
		state->deltaPosition = b2MulAdd( state->deltaPosition, h, state->linearVelocity );
		state->deltaRotation = b2IntegrateRotation( state->deltaRotation, h * state->angularVelocity );
	}

	b2TracyCZoneEnd( integrate_positions );
}
