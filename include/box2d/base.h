// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Compile-time options. Edit box2d/config.h, or define BOX2D_USER_CONFIG to
// point at your own copy.
#ifdef BOX2D_USER_CONFIG
#include BOX2D_USER_CONFIG
#endif
#include "config.h"

/// Used to indicate an unset or invalid index value.
/// @ingroup base
#define B2_NULL_INDEX ( -1 )

// clang-format off
// 
// Shared library macros
// Predefine BOX2D_EXPORT to reuse an existing export/import scheme, for example
// when compiling Box2D into another shared library.
#ifndef BOX2D_EXPORT
#if defined( _WIN32 ) && defined( box2d_EXPORTS )
	// build the Windows DLL
	#define BOX2D_EXPORT __declspec( dllexport )
#elif defined( _WIN32 ) && defined( BOX2D_DLL )
	// using the Windows DLL
	#define BOX2D_EXPORT __declspec( dllimport )
#elif defined( box2d_EXPORTS )
	// building or using the shared library
	#define BOX2D_EXPORT __attribute__( ( visibility( "default" ) ) )
#else
	// static library
	#define BOX2D_EXPORT
#endif
#endif

// C++ macros
#ifdef __cplusplus
	#define B2_API extern "C" BOX2D_EXPORT
	#define B2_INLINE inline
	#define B2_ALIGN_AS(N) alignas(N)
#if defined( _MSC_VER )
	#define B2_FORCE_INLINE __forceinline
#elif defined( __GNUC__ ) || defined( __clang__ )
	#define B2_FORCE_INLINE inline __attribute__((always_inline))
#else
	#define B2_FORCE_INLINE inline
#endif

	#define B2_LITERAL(T) T
	#define B2_ZERO_INIT {}
#else
	#define B2_API BOX2D_EXPORT
	#define B2_INLINE static inline
	#define B2_ALIGN_AS(N) _Alignas(N)

#if defined( _MSC_VER )
	#define B2_FORCE_INLINE static __forceinline
#elif defined( __GNUC__ ) || defined( __clang__ )
	#define B2_FORCE_INLINE static inline __attribute__((always_inline))
#else
	#define B2_FORCE_INLINE static inline
#endif

	// Used for C literals like (b2Vec2){1.0f, 2.0f} where C++ requires b2Vec2{1.0f, 2.0f}
	#define B2_LITERAL(T) (T)
	#define B2_ZERO_INIT {0}
#endif
// clang-format on

#if defined( BOX2D_VALIDATE ) && !defined( NDEBUG )
#define B2_ENABLE_VALIDATION 1
#else
#define B2_ENABLE_VALIDATION 0
#endif

/**
 * @defgroup base Base
 * Base functionality
 * @{
 */

/// Prototype for user allocation function
/// @param size the allocation size in bytes
/// @param alignment the required alignment, guaranteed to be a power of 2
typedef void* b2AllocCallbackFcn( size_t size, int alignment );

/// Prototype for user free function
/// @param mem the memory previously allocated through `b2AllocCallbackFcn`
/// @param size the allocation size in bytes
typedef void b2FreeCallbackFcn( void* mem, size_t size );

/// Prototype for the user assert callback. Return 0 to skip the debugger break.
typedef int b2AssertCallbackFcn( const char* condition, const char* fileName, int lineNumber );

/// Prototype for user log callback. Used to log warnings.
typedef void b2LogCallbackFcn( const char* message );

/// This allows the user to override the allocation functions. These should be set during
/// application startup.
B2_API void b2SetAllocator( b2AllocCallbackFcn* allocFcn, b2FreeCallbackFcn* freeFcn );

/// @return the total bytes allocated by Box2D
B2_API size_t b2GetByteCount( void );

/// Override the default assert function
/// @param assertFcn a non-null assert callback
B2_API void b2SetAssertCallback( b2AssertCallbackFcn* assertFcn );

/// Override the default log function
/// @param logFcn a non-null log callback
B2_API void b2SetLogCallback( b2LogCallbackFcn* logFcn );

/// Version numbering scheme.
/// See https://semver.org/
typedef struct b2Version
{
	/// Significant changes
	int major;

	/// Incremental changes
	int minor;

	/// Bug fixes
	int revision;
} b2Version;

/// Significant API and behavior changes.
#define B2_VERSION_MAJOR 3

/// API changes and features.
#define B2_VERSION_MINOR 3

/// Bug fixes. No API changes.
#define B2_VERSION_REVISION 0

/// Get the current version of Box2D
B2_API b2Version b2GetVersion( void );

/// @return true if the library was built with BOX2D_DOUBLE_PRECISION (large world mode)
B2_API bool b2IsDoublePrecision( void );

/// @return true if the current CPU has the AVX2 instruction set.
B2_API bool b2IsAVX2Available( void );

/// Box2D bases all length units on meters, but you may need different units for your game. You can
/// set this value to use different units. This should be done at application startup and only
/// modified once. Default value is 1. For example, if your game uses pixels for units you can use
/// pixels for all length values sent to Box2D. There should be no extra cost. However, Box2D has
/// some internal tolerances and thresholds that have been tuned for meters. By calling this
/// function, Box2D is able to adjust those tolerances and thresholds to improve accuracy. A good
/// rule of thumb is to pass the height of your player character to this function. So if your player
/// character is 32 pixels high, then pass 32 to this function. Then you may confidently use pixels
/// for all the length values sent to Box2D. All length values returned from Box2D will also be
/// pixels because Box2D does not do any scaling internally. However, you are now on the hook for
/// coming up with good values for gravity, density, and forces.
/// @warning This must be modified before any calls to Box2D
B2_API void b2SetLengthUnitsPerMeter( float lengthUnits );

/// Get the current length units per meter.
B2_API float b2GetLengthUnitsPerMeter( void );

#ifdef __cplusplus
/// This value is exported for efficiency. Don't modify directly.
extern "C" BOX2D_EXPORT float b2_lengthUnitsPerMeter;
#else
/// This value is exported for efficiency.
BOX2D_EXPORT extern float b2_lengthUnitsPerMeter;
#endif

//! @cond

// see https://github.com/scottt/debugbreak
#if defined( _MSC_VER )
#define B2_BREAKPOINT __debugbreak()
#elif defined( __GNUC__ ) || defined( __clang__ )
#define B2_BREAKPOINT __builtin_trap()
#else
// Unknown compiler
#include <assert.h>
#define B2_BREAKPOINT assert( 0 )
#endif

#if !defined( NDEBUG ) || defined( B2_ENABLE_ASSERT )
B2_API int b2InternalAssert( const char* condition, const char* fileName, int lineNumber );
#define B2_ASSERT( condition )                                                                     \
	( (void)( ( !!( condition ) ) ||                                                               \
			  ( b2InternalAssert( #condition, __FILE__, (int)( __LINE__ ) ), 0 ) ) )
#else
#define B2_ASSERT( ... ) ( (void)0 )
#endif

// Validation is used in debug builds
#if B2_ENABLE_VALIDATION
#define B2_VALIDATE( condition ) B2_ASSERT( condition )
#else
#define B2_VALIDATE( ... ) ( (void)0 )
#endif

//! @endcond

/// Get the absolute number of system ticks. The value is platform specific.
B2_API uint64_t b2GetTicks( void );

/// Get the milliseconds passed from an initial tick value.
B2_API float b2GetMilliseconds( uint64_t ticks );

/// Get the milliseconds passed from an initial tick value. Resets the passed in value to the
/// current tick value.
B2_API float b2GetMillisecondsAndReset( uint64_t* ticks );

/// Yield to be used in a busy loop.
B2_API void b2Yield( void );

/// Starting hash value.
#define B2_HASH_INIT 5381

/// Simple djb2 hash function for determinism testing
B2_API uint32_t b2Hash( uint32_t hash, const uint8_t* data, int count );

/**@}*/
