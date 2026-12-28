// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

#include "draw.h"
#include "sample.h"
#include "utils.h"

#include "box2d/math_functions.h"

#include <GLFW/glfw3.h>

class ConvexHull : public Sample
{
public:
	enum
	{
		e_count = B2_MAX_POLYGON_VERTICES
	};

	explicit ConvexHull( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_context->camera.center = { 0.5f, 0.0f };
			m_context->camera.zoom = 25.0f * 0.3f;
		}

		m_generation = 0;
		m_auto = false;
		m_bulk = false;
		Generate();
	}

	void Generate()
	{
#if 0
		m_points[0] = { 5.65314484f, 0.204832315f };
		m_points[1] = {-5.65314484f, -0.204832315f };
		m_points[2] = {2.34463644f, 1.15731204f };
		m_points[3] = {0.0508846045f, 3.23230696f };
		m_points[4] = {-5.65314484f, -0.204832315f };
		m_points[5] = {-5.65314484f, -0.204832315f };
		m_points[6] = {3.73758054f, -1.11098099f };
		m_points[7] = {1.33504069f, -4.43795443f };

		m_count = e_count;
#elif 0
		m_points[0] = { -0.328125, 0.179688 };
		m_points[1] = { -0.203125, 0.304688 };
		m_points[2] = { 0.171875, 0.304688 };
		m_points[3] = { 0.359375, 0.117188 };
		m_points[4] = { 0.359375, -0.195313 };
		m_points[5] = { 0.234375, -0.320313 };
		m_points[6] = { -0.265625, -0.257813 };
		m_points[7] = { -0.328125, -0.132813 };

		b2Hull hull = b2ComputeHull( m_points, 8 );
		bool valid = b2ValidateHull( &hull );
		if ( valid == false )
		{
			assert( valid );
		}

		m_count = e_count;
#else

		float angle = B2_PI * RandomFloat();
		b2Rot r = b2MakeRot( angle );

		b2Vec2 lowerBound = { -4.0f, -4.0f };
		b2Vec2 upperBound = { 4.0f, 4.0f };

		for ( int i = 0; i < e_count; ++i )
		{
			float x = 10.0f * RandomFloat();
			float y = 10.0f * RandomFloat();

			// Clamp onto a square to help create collinearities.
			// This will stress the convex hull algorithm.
			b2Vec2 v = b2Clamp( { x, y }, lowerBound, upperBound );
			m_points[i] = b2RotateVector( r, v );
		}

		m_count = e_count;
#endif

		m_generation += 1;
	}

	void Keyboard( int key, int, int ) override
	{
		switch ( key )
		{
			case GLFW_KEY_A:
				m_auto = !m_auto;
				break;

			case GLFW_KEY_B:
				m_bulk = !m_bulk;
				break;

			case GLFW_KEY_G:
				Generate();
				break;

			default:
				break;
		}
	}

	void Step() override
	{
		Sample::Step();

		DrawScreenTextLine( "Options: generate(g), auto(a), bulk(b)" );

		b2Hull hull;
		bool valid = false;
		float milliseconds = 0.0f;

		if ( m_bulk )
		{
#if 1
			// defect hunting
			for ( int i = 0; i < 10000; ++i )
			{
				Generate();
				hull = b2ComputeHull( m_points, m_count );
				if ( hull.count == 0 )
				{
					// m_bulk = false;
					// break;
					continue;
				}

				valid = b2ValidateHull( &hull );
				if ( valid == false || m_bulk == false )
				{
					m_bulk = false;
					break;
				}
			}
#else
			// performance
			Generate();
			b2Timer timer;
			for ( int i = 0; i < 1000000; ++i )
			{
				hull = b2ComputeHull( m_points, m_count );
			}
			valid = hull.count > 0;
			milliseconds = timer.GetMilliseconds();
#endif
		}
		else
		{
			if ( m_auto )
			{
				Generate();
			}

			hull = b2ComputeHull( m_points, m_count );
			if ( hull.count > 0 )
			{
				valid = b2ValidateHull( &hull );
				if ( valid == false )
				{
					m_auto = false;
				}
			}
		}

		if ( valid == false )
		{
			DrawScreenTextLine( "generation = %d, FAILED", m_generation );
		}
		else
		{
			DrawScreenTextLine( "generation = %d, count = %d", m_generation, hull.count );
		}

		if ( milliseconds > 0.0f )
		{
			DrawScreenTextLine( "milliseconds = %g", milliseconds );
		}

		DrawPolygon( m_draw, b2WorldTransform_identity, hull.points, hull.count, b2_colorGray );

		for ( int32_t i = 0; i < m_count; ++i )
		{
			DrawPoint( m_draw, b2ToPos( m_points[i] ), 5.0f, b2_colorBlue );
			DrawString( m_draw, m_camera, b2ToPos( b2Add( m_points[i], { 0.1f, 0.1f } ) ),
						b2_colorWhite, "%d", i );
		}

		for ( int32_t i = 0; i < hull.count; ++i )
		{
			DrawPoint( m_draw, b2ToPos( hull.points[i] ), 6.0f, b2_colorGreen );
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new ConvexHull( context );
	}

	b2Vec2 m_points[B2_MAX_POLYGON_VERTICES];
	int32_t m_count;
	int32_t m_generation;
	bool m_auto;
	bool m_bulk;
};

static int sampleIndex = RegisterSample( "Geometry", "Convex Hull", ConvexHull::Create );

class ChainBuilder : public Sample
{
public:
	explicit ChainBuilder( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_context->camera.center = { 0.0f, 0.0f };
			m_context->camera.zoom = 0.5f;
		}

		m_useChain = false;

		float a = 0.5f;
		float b = 0.2f;
		float h = 0.1f;
		m_polygons[0] = b2MakeBox( a, h );
		m_polygons[1] = b2MakeOffsetBox( b, h, { 0.0f, 2.0f * h }, b2Rot_identity );

		m_chainResult = b2ComputeChains( m_polygons, 2, B2_LINEAR_SLOP );
	}

	~ChainBuilder() override
	{
		b2DestroyChains( &m_chainResult );
	}

	bool DrawControls() override
	{
		if ( ImGui::Checkbox( "Chain", &m_useChain ) )
		{
		}

		return true;
	}

	void Step() override
	{
		Sample::Step();

		if ( m_useChain )
		{
			for (int i = 0; i < m_chainResult.chainCount; ++i)
			{
				const b2ChainData* data = m_chainResult.chains + i;
				if (data->count== 0)
				{
					continue;
				}

				b2Vec2 p1 = data->points[data->count - 1];
				for (int j = 0; j < data->count; ++j)
				{
					b2Vec2 p2 = data->points[j];
					DrawLine( m_draw, b2ToPos(p1), b2ToPos(p2), b2_colorGray );
					DrawPoint( m_draw, b2ToPos( p1 ), 5.0f, b2_colorGray );
					p1 = p2;
				}
			}
		}
		else
		{
			DrawPolygon( m_draw, b2WorldTransform_identity, m_polygons[0].vertices, m_polygons[0].count, b2_colorGray );
			DrawPolygon( m_draw, b2WorldTransform_identity, m_polygons[1].vertices, m_polygons[1].count, b2_colorGray );
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new ChainBuilder( context );
	}

	b2Polygon m_polygons[2];
	b2ChainResult m_chainResult;
	bool m_useChain;
};

static int sampleChainBuilder = RegisterSample( "Geometry", "Chain Builder", ChainBuilder::Create );
