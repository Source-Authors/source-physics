// Copyright (C) Ipion Software GmbH 1999-2000. All rights reserved.

#include <ivp_physics.hxx>

#define IVP_QUAT_DELTA 1e-6f // error tolerance

void IVP_U_Quat::get_angles( IVP_U_Float_Point *angles_out )
{
	// Fix: a quaternion that is only unit up to rounding (|x| = 1.0000001) made asin return NaN.
	const auto clamp1 = []( IVP_DOUBLE v )
	{
		return v > 1.0 ? 1.0 : ( v < -1.0 ? -1.0 : v );
	};
	const IVP_DOUBLE f = 2.0;
	angles_out->k[0] = static_cast< IVP_FLOAT >( f * IVP_Inline_Math::asind( clamp1( x ) ) );
	angles_out->k[1] = static_cast< IVP_FLOAT >( f * IVP_Inline_Math::asind( clamp1( y ) ) );
	angles_out->k[2] = static_cast< IVP_FLOAT >( f * IVP_Inline_Math::asind( clamp1( z ) ) );
}

void IVP_U_Quat::set_fast_multiple( const IVP_U_Point *angles,
                                    IVP_DOUBLE         factor )
{
	IVP_DOUBLE f = factor * .5f;
	x = IVP_Inline_Math::sind( angles->k[0] * f );
	y = IVP_Inline_Math::sind( angles->k[1] * f );
	z = IVP_Inline_Math::sind( angles->k[2] * f );

	IVP_DOUBLE n = x * x + y * y + z * z;                             //@@CB
	w = IVP_Inline_Math::sqrtd( 1.0f - ( ( n > 1.0f ) ? 1.0f : n ) ); //@@CB
																	  //	w = IVP_Inline_Math::sqrtd(1.0f - n);
}

inline IVP_FLOAT ivp_very_fast_sin( IVP_FLOAT x )
{
	return x - x * x * x * ( 1.0f / 6.0f );
}

void IVP_U_Quat::set_very_fast_multiple( const IVP_U_Float_Point *angles,
                                         IVP_DOUBLE               factor )
{
	IVP_DOUBLE f = factor * .5f;
	x = ivp_very_fast_sin( angles->k[0] * f );
	y = ivp_very_fast_sin( angles->k[1] * f );
	z = ivp_very_fast_sin( angles->k[2] * f );
	w = IVP_Inline_Math::sqrtd( 1.0f - ( x * x + y * y + z * z ) );
}

void IVP_U_Quat::set_fast_multiple_with_clip( const IVP_U_Float_Point *angles,
                                              IVP_DOUBLE               factor )
{
	IVP_DOUBLE f = factor * .5f;
	x = IVP_Inline_Math::ivp_sinf( angles->k[0] * f );
	y = IVP_Inline_Math::ivp_sinf( angles->k[1] * f );
	z = IVP_Inline_Math::ivp_sinf( angles->k[2] * f );

	IVP_DOUBLE qlen = x * x + y * y + z * z;
	if ( qlen > 1.0f )
	{ // reverse quat needed
		IVP_DOUBLE ilen = ( 1.0f - P_RES_EPS ) / IVP_Inline_Math::sqrtd( qlen );
		x *= ilen;
		y *= ilen;
		z *= ilen;
		qlen = x * x + y * y + z * z;
	}
	w = IVP_Inline_Math::sqrtd( 1.0f - qlen );
}

void IVP_U_Quat::set( IVP_DOUBLE rot_x, IVP_DOUBLE rot_y, IVP_DOUBLE rot_z )
{
	IVP_DOUBLE f = .5f;
	x = IVP_Inline_Math::sind( rot_x * f );
	y = IVP_Inline_Math::sind( rot_y * f );
	z = IVP_Inline_Math::sind( rot_z * f );
	w = IVP_Inline_Math::sqrtd( 1.0f - ( x * x + y * y + z * z ) );
}

// ---------------------------------------------------------------------------------------------
// Quaternion <-> rotation matrix. CONVENTIONS (kept exactly as they always were):
//
//  set_matrix( IVP_U_Matrix3 * )   writes R with set_elem( row, col ), R * v rotates the column
//  set_matrix( m[4][4] )           vector v by the quaternion; m[row][col], 4th row / column = identity.
//                                  Both write the SAME values (they now share one computation).
//  set_quaternion( IVP_U_Matrix3 * ) reads that layout: exact inverse of set_matrix( Matrix3 ), result normized.
//  set_quaternion( m[4][4] )       LEGACY: reads the TRANSPOSED layout m[col][row] (a matrix stored
//                                  "OpenGL column major") and does NOT normize the result.
//
//  => set_quaternion( m ) applied to the output of set_matrix( m ) returns the CONJUGATE quaternion
//     (the inverse rotation). This asymmetry is intentional/historical and callers may depend on
//     it, so it is documented here instead of changed. For a round trip use the IVP_U_Matrix3 pair,
//     or pass the transposed matrix.
// ---------------------------------------------------------------------------------------------
namespace
{
// The nine rotation matrix elements of the quaternion, e[row][col].
struct Quat_Rotation
{
	IVP_DOUBLE e[3][3];
};

[[nodiscard]] inline Quat_Rotation rotation_from_quat( const IVP_U_Quat &quat )
{
	const IVP_DOUBLE x2 = quat.x + quat.x;
	const IVP_DOUBLE y2 = quat.y + quat.y;
	const IVP_DOUBLE z2 = quat.z + quat.z;
	const IVP_DOUBLE xx = quat.x * x2;
	const IVP_DOUBLE xy = quat.x * y2;
	const IVP_DOUBLE xz = quat.x * z2;
	const IVP_DOUBLE yy = quat.y * y2;
	const IVP_DOUBLE yz = quat.y * z2;
	const IVP_DOUBLE zz = quat.z * z2;
	const IVP_DOUBLE wx = quat.w * x2;
	const IVP_DOUBLE wy = quat.w * y2;
	const IVP_DOUBLE wz = quat.w * z2;

	Quat_Rotation r;
	r.e[0][0] = 1.0f - ( yy + zz );
	r.e[0][1] = xy - wz;
	r.e[0][2] = xz + wy;

	r.e[1][0] = xy + wz;
	r.e[1][1] = 1.0f - ( xx + zz );
	r.e[1][2] = yz - wx;

	r.e[2][0] = xz - wy;
	r.e[2][1] = yz + wx;
	r.e[2][2] = 1.0f - ( xx + yy );
	return r;
}

// Quaternion from a rotation matrix, m( row, col ) returns one element. Both set_quaternion()
// overloads are this function (they differ only in how m( row, col ) reads the matrix and in
// Normize); the arithmetic, including its order, is exactly what the two hand written copies did.
template< bool Normize, typename Matrix_Element >
void quat_from_rotation( IVP_U_Quat *quat, const Matrix_Element &m )
{
	const IVP_DOUBLE tr = m( 0, 0 ) + m( 1, 1 ) + m( 2, 2 );

	// check the diagonal
	if ( tr > 0.0f )
	{
		IVP_DOUBLE s = IVP_Inline_Math::sqrtd( tr + 1.0f );

		quat->w = 0.5f * s;

		s = 0.5f / s;

		quat->x = ( m( 2, 1 ) - m( 1, 2 ) ) * s;
		quat->y = ( m( 0, 2 ) - m( 2, 0 ) ) * s;
		quat->z = ( m( 1, 0 ) - m( 0, 1 ) ) * s;
	}
	else
	{
		// diagonal is negative
		constexpr int nxt[3] = { 1, 2, 0 };

		int i = 0;

		if ( m( 1, 1 ) > m( 0, 0 ) )
			i = 1;
		if ( m( 2, 2 ) > m( i, i ) )
			i = 2;

		const int j = nxt[i];
		const int k = nxt[j];

		IVP_DOUBLE s = IVP_Inline_Math::sqrtd( m( i, i ) - ( m( j, j ) + m( k, k ) ) + 1.0f );

		IVP_DOUBLE q[4];
		q[i] = s * 0.5f;

		if ( s != 0.0f )
			s = 0.5f / s; // knappe Abfrage?

		q[3] = ( m( k, j ) - m( j, k ) ) * s;
		q[j] = ( m( j, i ) + m( i, j ) ) * s;
		q[k] = ( m( k, i ) + m( i, k ) ) * s;

		quat->x = q[0];
		quat->y = q[1];
		quat->z = q[2];
		quat->w = q[3];
	}

	if constexpr ( Normize )
		quat->normize_quat();
}
} // namespace

void IVP_U_Quat::set_matrix( IVP_DOUBLE m[4][4] ) const
{
	const Quat_Rotation r = rotation_from_quat( *this );

	for ( int row = 0; row < 3; row++ )
	{
		m[row][0] = r.e[row][0];
		m[row][1] = r.e[row][1];
		m[row][2] = r.e[row][2];
		m[row][3] = 0.0f;
	}

	m[3][0] = 0.0f;
	m[3][1] = 0.0f;
	m[3][2] = 0.0f;
	m[3][3] = 1.0f;
}

void IVP_U_Quat::set_matrix( IVP_U_Matrix3 *mat ) const
{
	const Quat_Rotation r = rotation_from_quat( *this );

	for ( int row = 0; row < 3; row++ )
	{
		for ( int col = 0; col < 3; col++ )
		{
			mat->set_elem( row, col, r.e[row][col] );
		}
	}
}

// Reads the layout set_matrix( IVP_U_Matrix3 * ) writes; result is normized. See conventions above.
void IVP_U_Quat::set_quaternion( const IVP_U_Matrix3 *mat )
{
	quat_from_rotation< true >( this, [mat]( int row, int col )
	                            { return mat->get_elem( row, col ); } );
}

// LEGACY convention, unchanged: m is read TRANSPOSED (m[col][row], "remember matrix (in OGL) is
// represented in COLUMN major form") and the result is NOT normized.
void IVP_U_Quat::set_quaternion( const IVP_DOUBLE m[4][4] )
{
	quat_from_rotation< false >( this, [m]( int row, int col )
	                             { return m[col][row]; } );
}

// **************************************************************************
//  Action:	Smoothly (spherically, shortest path on a quaternion sphere)
//			interpolates between two UNIT quaternion positions
//
//		slerp(p,q,t) = (p*sin((1-t)*omega) + q*sin(t*omega)) /
// sin(omega)
//
//***********************************************************************EDOC*/

void IVP_U_Quat::set_interpolate_smoothly( const IVP_U_Quat *from,
                                           const IVP_U_Quat *to, IVP_DOUBLE t )
{
	IVP_U_Quat *res = this;

	// calc cosine
	IVP_DOUBLE cosom =
	from->x * to->x + from->y * to->y + from->z * to->z + from->w * to->w;

	// adjust signs (if necessary)
	IVP_FLOAT sign;
	if ( cosom > 0.0f )
	{
		sign = 1.0f;
	}
	else
	{
		cosom = -cosom;
		sign = -1.0f;
	}

	// calculate coefficients

	// #+# get rid of sin and cos
	if ( cosom < 1.0f - 0.001f /*IVP_QUAT_DELTA*/ )
	{ // 0.033 * 180/PI  degrees
		IVP_DOUBLE scale0, scale1;
		// standard case (slerp)
		IVP_DOUBLE omega = IVP_Inline_Math::acosd( cosom );
		IVP_DOUBLE i_sinom = 1.0f / IVP_Inline_Math::sqrtd( 1.0f - cosom * cosom );
		// IVP_DOUBLE i_sinom = 1.0f / IVP_Inline_Math::sind(omega);
		scale0 = IVP_Inline_Math::sind( ( 1.0f - t ) * omega ) * i_sinom;
		scale1 = IVP_Inline_Math::sind( t * omega ) * i_sinom * sign;
		// calculate final values
		res->x = scale0 * from->x + scale1 * to->x;
		res->y = scale0 * from->y + scale1 * to->y;
		res->z = scale0 * from->z + scale1 * to->z;
		res->w = scale0 * from->w + scale1 * to->w;
#if 0
	IVP_DOUBLE len = res->acos_quat(res);
	ivp_message("angle quat_error: %G %G %G	\n", t,cosom,  1.0f - len);
#endif
	}
	else
	{
		// "from" and "to" quaternions are very close
		//  ... so we can do a linear interpolation
		// calculate final values
		res->x = from->x + t * ( sign * to->x - from->x );
		res->y = from->y + t * ( sign * to->y - from->y );
		res->z = from->z + t * ( sign * to->z - from->z );
		res->w = from->w + t * ( sign * to->w - from->w );
		res->normize_correct_step( 3 );
	}
}

/*SDOC***********************************************************************

  Name:		set_interpolate_linear

  Action:   Linearly interpolates between two quaternion positions

  Comments: fast but not as nearly as smooth as set_interpolate_smoothly

  ***/

void IVP_U_Quat::set_interpolate_linear( const IVP_U_Quat *from,
                                         const IVP_U_Quat *to, IVP_DOUBLE t )
{
	IVP_DOUBLE to1[4];
	IVP_DOUBLE cosom;
	IVP_DOUBLE scale0, scale1;

	IVP_U_Quat *res = this;

	// calc cosine
	cosom = from->x * to->x + from->y * to->y + from->z * to->z + from->w * to->w;

	// adjust signs (if necessary)
	if ( cosom < 0.0f )
	{
		to1[0] = -to->x;
		to1[1] = -to->y;
		to1[2] = -to->z;
		to1[3] = -to->w;
	}
	else
	{
		to1[0] = to->x;
		to1[1] = to->y;
		to1[2] = to->z;
		to1[3] = to->w;
	}

	// interpolate linearly
	scale0 = 1.0f - t;
	scale1 = t;

	// calculate final values
	res->x = scale0 * from->x + scale1 * to1[0];
	res->y = scale0 * from->y + scale1 * to1[1];
	res->z = scale0 * from->z + scale1 * to1[2];
	res->w = scale0 * from->w + scale1 * to1[3];
}

/*SDOC***********************************************************************

  Name:		gluQuatNormalize_EXT

  Action:   Normalizes quaternion (i.e. w^2 + x^2 + y^2 + z^2 = 1)

  Params:   GL_QUAT* (quaternion)

***********************************************************************EDOC*/
void IVP_U_Quat::normize_quat()
{
	IVP_DOUBLE  dist, square;
	IVP_U_Quat *quat = this;
	square = quat->x * quat->x + quat->y * quat->y + quat->z * quat->z +
	quat->w * quat->w;

	if ( square > P_DOUBLE_EPS )
	{
		dist = (IVP_DOUBLE)( 1.0f / IVP_Inline_Math::sqrtd( square ) );
		quat->x *= dist;
		quat->y *= dist;
		quat->z *= dist;
		quat->w *= dist;
	}
}

void IVP_U_Quat::fast_normize_quat()
{
	IVP_DOUBLE  square;
	IVP_U_Quat *quat = this;
	square = quat->x * quat->x + quat->y * quat->y + quat->z * quat->z +
	quat->w * quat->w;
	if ( IVP_Inline_Math::fabsd( 1.0f - ( square ) ) > P_DOUBLE_RES )
	{
		IVP_DOUBLE factor = 1.5f - 0.5f * square;
		goto loop;
		while ( IVP_Inline_Math::fabsd( 1.0f - ( factor * factor * square ) ) >
		        P_DOUBLE_RES )
		{
loop:
			factor += 0.5f * ( 1.0f - ( factor * factor * square ) );
		}
		quat->x *= factor;
		quat->y *= factor;
		quat->z *= factor;
		quat->w *= factor;
	}
}

/*SDOC***********************************************************************

  Name:		gluQuatInverse_EXT

  Action:   Inverts quaternion's rotation ( q^(-1) )

  Params:   GL_QUAT* (quaternion)

  Returns:  nothing

  Comments: none
Returns the inverse of the quaternion (1/q).  check conjugate
***********************************************************************EDOC*/
void IVP_U_Quat::invert_quat()
{
	IVP_U_Quat *quat = this;
	IVP_DOUBLE  norm, invNorm;

	norm = quat->x * quat->x + quat->y * quat->y + quat->z * quat->z +
	quat->w * quat->w;

	invNorm = (IVP_DOUBLE)( 1.0f / norm );

	quat->x = -quat->x * invNorm;
	quat->y = -quat->y * invNorm;
	quat->z = -quat->z * invNorm;
	quat->w = quat->w * invNorm;
}

void IVP_U_Quat::set_invert_unit_quat( const IVP_U_Quat *q1 )
{
	IVP_U_Quat *quat = this;

	quat->x = -q1->x;
	quat->y = -q1->y;
	quat->z = -q1->z;
	quat->w = q1->w;
}

/************************************************************************

  Name:		set_from_rotation_vectors

  Action:   Constructs quaternion to rotate from one direction vector to
                        another

  Params:   GLIVP_FLOAT (x1, y1, z1 - from vector),
                        GLIVP_FLOAT (x2, y2, z2 - to vector), GL_QUAT*
(resulting quaternion)

  Returns:  nothing

  Comments: Two vectors have to be UNIT vectors (so make sure you normalize
                        them before calling this function

************************************************************************/
void IVP_U_Quat::set_from_rotation_vectors( IVP_DOUBLE x1, IVP_DOUBLE y1,
                                            IVP_DOUBLE z1, IVP_DOUBLE x2,
                                            IVP_DOUBLE y2, IVP_DOUBLE z2 )
{
	IVP_U_Quat *quat = this;
	IVP_DOUBLE  tx, ty, tz, temp, dist;

	IVP_DOUBLE cost, len, ss;

	// get dot product of two vectors
	IVP_DOUBLE s1, s2, s3;
	s2 = y2 * y1;
	s3 = z1 * z2;
	s1 = x1 * x2;
	cost = s1 + s2 + s3;

	// check if parallel
	if ( cost > 0.99999f )
	{
		quat->x = quat->y = quat->z = 0.0f;
		quat->w = 1.0f;
		return;
	}
	else if ( cost < -0.99999f )
	{ // check if opposite

		// check if we can use cross product of from vector with [1, 0, 0]
		tx = 0.0f;
		ty = x1;
		tz = -y1;

		len = IVP_Inline_Math::sqrtd( ty * ty + tz * tz );

		if ( len < IVP_QUAT_DELTA )
		{
			// nope! we need cross product of from vector with [0, 1, 0]
			tx = -z1;
			ty = 0.0f;
			tz = x1;
		}

		// normalize
		temp = tx * tx + ty * ty + tz * tz;

		dist = (IVP_DOUBLE)( 1.0f / IVP_Inline_Math::sqrtd( temp ) );

		tx *= dist;
		ty *= dist;
		tz *= dist;

		quat->x = tx;
		quat->y = ty;
		quat->z = tz;
		quat->w = 0.0f;

		return;
	}

	// ... else we can just cross two vectors

	tx = y1 * z2 - z1 * y2;
	ty = z1 * x2 - x1 * z2;
	tz = x1 * y2 - y1 * x2;

	temp = tx * tx + ty * ty + tz * tz;

	dist = (IVP_DOUBLE)( 1.0f / IVP_Inline_Math::sqrtd( temp ) );

	tx *= dist;
	ty *= dist;
	tz *= dist;

	// we have to use half-angle formulae (sin^2 t = ( 1 - cos (2t) ) /2)

	ss = (IVP_DOUBLE)IVP_Inline_Math::sqrtd( 0.5f * ( 1.0f - cost ) );

	tx *= ss;
	ty *= ss;
	tz *= ss;

	// scale the axis to get the normalized quaternion
	quat->x = tx;
	quat->y = ty;
	quat->z = tz;

	// cos^2 t = ( 1 + cos (2t) ) / 2
	// w part is cosine of half the rotation angle
	quat->w = IVP_Inline_Math::sqrtd( 0.5f * ( 1.0f + cost ) );
}

/*SDOC***********************************************************************

  Name:		gluQuatMul_EXT

  Action:   Multiplies two quaternions

  Params:   GL_QUAT ( q1 * q2 = res)

  Returns:  nothing

  Comments: NOTE: multiplication is not commutative

***********************************************************************EDOC*/
void IVP_U_Quat::set_mult_quat( const IVP_U_Quat *q1, const IVP_U_Quat *q2 )
{
	this->inline_set_mult_quat( q1, q2 );
}

/*SDOC***********************************************************************

  Name:		gluQuatDiv_EXT

  Action:   Divide two quaternions

  Params:   GL_QUAT* (q1 / q2 = res)

  Returns:  nothing

  Comments: none

***********************************************************************EDOC*/
void IVP_U_Quat::set_div_unit_quat( const IVP_U_Quat *q1, const IVP_U_Quat *q2 )
{
	IVP_U_Quat *res = this;
	IVP_U_Quat  q;
	q.set_invert_unit_quat( q2 );
	res->inline_set_mult_quat( q1, &q );
}

void IVP_U_Quat::set_invert_mult( const IVP_U_Quat *q1, const IVP_U_Quat *q2 )
{
	IVP_U_Quat *res = this;
	IVP_U_Quat  q;
	q.set_invert_unit_quat( q1 );
	res->inline_set_mult_quat( &q, q2 );
}
