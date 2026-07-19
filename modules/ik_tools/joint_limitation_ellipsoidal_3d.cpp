#include "joint_limitation_ellipsoidal_3d.h"

#include "core/error/error_macros.h"
#include "core/math/math_defs.h"
#include "core/math/math_funcs.h"
#include "core/math/vector2.h"
#include "core/object/class_db.h"
#include "core/string/print_string.h"
#include <array>

real_t JointLimitationEllipsoidal3D::get_theta_max(real_t phi) const {
	real_t phi_normd = Math::fmod(phi, static_cast<real_t>(Math::TAU));
	if (phi_normd < 0) {
		phi_normd += Math::TAU;
	}

	// Handle some edge cases
	if (Math::is_equal_approx(phi_normd, 0.0f)) {
		return theta_max_0;
	} else if (Math::is_equal_approx(phi_normd, static_cast<real_t>(0.5 * Math::PI))) {
		return theta_max_90;
	} else if (Math::is_equal_approx(phi_normd, static_cast<real_t>(Math::PI))) {
		return theta_max_180;
	} else if (Math::is_equal_approx(phi_normd, static_cast<real_t>(1.5 * Math::PI))) {
		return theta_max_270;
	}

	// our function here is composed of four ellipses -- one for each quadrant

	// note: this could probably be optimized if it ends up mattering

	int quadrant = static_cast<int>(phi_normd / (Math::PI * 0.5));
	real_t a = (quadrant == 0 || quadrant == 3) ? theta_max_0 : theta_max_180; // semi-major axis
	real_t b = (quadrant == 0 || quadrant == 1) ? theta_max_90 : theta_max_270; // semi-minor axis

	if (Math::is_equal_approx(a, 0.0f) || Math::is_equal_approx(b, 0.0f)) {
		// We don't have a valid ellipse in this quadrant
		return 0.0f;
	}

	// splitting off subexpressions because math is ugly in c++ :(
	real_t bcos2 = b * Math::cos(phi_normd) * b * Math::cos(phi_normd);
	real_t asin2 = a * Math::sin(phi_normd) * a * Math::sin(phi_normd);
	real_t r = (a * b) / Math::sqrt(bcos2 + asin2);

	return r;
}

Vector3 JointLimitationEllipsoidal3D::circumduction_to_cartesian(real_t r, real_t theta, real_t phi) const {
	// I don't think, therefore I write this shit
	// - John Coordinate (except in French presumably)
	const real_t x = Math::sin(theta) * Math::sin(phi);
	const real_t y = Math::cos(theta);
	const real_t z = Math::sin(theta) * Math::cos(phi);

	return r * Vector3(x, y, z);
}

void JointLimitationEllipsoidal3D::set_theta_max_0(real_t p_angle) {
	theta_max_0 = CLAMP(p_angle, 0, Math::PI);
	emit_changed();
}

real_t JointLimitationEllipsoidal3D::get_theta_max_0() const {
	return theta_max_0;
}

void JointLimitationEllipsoidal3D::set_theta_max_90(real_t p_angle) {
	theta_max_90 = CLAMP(p_angle, 0, Math::PI);
	emit_changed();
}
real_t JointLimitationEllipsoidal3D::get_theta_max_90() const {
	return theta_max_90;
}

void JointLimitationEllipsoidal3D::set_theta_max_180(real_t p_angle) {
	theta_max_180 = CLAMP(p_angle, 0, Math::PI);
	emit_changed();
}
real_t JointLimitationEllipsoidal3D::get_theta_max_180() const {
	return theta_max_180;
}

void JointLimitationEllipsoidal3D::set_theta_max_270(real_t p_angle) {
	theta_max_270 = CLAMP(p_angle, 0, Math::PI);
	emit_changed();
}
real_t JointLimitationEllipsoidal3D::get_theta_max_270() const {
	return theta_max_270;
}

void JointLimitationEllipsoidal3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_theta_max_0", "angle"), &JointLimitationEllipsoidal3D::set_theta_max_0);
	ClassDB::bind_method(D_METHOD("get_theta_max_0"), &JointLimitationEllipsoidal3D::get_theta_max_0);

	ClassDB::bind_method(D_METHOD("set_theta_max_90", "angle"), &JointLimitationEllipsoidal3D::set_theta_max_90);
	ClassDB::bind_method(D_METHOD("get_theta_max_90"), &JointLimitationEllipsoidal3D::get_theta_max_90);

	ClassDB::bind_method(D_METHOD("set_theta_max_180", "angle"), &JointLimitationEllipsoidal3D::set_theta_max_180);
	ClassDB::bind_method(D_METHOD("get_theta_max_180"), &JointLimitationEllipsoidal3D::get_theta_max_180);

	ClassDB::bind_method(D_METHOD("set_theta_max_270", "angle"), &JointLimitationEllipsoidal3D::set_theta_max_270);
	ClassDB::bind_method(D_METHOD("get_theta_max_270"), &JointLimitationEllipsoidal3D::get_theta_max_270);

	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "theta_max_0", PROPERTY_HINT_RANGE, "0,180,0.01,radians_as_degrees"), "set_theta_max_0", "get_theta_max_0");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "theta_max_90", PROPERTY_HINT_RANGE, "0,180,0.01,radians_as_degrees"), "set_theta_max_90", "get_theta_max_90");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "theta_max_180", PROPERTY_HINT_RANGE, "0,180,0.01,radians_as_degrees"), "set_theta_max_180", "get_theta_max_180");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "theta_max_270", PROPERTY_HINT_RANGE, "0,180,0.01,radians_as_degrees"), "set_theta_max_270", "get_theta_max_270");
}

Vector3 JointLimitationEllipsoidal3D::_solve(const Vector3 &p_direction) const {
	Vector3 center_axis = Vector3(0, 1, 0);
	if (p_direction.is_equal_approx(center_axis)) {
		return p_direction;
	}

    // We're working with spherical coordinates, where theta is the angle to the Y-axis, and phi is the right-handed angle around the Y-axis, starting at the Z-axis
	// i.e. physics convention with right-handed coordinates, where Y is the up vector

	// Conversions to cartesian coordinates for a vector of length r:
	// X = rsin(theta)sin(phi)
	// Y = rcos(theta)
	// Z = rsin(theta)cos(phi)

	// Conversions from cartesian coordinates
	// theta = acos(Y/r)
	// phi = atan2(X, Z)

	const Vector3 desired_pos = p_direction.normalized();
	const real_t desired_theta = Math::acos(desired_pos.y);
	const real_t phi = Math::atan2(desired_pos.x, desired_pos.z);

	real_t theta_normd = Math::fmod(desired_theta, static_cast<real_t>(Math::TAU));
	if (theta_normd < 0) {
		theta_normd += Math::TAU;
	}

	const real_t constrained_theta = CLAMP(theta_normd, 0.0f, get_theta_max(phi));
	if (Math::is_equal_approx(constrained_theta, 0.0f)) {
		return center_axis;
	}

	return circumduction_to_cartesian(1.0f, constrained_theta, phi);
}

#ifdef TOOLS_ENABLED
void JointLimitationEllipsoidal3D::draw_shape(Ref<SurfaceTool> &p_surface_tool, const Transform3D &p_transform, float p_bone_length, const Color &p_color) const {
	// Let's visualize this with a circumduction "cone"
	const int NUM_CIRCUMSCRIBING = 16;
	const int NUM_SECTIONS = 4;
	const real_t RADIUS = p_bone_length / 4.0f;
	const real_t R_STEP = RADIUS / static_cast<real_t>(NUM_SECTIONS);

	std::array<Vector2, NUM_CIRCUMSCRIBING> samples{};
	for (int i = 0; i < samples.size(); ++i) {
		real_t phi = i * (Math::TAU / static_cast<real_t>(NUM_CIRCUMSCRIBING));
		samples[i] = Vector2(get_theta_max(phi), phi);
	}

	LocalVector<Vector3> vts;
	for (int i = 0; i < NUM_SECTIONS; ++i) {
		real_t r = (i + 1) * R_STEP;

		for (int j = 0; j < samples.size(); ++j) {
			Vector3 p0 = circumduction_to_cartesian(r, samples[j][0], samples[j][1]);

			int next_idx = (j + 1) % samples.size();
			Vector3 p1 = circumduction_to_cartesian(r, samples[next_idx][0], samples[next_idx][1]);
			
			vts.push_back(p0);
			vts.push_back(p1);
		}
	}

	for (int64_t i = 0; i < vts.size(); i++) {
		p_surface_tool->set_color(p_color);
		p_surface_tool->add_vertex(p_transform.xform(vts[i]));
	}
}
#endif // TOOLS_ENABLED
