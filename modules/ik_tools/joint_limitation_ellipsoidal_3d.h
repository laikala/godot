#pragma once

#include "core/math/math_defs.h"
#include "scene/resources/3d/joint_limitation_3d.h"

#ifdef TOOLS_ENABLED
#include "scene/resources/surface_tool.h"
#endif // TOOLS_ENABLED

class JointLimitationEllipsoidal3D : public JointLimitation3D {
	GDCLASS(JointLimitationEllipsoidal3D, JointLimitation3D);

    // The shape of our circumduction volume is defined by four elliptical cones frankensteined together
	// The user can use these params to set how far back the bone can rotate at different angles around the bone axis

	real_t theta_max_0 = Math::PI * 0.5;
	real_t theta_max_90 = Math::PI * 0.5;
	real_t theta_max_180 = Math::PI * 0.5;
	real_t theta_max_270 = Math::PI * 0.5;

private:
	real_t get_theta_max(real_t phi) const;
	Vector3 circumduction_to_cartesian(real_t r, real_t theta, real_t phi) const;

protected:
	static void _bind_methods();

	virtual Vector3 _solve(const Vector3 &p_direction) const override;

#ifdef TOOLS_ENABLED
	virtual void draw_shape(Ref<SurfaceTool> &p_surface_tool, const Transform3D &p_transform, float p_bone_length, const Color &p_color) const override;
#endif // TOOLS_ENABLED

public:
	void set_theta_max_0(real_t p_angle);
	real_t get_theta_max_0() const;

	void set_theta_max_90(real_t p_angle);
	real_t get_theta_max_90() const;

	void set_theta_max_180(real_t p_angle);
	real_t get_theta_max_180() const;

	void set_theta_max_270(real_t p_angle);
	real_t get_theta_max_270() const;
};
