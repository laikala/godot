#include "register_types.h"

#include "core/object/class_db.h"
#include "joint_limitation_ellipsoidal_3d.h"

void initialize_ik_tools_module(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
	ClassDB::register_class<JointLimitationEllipsoidal3D>();
}

void uninitialize_ik_tools_module(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
   // Nothing to do here in this example.
}
