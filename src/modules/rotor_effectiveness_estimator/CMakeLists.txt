px4_add_module(
	MODULE modules__rotor_effectiveness_estimator
	MAIN rotor_effectiveness_estimator
	COMPILE_FLAGS
		${MAX_CUSTOM_OPT_LEVEL}
	SRCS
		RotorEffectivenessEstimator.cpp
		RotorEffectivenessEstimator.hpp
		RotorEffectivenessRls.hpp
	MODULE_CONFIG
		module.yaml
	)
