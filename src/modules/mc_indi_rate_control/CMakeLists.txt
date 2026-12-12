px4_add_module(
	MODULE modules__mc_indi_rate_control
	MAIN mc_indi_rate_control
	COMPILE_FLAGS
		${MAX_CUSTOM_OPT_LEVEL}
	SRCS
		McIndiRateControl.cpp
		McIndiRateControl.hpp
		IndiRateCore.hpp
	MODULE_CONFIG
		module.yaml
	)
