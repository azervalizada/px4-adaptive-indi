# Out-of-tree PX4 modules of px4-adaptive-indi.
# Build with: make px4_sitl_default EXTERNAL_MODULES_LOCATION=<path to this repository>
set(config_module_list_external
	modules/mc_indi_rate_control
	modules/rotor_effectiveness_estimator
	modules/fault_tolerant_allocator
	PARENT_SCOPE
)
