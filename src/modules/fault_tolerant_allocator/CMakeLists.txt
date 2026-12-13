px4_add_module(
	MODULE modules__fault_tolerant_allocator
	MAIN fault_tolerant_allocator
	COMPILE_FLAGS
		${MAX_CUSTOM_OPT_LEVEL}
	SRCS
		FaultTolerantAllocator.cpp
		FaultTolerantAllocator.hpp
		QuadFaultTolerantAllocation.hpp
	MODULE_CONFIG
		module.yaml
	)
