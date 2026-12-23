#include "Stage.hpp"
#include "ControlStages.hpp"

extern "C" __EXPORT int ron_controller_main(int argc, char **argv)
{
	return ModuleBase::main(ron::Stage<ron::Controller>::desc, argc, argv);
}
