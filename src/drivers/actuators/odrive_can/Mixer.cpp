#include "Stage.hpp"
#include "ControlStages.hpp"

extern "C" __EXPORT int ron_mixer_main(int argc, char **argv)
{
	return ModuleBase::main(ron::Stage<ron::Mixer>::desc, argc, argv);
}
