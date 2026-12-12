#pragma once
#include "core.hpp"
namespace mp {
// Physical-unit path serialization. Exact junction events are independent of
// the uniform sampling grid. Numerical endpoint agreement is checked by caller.
json pathOutput(Pose start,Pose goal,const Path& pieces,double spacing,
                double curvatureTolerance=1e-8,size_t maxSamples=1000000);
}
