#pragma once
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <iosfwd>
void addPlanes(gtsam::NonlinearFactorGraph& graph, size_t frames, std::istream& input, std::ostream& log);
