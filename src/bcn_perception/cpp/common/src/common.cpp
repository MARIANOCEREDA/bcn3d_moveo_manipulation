#include "bcn_perception/common/common.hpp"

#include <cmath>
#include <stdexcept>

namespace bcn_perception
{
    AxisLimits to_axis_limits(const std::string & axis, const std::vector<double> & lims)
    {
        if (lims.size() != 2) {
            throw std::invalid_argument(
                axis + " limits must have exactly 2 values [min, max], got " + std::to_string(lims.size()));
        }
        if (std::isnan(lims[0]) || std::isnan(lims[1])) {
            throw std::invalid_argument(axis + " limits must not be NaN");
        }
        if (lims[0] >= lims[1]) {
            throw std::invalid_argument(
                axis + " limits must satisfy min < max, got [" + std::to_string(lims[0]) + ", " +
                std::to_string(lims[1]) + "]");
        }
        return AxisLimits{lims[0], lims[1]};
    }
} // namespace bcn_perception
