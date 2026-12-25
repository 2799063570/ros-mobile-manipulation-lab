#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace aubo_ros_control {
// Diagnostic only. Never feed these samples into the controller or reset its watchdog.
class StoppedSamples
{
public:
    bool observe(double requested, double returned, const std::vector<double>& position,
                 double freshness)
    {
        if (position.size() != 6 || !(requested >= 0 && returned >= requested &&
            returned - requested <= freshness && returned <= 1.0) ||
            !std::all_of(position.begin(), position.end(), [](double q){ return std::isfinite(q); }))
        {
            count_ = 0;
            return false;
        }
        if (count_ && (requested <= previous_ || requested - previous_ > freshness))
            count_ = 0;
        for (std::size_t i = 0; count_ && i < position.size(); ++i)
            if (std::abs(position[i] - first_[i]) > 0.001)
                count_ = 0;
        if (!count_)
        {
            first_ = position;
            begin_ = requested;
        }
        previous_ = requested;
        return ++count_ >= 4 && requested - begin_ >= 0.1;
    }

private:
    unsigned count_{0};
    double begin_{0}, previous_{0};
    std::vector<double> first_;
};
}  // namespace aubo_ros_control
