// SPDX-FileCopyrightText: 2022 Ryuichi Ueda ryuichiueda@gmail.com
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "gnss_emcl2/Scan.h"

#include <cmath>

namespace gnss_emcl2
{
Scan & Scan::operator=(const Scan & s)
{
	if (this == &s) {
		return *this;
	}

	seq_ = s.seq_;
	scan_increment_ = s.scan_increment_;
	angle_max_ = s.angle_max_;
	angle_min_ = s.angle_min_;
	angle_increment_ = s.angle_increment_;
	range_max_ = s.range_max_;
	range_min_ = s.range_min_;

	// It's not thread safe.
	ranges_.clear();
	copy(s.ranges_.begin(), s.ranges_.end(), back_inserter(ranges_));

	return *this;
}

int Scan::countValidBeams(double * rate)
{
	int ans = 0;
	for (size_t i = 0; i < ranges_.size(); i += scan_increment_) {
		if (valid(ranges_[i])) {
			ans++;
		}
	}

	if (rate != NULL) {
		*rate = static_cast<double>(ans) / ranges_.size() * scan_increment_;
	}

	return ans;
}

bool Scan::valid(double range) const
{
	return valid(range, range_min_, range_max_);
}

bool Scan::valid(double range, double minimum, double maximum)
{
	return std::isfinite(range) && minimum <= range && range <= maximum;
}

}  // namespace gnss_emcl2
