/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2026, Raspberry Pi Ltd
 *
 * Lens iris (aperture) control
 *
 * Tuning ("rpi.iris"):
 *   "map":          [ f1, hw1, f2, hw2, ... ]  f-number -> V4L2_CID_IRIS_ABSOLUTE
 *                   value, f-numbers increasing (required)
 *   "delay_frames": frames between sending a command and the iris being at
 *                   the new position for the frame being processed (default 3)
 *   "default":      f-number reported as the control default (default: widest)
 *   "controllable": false for an iris the camera cannot drive (aperture ring,
 *                   lens that only reports its aperture). rpi::Aperture is
 *                   then only information for the AGC, lux and metadata, and
 *                   "map" just gives the f-number range. Default true.
 *
 * Nothing is assumed about the iris until the application first sets the
 * rpi::Aperture control, so a tuning file with "rpi.iris" behaves exactly as
 * before for applications that never use it.
 */

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

#include "iris.h"

using namespace RPiController;
using namespace libcamera;

LOG_DEFINE_CATEGORY(RPiIris)

#define NAME "rpi.iris"

Iris::Iris(Controller *controller)
	: IrisAlgorithm(controller), delayFrames_(3), defaultAperture_(0.0),
	  controllable_(true)
{
}

char const *Iris::name() const
{
	return NAME;
}

int Iris::read(const libcamera::ValueNode &params)
{
	if (!params.contains("map")) {
		LOG(RPiIris, Error) << "Missing \"map\" (f-number -> driver value)";
		return -EINVAL;
	}

	map_ = params["map"].get<ipa::Pwl>(ipa::Pwl{});
	if (map_.empty()) {
		LOG(RPiIris, Error) << "Invalid \"map\"";
		return -EINVAL;
	}

	delayFrames_ = params["delay_frames"].get<uint32_t>(3);
	defaultAperture_ = map_.domain().clamp(
		params["default"].get<double>(map_.domain().start));

	controllable_ = params["controllable"].get<bool>(true);

	history_.assign(delayFrames_ + 1, std::nullopt);

	LOG(RPiIris, Debug) << "f/" << map_.domain().start << " - f/"
			    << map_.domain().end << ", delay " << delayFrames_
			    << (controllable_ ? "" : ", not controllable");
	return 0;
}

std::optional<int32_t> Iris::setAperture(double fNumber)
{
	fNumber = map_.domain().clamp(fNumber);
	if (target_ && *target_ == fNumber)
		return std::nullopt;

	target_ = fNumber;
	int32_t hw = static_cast<int32_t>(std::lround(map_.eval(fNumber)));
	LOG(RPiIris, Debug) << "setAperture f/" << fNumber << " -> " << hw;
	return hw;
}

void Iris::getApertureLimits(double &min, double &max) const
{
	min = map_.domain().start;
	max = map_.domain().end;
}

double Iris::getDefaultAperture() const
{
	return defaultAperture_;
}

std::optional<double> Iris::advanceFrame()
{
	/* After the push, the front is what was commanded delayFrames_ ago. */
	history_.push_back(target_);
	while (history_.size() > delayFrames_ + 1)
		history_.pop_front();
	return history_.front();
}

std::optional<double> Iris::getTargetAperture() const
{
	return target_;
}

bool Iris::isControllable() const
{
	return controllable_;
}

/* Register algorithm with the system. */
static Algorithm *create(Controller *controller)
{
	return new Iris(controller);
}
static RegisterAlgorithm reg(NAME, &create);
