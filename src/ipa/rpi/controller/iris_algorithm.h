/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2026, Raspberry Pi Ltd
 *
 * Lens iris (aperture) algorithm interface
 */
#pragma once

#include <optional>
#include <stdint.h>

#include "algorithm.h"

namespace RPiController {

class IrisAlgorithm : public Algorithm
{
public:
	IrisAlgorithm(Controller *controller)
		: Algorithm(controller) {}

	/*
	 * Request a new aperture (f-number). Returns the value to write to the
	 * lens driver's V4L2_CID_IRIS_ABSOLUTE control if the request changed
	 * the target, or std::nullopt if nothing needs sending.
	 */
	virtual std::optional<int32_t> setAperture(double fNumber) = 0;

	/* Range of f-numbers supported by the tuning map. */
	virtual void getApertureLimits(double &min, double &max) const = 0;
	virtual double getDefaultAperture() const = 0;

	/*
	 * Call exactly once per frame. Returns the f-number in effect for that
	 * frame (taking the iris delay into account), or std::nullopt if no
	 * aperture has been commanded yet.
	 */
	virtual std::optional<double> advanceFrame() = 0;

	/* Most recently commanded f-number, if any. */
	virtual std::optional<double> getTargetAperture() const = 0;

	/*
	 * False for an iris the camera cannot drive (aperture ring, lens that
	 * only reports its aperture): rpi::Aperture is then information only,
	 * nothing is sent to the lens driver and the AGC cannot choose the
	 * aperture.
	 */
	virtual bool isControllable() const = 0;
};

} /* namespace RPiController */
