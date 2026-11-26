/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2026, Raspberry Pi Ltd
 *
 * Lens iris (aperture) control
 */
#pragma once

#include <deque>

#include "libipa/pwl.h"

#include "../iris_algorithm.h"

namespace RPiController {

class Iris : public IrisAlgorithm
{
public:
	Iris(Controller *controller);
	char const *name() const override;
	int read(const libcamera::ValueNode &params) override;

	std::optional<int32_t> setAperture(double fNumber) override;
	void getApertureLimits(double &min, double &max) const override;
	double getDefaultAperture() const override;
	std::optional<double> advanceFrame() override;
	std::optional<double> getTargetAperture() const override;
	bool isControllable() const override;

private:
	libcamera::ipa::Pwl map_;	/* f-number -> lens driver value */
	unsigned int delayFrames_;	/* frames before a command takes effect */
	double defaultAperture_;
	bool controllable_;
	std::optional<double> target_;
	std::deque<std::optional<double>> history_;
};

} /* namespace RPiController */
