/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2019, Raspberry Pi Ltd
 *
 * contrast (gamma) control algorithm interface
 */
#pragma once

#include <vector>

#include "algorithm.h"

namespace RPiController {

class ContrastAlgorithm : public Algorithm
{
public:
	ContrastAlgorithm(Controller *controller) : Algorithm(controller) {}
	/* A contrast algorithm must provide the following: */
	virtual void setBrightness(double brightness) = 0;
	virtual void setContrast(double contrast) = 0;
	virtual void enableCe(bool enable) = 0;
	virtual void restoreCe() = 0;
	/*
	 * Optional gamma (log) profiles. Profile 0 is the standard curve and is
	 * always available; an algorithm may offer more from its tuning.
	 */
	virtual std::vector<unsigned int> gammaProfiles() const { return { 0 }; }
	virtual bool setGammaProfile(unsigned int profile) { return profile == 0; }
	/* Exposure offset (in stops) that the selected profile expects. */
	virtual double gammaProfileEvOffset() const { return 0.0; }
};

} /* namespace RPiController */
