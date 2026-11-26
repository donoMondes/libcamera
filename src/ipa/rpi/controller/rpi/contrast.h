/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2019, Raspberry Pi Ltd
 *
 * contrast (gamma) control algorithm
 */
#pragma once

#include <array>
#include <map>
#include <mutex>

#include <libipa/pwl.h>

#include "../contrast_algorithm.h"

namespace RPiController {

/*
 * Back End algorithm to appaly correct digital gain. Should be placed after
 * Back End AWB.
 */

struct ContrastConfig {
	bool ceEnable;
	double loHistogram;
	double loLevel;
	double loMax;
	double hiHistogram;
	double hiLevel;
	double hiMax;
	libcamera::ipa::Pwl gammaCurve;
};

/*
 * A log profile replaces the standard curve with an exact transfer function
 * (S-Log3, F-Log) and may convert the gamut after the CCM. Adaptive contrast
 * enhancement and manual brightness/contrast are bypassed.
 */
struct LogProfile {
	libcamera::ipa::Pwl gammaCurve;
	bool gamutValid;
	std::array<double, 9> gamutMatrix;
	double evOffset;
};

class Contrast : public ContrastAlgorithm
{
public:
	Contrast(Controller *controller = NULL);
	char const *name() const override;
	int read(const libcamera::ValueNode &params) override;
	void setBrightness(double brightness) override;
	void setContrast(double contrast) override;
	void enableCe(bool enable) override;
	void restoreCe() override;
	void initialise() override;
	void prepare(Metadata *imageMetadata) override;
	void process(StatisticsPtr &stats, Metadata *imageMetadata) override;
	std::vector<unsigned int> gammaProfiles() const override;
	bool setGammaProfile(unsigned int profile) override;
	double gammaProfileEvOffset() const override;

private:
	ContrastConfig config_;
	double brightness_;
	double contrast_;
	ContrastStatus status_;
	double ceEnable_;
	/* Log profiles from the tuning, keyed by profile number. */
	std::map<unsigned int, LogProfile> logProfiles_;
	unsigned int profile_;
};

} /* namespace RPiController */
