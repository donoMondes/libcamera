/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2019, Raspberry Pi Ltd
 *
 * contrast (gamma) control algorithm status
 */
#pragma once

#include "libipa/pwl.h"

/*
 * The "contrast" algorithm creates a gamma curve, optionally doing a little bit
 * of contrast stretching based on the AGC histogram.
 */

struct ContrastStatus {
	libcamera::ipa::Pwl gammaCurve;
	double brightness;
	double contrast;
	/*
	 * Gamma profile in use (0 = the tuning's standard curve). A log profile
	 * may also convert the CCM output (linear Rec.709) to its own gamut:
	 * when gamutValid is set, the pipeline applies gamutMatrix (row-major)
	 * after the CCM.
	 */
	unsigned int profile = 0;
	bool gamutValid = false;
	double gamutMatrix[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
};
