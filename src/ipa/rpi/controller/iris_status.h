/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2026, Raspberry Pi Ltd
 *
 * Lens iris (aperture) status
 */
#pragma once

#include <optional>

/*
 * Written to the image metadata as "iris.status" for every frame when a
 * controllable iris is present.
 */
struct IrisStatus {
	/* f-number in effect for this frame */
	std::optional<double> aperture;
	/* f-number most recently commanded (what future frames will get) */
	std::optional<double> targetAperture;
};
