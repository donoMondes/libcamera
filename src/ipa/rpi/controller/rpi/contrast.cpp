/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2019, Raspberry Pi Ltd
 *
 * contrast (gamma) control algorithm
 */
#include <algorithm>
#include <stdint.h>
#include <string>

#include <libcamera/base/log.h>

#include "../contrast_status.h"
#include "../histogram.h"

#include "contrast.h"

using namespace RPiController;
using namespace libcamera;

LOG_DEFINE_CATEGORY(RPiContrast)

/*
 * This is a very simple control algorithm which simply retrieves the results of
 * AGC and AWB via their "status" metadata, and applies digital gain to the
 * colour channels in accordance with those instructions. We take care never to
 * apply less than unity gains, as that would cause fully saturated pixels to go
 * off-white.
 */

#define NAME "rpi.contrast"

Contrast::Contrast(Controller *controller)
	: ContrastAlgorithm(controller), brightness_(0.0), contrast_(1.0),
	  profile_(0)
{
}

char const *Contrast::name() const
{
	return NAME;
}

int Contrast::read(const libcamera::ValueNode &params)
{
	// enable adaptive enhancement by default
	config_.ceEnable = params["ce_enable"].get<int>(1);
	ceEnable_ = config_.ceEnable;
	// the point near the bottom of the histogram to move
	config_.loHistogram = params["lo_histogram"].get<double>(0.01);
	// where in the range to try and move it to
	config_.loLevel = params["lo_level"].get<double>(0.015);
	// but don't move by more than this
	config_.loMax = params["lo_max"].get<double>(500);
	// equivalent values for the top of the histogram...
	config_.hiHistogram = params["hi_histogram"].get<double>(0.95);
	config_.hiLevel = params["hi_level"].get<double>(0.95);
	config_.hiMax = params["hi_max"].get<double>(2000);

	config_.gammaCurve = params["gamma_curve"].get<ipa::Pwl>(ipa::Pwl{});
	if (config_.gammaCurve.empty())
		return -EINVAL;

	/*
	 * Optional log profiles. Each one gives the exact curve to use in place
	 * of gamma_curve (16 bits, ideally on the hardware LUT knots), an
	 * optional "gamut_matrix" (row-major, linear Rec.709 to the profile's
	 * gamut) and the exposure offset in stops ("ev_offset") that puts mid
	 * grey where the curve expects it.
	 */
	static const std::map<std::string, unsigned int> profileIds = {
		{ "s-log3", 1 },
		{ "f-log", 2 },
	};
	logProfiles_.clear();
	if (params.contains("log_profiles")) {
		for (const auto &[key, value] : params["log_profiles"].asDict()) {
			auto id = profileIds.find(key);
			if (id == profileIds.end()) {
				LOG(RPiContrast, Warning)
					<< "Unknown log profile \"" << key << "\", ignored";
				continue;
			}

			LogProfile profile;
			profile.gammaCurve = value["gamma_curve"].get<ipa::Pwl>(ipa::Pwl{});
			if (profile.gammaCurve.empty()) {
				LOG(RPiContrast, Error)
					<< "Log profile " << key << ": no gamma_curve";
				return -EINVAL;
			}

			profile.gamutValid = false;
			profile.gamutMatrix = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
			if (value.contains("gamut_matrix")) {
				const auto &m = value["gamut_matrix"];
				if (m.size() != 9) {
					LOG(RPiContrast, Error)
						<< "Log profile " << key
						<< ": gamut_matrix needs 9 values";
					return -EINVAL;
				}
				unsigned int i = 0;
				for (const auto &c : m.asList())
					profile.gamutMatrix[i++] = c.get<double>(0.0);
				profile.gamutValid = true;
			}

			profile.evOffset = value["ev_offset"].get<double>(0.0);
			logProfiles_[id->second] = std::move(profile);
			LOG(RPiContrast, Debug)
				<< "Log profile " << key << " (" << id->second
				<< ") ev_offset " << logProfiles_[id->second].evOffset;
		}
	}

	return 0;
}

std::vector<unsigned int> Contrast::gammaProfiles() const
{
	std::vector<unsigned int> profiles = { 0 };
	for (const auto &[id, profile] : logProfiles_)
		profiles.push_back(id);
	return profiles;
}

bool Contrast::setGammaProfile(unsigned int profile)
{
	if (profile != 0 && !logProfiles_.count(profile))
		return false;
	profile_ = profile;
	return true;
}

double Contrast::gammaProfileEvOffset() const
{
	auto it = logProfiles_.find(profile_);
	return it == logProfiles_.end() ? 0.0 : it->second.evOffset;
}

void Contrast::setBrightness(double brightness)
{
	brightness_ = brightness;
}

void Contrast::setContrast(double contrast)
{
	contrast_ = contrast;
}

void Contrast::enableCe(bool enable)
{
	ceEnable_ = enable;
}

void Contrast::restoreCe()
{
	ceEnable_ = config_.ceEnable;
}

void Contrast::initialise()
{
	/*
	 * Fill in some default values as Prepare will run before Process gets
	 * called.
	 */
	status_.brightness = brightness_;
	status_.contrast = contrast_;
	status_.gammaCurve = config_.gammaCurve;
}

void Contrast::prepare(Metadata *imageMetadata)
{
	imageMetadata->set("contrast.status", status_);
}

namespace {

ipa::Pwl computeStretchCurve(Histogram const &histogram,
			ContrastConfig const &config)
{
	ipa::Pwl enhance;
	enhance.append(0, 0);
	/*
	 * If the start of the histogram is rather empty, try to pull it down a
	 * bit.
	 */
	double histLo = histogram.quantile(config.loHistogram) *
			(65536 / histogram.bins());
	double levelLo = config.loLevel * 65536;
	LOG(RPiContrast, Debug)
		<< "Move histogram point " << histLo << " to " << levelLo;
	histLo = std::max(levelLo,
			  std::min(65535.0, std::min(histLo, levelLo + config.loMax)));
	LOG(RPiContrast, Debug)
		<< "Final values " << histLo << " -> " << levelLo;
	enhance.append(histLo, levelLo);
	/*
	 * Keep the mid-point (median) in the same place, though, to limit the
	 * apparent amount of global brightness shift.
	 */
	double mid = histogram.quantile(0.5) * (65536 / histogram.bins());
	enhance.append(mid, mid);

	/*
	 * If the top to the histogram is empty, try to pull the pixel values
	 * there up.
	 */
	double histHi = histogram.quantile(config.hiHistogram) *
			(65536 / histogram.bins());
	double levelHi = config.hiLevel * 65536;
	LOG(RPiContrast, Debug)
		<< "Move histogram point " << histHi << " to " << levelHi;
	histHi = std::min(levelHi,
			  std::max(0.0, std::max(histHi, levelHi - config.hiMax)));
	LOG(RPiContrast, Debug)
		<< "Final values " << histHi << " -> " << levelHi;
	enhance.append(histHi, levelHi);
	enhance.append(65535, 65535);
	return enhance;
}

ipa::Pwl applyManualContrast(ipa::Pwl const &gammaCurve, double brightness,
			     double contrast)
{
	ipa::Pwl newGammaCurve;
	LOG(RPiContrast, Debug)
		<< "Manual brightness " << brightness << " contrast " << contrast;
	gammaCurve.map([&](double x, double y) {
		newGammaCurve.append(
			x, std::max(0.0, std::min(65535.0,
						  (y - 32768) * contrast +
							  32768 + brightness)));
	});
	return newGammaCurve;
}

} /* namespace */

void Contrast::process(StatisticsPtr &stats,
		       [[maybe_unused]] Metadata *imageMetadata)
{
	Histogram &histogram = stats->yHist;

	/*
	 * A log profile is an exact transfer function: no contrast enhancement
	 * and no manual brightness or contrast, which would break it.
	 */
	auto it = logProfiles_.find(profile_);
	if (it != logProfiles_.end()) {
		status_.brightness = brightness_;
		status_.contrast = contrast_;
		status_.gammaCurve = it->second.gammaCurve;
		status_.profile = profile_;
		status_.gamutValid = it->second.gamutValid;
		std::copy(it->second.gamutMatrix.begin(),
			  it->second.gamutMatrix.end(), status_.gamutMatrix);
		return;
	}

	/*
	 * We look at the histogram and adjust the gamma curve in the following
	 * ways: 1. Adjust the gamma curve so as to pull the start of the
	 * histogram down, and possibly push the end up.
	 */
	ipa::Pwl gammaCurve = config_.gammaCurve;
	if (ceEnable_) {
		if (config_.loMax != 0 || config_.hiMax != 0)
			gammaCurve = computeStretchCurve(histogram, config_).compose(gammaCurve);
		/*
		 * We could apply other adjustments (e.g. partial equalisation)
		 * based on the histogram...?
		 */
	}
	/*
	 * 2. Finally apply any manually selected brightness/contrast
	 * adjustment.
	 */
	if (brightness_ != 0 || contrast_ != 1.0)
		gammaCurve = applyManualContrast(gammaCurve, brightness_, contrast_);
	/*
	 * And fill in the status for output. Use more points towards the bottom
	 * of the curve.
	 */
	status_.brightness = brightness_;
	status_.contrast = contrast_;
	status_.gammaCurve = std::move(gammaCurve);
	status_.profile = 0;
	status_.gamutValid = false;
}

/* Register algorithm with the system. */
static Algorithm *create(Controller *controller)
{
	return (Algorithm *)new Contrast(controller);
}
static RegisterAlgorithm reg(NAME, &create);
