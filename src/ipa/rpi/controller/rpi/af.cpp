/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2022-2023, Raspberry Pi Ltd
 *
 * Autofocus control algorithm
 */

#include "af.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <stdlib.h>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

using namespace RPiController;
using namespace libcamera;

LOG_DEFINE_CATEGORY(RPiAf)

#define NAME "rpi.af"

/*
 * Default values for parameters. All may be overridden in the tuning file.
 * Many of these values are sensor- or module-dependent; the defaults here
 * assume IMX708 in a Raspberry Pi V3 camera with the standard lens.
 *
 * Here all focus values are in dioptres (1/m). They are converted to hardware
 * units when written to status.lensSetting or returned from setLensPosition().
 *
 * Gain and delay values are relative to the update rate, since much (not all)
 * of the delay is in the sensor and (for CDAF) ISP, not the lens mechanism;
 * but note that algorithms are updated at no more than 30 Hz.
 */

Af::RangeDependentParams::RangeDependentParams()
	: focusMin(0.0),
	  focusMax(12.0),
	  focusDefault(1.0)
{
}

Af::SpeedDependentParams::SpeedDependentParams()
	: stepCoarse(1.0),
	  stepFine(0.25),
	  contrastRatio(0.75),
	  retriggerRatio(0.75),
	  retriggerDelay(10),
	  pdafGain(-0.02),
	  pdafSquelch(0.125),
	  maxSlew(2.0),
	  pdafFrames(20),
	  dropoutFrames(6),
	  stepFrames(4),
	  sweepStep(0.0)
{
}

Af::CfgParams::CfgParams()
	: confEpsilon(8),
	  confThresh(16),
	  confClip(512),
	  skipFrames(5),
	  checkForIR(false),
	  scanFromCurrent(false),
	  gaussianPeak(false),
	  lumaNormExp(0.0),
	  lensLatencyFrames(2.0),
	  floatingRegions(false),
	  floatingWaitFrames(6),
	  map()
{
}

template<typename T>
static void readNumber(T &dest, const libcamera::ValueNode &params, char const *name)
{
	auto value = params[name].get<T>();
	if (value)
		dest = *value;
	else
		LOG(RPiAf, Warning) << "Missing parameter \"" << name << "\"";
}

void Af::RangeDependentParams::read(const libcamera::ValueNode &params)
{

	readNumber<double>(focusMin, params, "min");
	readNumber<double>(focusMax, params, "max");
	readNumber<double>(focusDefault, params, "default");
}

void Af::SpeedDependentParams::read(const libcamera::ValueNode &params)
{
	readNumber<double>(stepCoarse, params, "step_coarse");
	readNumber<double>(stepFine, params, "step_fine");
	readNumber<double>(contrastRatio, params, "contrast_ratio");
	readNumber<double>(retriggerRatio, params, "retrigger_ratio");
	readNumber<uint32_t>(retriggerDelay, params, "retrigger_delay");
	readNumber<double>(pdafGain, params, "pdaf_gain");
	readNumber<double>(pdafSquelch, params, "pdaf_squelch");
	readNumber<double>(maxSlew, params, "max_slew");
	readNumber<uint32_t>(pdafFrames, params, "pdaf_frames");
	readNumber<uint32_t>(dropoutFrames, params, "dropout_frames");
	readNumber<uint32_t>(stepFrames, params, "step_frames");

	/* Optional: continuous sweep instead of stepped CDAF scans. */
	if (params.contains("sweep_step"))
		readNumber<double>(sweepStep, params, "sweep_step");
}

int Af::CfgParams::read(const libcamera::ValueNode &params)
{
	if (params.contains("ranges")) {
		auto &rr = params["ranges"];

		if (rr.contains("normal"))
			ranges[AfRangeNormal].read(rr["normal"]);
		else
			LOG(RPiAf, Warning) << "Missing range \"normal\"";

		ranges[AfRangeMacro] = ranges[AfRangeNormal];
		if (rr.contains("macro"))
			ranges[AfRangeMacro].read(rr["macro"]);

		ranges[AfRangeFull].focusMin = std::min(ranges[AfRangeNormal].focusMin,
							ranges[AfRangeMacro].focusMin);
		ranges[AfRangeFull].focusMax = std::max(ranges[AfRangeNormal].focusMax,
							ranges[AfRangeMacro].focusMax);
		ranges[AfRangeFull].focusDefault = ranges[AfRangeNormal].focusDefault;
		if (rr.contains("full"))
			ranges[AfRangeFull].read(rr["full"]);
	} else
		LOG(RPiAf, Warning) << "No ranges defined";

	if (params.contains("speeds")) {
		auto &ss = params["speeds"];

		if (ss.contains("normal"))
			speeds[AfSpeedNormal].read(ss["normal"]);
		else
			LOG(RPiAf, Warning) << "Missing speed \"normal\"";

		speeds[AfSpeedFast] = speeds[AfSpeedNormal];
		if (ss.contains("fast"))
			speeds[AfSpeedFast].read(ss["fast"]);
	} else
		LOG(RPiAf, Warning) << "No speeds defined";

	readNumber<uint32_t>(confEpsilon, params, "conf_epsilon");
	readNumber<uint32_t>(confThresh, params, "conf_thresh");
	readNumber<uint32_t>(confClip, params, "conf_clip");
	readNumber<uint32_t>(skipFrames, params, "skip_frames");
	readNumber<bool>(checkForIR, params, "check_for_ir");

	/* Optional: keep the historical behaviour (scan from focusMin) by default. */
	if (params.contains("scan_from_current"))
		readNumber<bool>(scanFromCurrent, params, "scan_from_current");
	if (params.contains("gaussian_peak"))
		readNumber<bool>(gaussianPeak, params, "gaussian_peak");
	if (params.contains("luma_norm_exp"))
		readNumber<double>(lumaNormExp, params, "luma_norm_exp");
	if (params.contains("lens_latency_frames"))
		readNumber<double>(lensLatencyFrames, params, "lens_latency_frames");
	if (params.contains("floating_regions"))
		readNumber<bool>(floatingRegions, params, "floating_regions");
	if (params.contains("floating_wait_frames"))
		readNumber<uint32_t>(floatingWaitFrames, params, "floating_wait_frames");

	if (params.contains("map"))
		map = params["map"].get<ipa::Pwl>(ipa::Pwl{});
	else
		LOG(RPiAf, Warning) << "No map defined";

	return 0;
}

void Af::CfgParams::initialise()
{
	if (map.empty()) {
		/* Default mapping from dioptres to hardware setting */
		static constexpr double DefaultMapX0 = 0.0;
		static constexpr double DefaultMapY0 = 445.0;
		static constexpr double DefaultMapX1 = 15.0;
		static constexpr double DefaultMapY1 = 925.0;

		map.append(DefaultMapX0, DefaultMapY0);
		map.append(DefaultMapX1, DefaultMapY1);
	}
}

/* Af Algorithm class */

static constexpr unsigned MaxWindows = 10;
/* Floating statistics regions 1 to 3 are available for AF windows. */
static constexpr unsigned MaxStatsWindows = 3;

Af::Af(Controller *controller)
	: AfAlgorithm(controller),
	  cfg_(),
	  range_(AfRangeNormal),
	  speed_(AfSpeedNormal),
	  mode_(AfAlgorithm::AfModeManual),
	  pauseFlag_(false),
	  statsRegion_(0, 0, 0, 0),
	  windows_(),
	  useWindows_(false),
	  phaseWeights_(),
	  contrastWeights_(),
	  awbWeights_(),
	  statsWindows_(),
	  windowsId_(1),
	  scanState_(ScanState::Idle),
	  initted_(false),
	  irFlag_(false),
	  ftarget_(-1.0),
	  fsmooth_(-1.0),
	  prevContrast_(0.0),
	  oldSceneContrast_(0.0),
	  prevAverage_{ 0.0, 0.0, 0.0 },
	  oldSceneAverage_{ 0.0, 0.0, 0.0 },
	  prevPhase_(0.0),
	  skipCount_(0),
	  stepCount_(0),
	  dropCount_(0),
	  sameSignCount_(0),
	  sceneChangeCount_(0),
	  scanMaxContrast_(0.0),
	  scanMinContrast_(1.0e9),
	  scanStep_(0.0),
	  scanData_(),
	  sweepHistory_(),
	  sweepTail_(0),
	  scanRefLuma_(0.0),
	  windowsValid_(false),
	  windowsTimedOut_(false),
	  prevWindows_(),
	  windowsNorm_(1.0),
	  closestPriority_(false),
	  closestScan_(false),
	  passFromEnd_(false),
	  chosenWindow_(-1),
	  focusedWindow_(-1),
	  windowsWait_(0),
	  reportState_(AfState::Idle)
{
	/*
	 * Reserve space for data structures, to reduce memory fragmentation.
	 * It's too early to query the size of the PDAF sensor data, so guess.
	 */
	windows_.reserve(1);
	phaseWeights_.w.reserve(16 * 12);
	contrastWeights_.w.reserve(getHardwareConfig().focusRegions.width *
				   getHardwareConfig().focusRegions.height);
	contrastWeights_.w.reserve(getHardwareConfig().awbRegions.width *
				   getHardwareConfig().awbRegions.height);
	scanData_.reserve(128);
}

Af::~Af()
{
}

char const *Af::name() const
{
	return NAME;
}

int Af::read(const libcamera::ValueNode &params)
{
	return cfg_.read(params);
}

void Af::initialise()
{
	cfg_.initialise();
}

void Af::switchMode(CameraMode const &cameraMode, [[maybe_unused]] Metadata *metadata)
{
	(void)metadata;

	/* Assume that PDAF and Focus stats grids cover the visible area */
	statsRegion_.x = (int)cameraMode.cropX;
	statsRegion_.y = (int)cameraMode.cropY;
	statsRegion_.width = (unsigned)(cameraMode.width * cameraMode.scaleX);
	statsRegion_.height = (unsigned)(cameraMode.height * cameraMode.scaleY);
	LOG(RPiAf, Debug) << "switchMode: statsRegion: "
			  << statsRegion_.x << ','
			  << statsRegion_.y << ','
			  << statsRegion_.width << ','
			  << statsRegion_.height;
	invalidateWeights();
	updateStatsWindows();

	if (scanState_ >= ScanState::Coarse1 && scanState_ < ScanState::Settle) {
		/*
		 * If a scan was in progress, re-start it, as CDAF statistics
		 * may have changed. Though if the application is just about
		 * to take a still picture, this will not help...
		 */
		startProgrammedScan();
		updateLensPosition();
	}
	skipCount_ = cfg_.skipFrames;
}

void Af::computeWeights(RegionWeights *wgts, unsigned rows, unsigned cols)
{
	wgts->rows = rows;
	wgts->cols = cols;
	wgts->sum = 0;
	wgts->w.resize(rows * cols);
	std::fill(wgts->w.begin(), wgts->w.end(), 0);

	if (rows > 0 && cols > 0 && useWindows_ &&
	    statsRegion_.height >= rows && statsRegion_.width >= cols) {
		/*
		 * Here we just merge all of the given windows, weighted by area.
		 * \todo Perhaps a better approach might be to find the phase in each
		 * window and choose either the closest or the highest-confidence one?
		 * Ensure weights sum to less than (1<<16). 46080 is a "round number"
		 * below 65536, for better rounding when window size is a simple
		 * fraction of image dimensions.
		 */
		const unsigned maxCellWeight = 46080u / (MaxWindows * rows * cols);
		const unsigned cellH = statsRegion_.height / rows;
		const unsigned cellW = statsRegion_.width / cols;
		const unsigned cellA = cellH * cellW;

		for (auto &w : windows_) {
			for (unsigned r = 0; r < rows; ++r) {
				int y0 = std::max(statsRegion_.y + (int)(cellH * r), w.y);
				int y1 = std::min(statsRegion_.y + (int)(cellH * (r + 1)),
						  w.y + (int)(w.height));
				if (y0 >= y1)
					continue;
				y1 -= y0;
				for (unsigned c = 0; c < cols; ++c) {
					int x0 = std::max(statsRegion_.x + (int)(cellW * c), w.x);
					int x1 = std::min(statsRegion_.x + (int)(cellW * (c + 1)),
							  w.x + (int)(w.width));
					if (x0 >= x1)
						continue;
					unsigned a = y1 * (x1 - x0);
					a = (maxCellWeight * a + cellA - 1) / cellA;
					wgts->w[r * cols + c] += a;
					wgts->sum += a;
				}
			}
		}
	}

	if (wgts->sum == 0) {
		/* Default AF window is the middle 1/2 width of the middle 1/3 height */
		for (unsigned r = rows / 3; r < rows - rows / 3; ++r) {
			for (unsigned c = cols / 4; c < cols - cols / 4; ++c) {
				wgts->w[r * cols + c] = 1;
				wgts->sum += 1;
			}
		}
	}
}

/*
 * With "floating_regions", up to MaxStatsWindows AF windows are measured
 * exactly by the platform's floating focus statistics instead of being
 * approximated by the grid cells they overlap.
 */
void Af::updateStatsWindows()
{
	std::vector<libcamera::Rectangle> wins;

	if (cfg_.floatingRegions && useWindows_ && !windows_.empty() &&
	    windows_.size() <= MaxStatsWindows &&
	    statsRegion_.width && statsRegion_.height) {
		for (auto &w : windows_) {
			libcamera::Rectangle r = w.boundedTo(statsRegion_);
			if (r.width && r.height)
				wins.push_back(r);
		}
	}

	if (wins == statsWindows_)
		return;

	statsWindows_ = std::move(wins);
	if (++windowsId_ == 0)
		windowsId_ = 1;
	windowsValid_ = false;
	LOG(RPiAf, Debug) << "Stats windows " << windowsId_ << ": "
			  << statsWindows_.size() << " exact window(s)";
}

std::vector<libcamera::Rectangle> Af::getStatsWindows(unsigned int &id) const
{
	id = windowsId_;
	return statsWindows_;
}

/*
 * Contrast of the AF windows from the floating focus regions, as an area
 * weighted mean in grid cell units, like getContrast(). Fails unless the
 * statistics were measured on the current windows.
 */
bool Af::getWindowsContrast(const Statistics &stats, double &contrast,
			    std::vector<double> &fom) const
{
	const FocusRegions &regions = stats.focusRegions;

	if (statsWindows_.empty() || stats.focusWindowsId != windowsId_ ||
	    regions.numFloatingRegions() < statsWindows_.size() + 1)
		return false;

	double sumA = 0.0, sumAc = 0.0;
	fom.clear();
	for (unsigned i = 0; i < statsWindows_.size(); i++) {
		const auto &r = regions.getFloating(i + 1);
		if (!r.counted)
			return false;
		fom.push_back(static_cast<double>(r.val));
		sumA += r.counted;
		sumAc += static_cast<double>(r.val) * r.counted;
	}

	contrast = sumAc / sumA;
	return true;
}

void Af::invalidateWeights()
{
	phaseWeights_.sum = 0;
	contrastWeights_.sum = 0;
	awbWeights_.sum = 0;
}

bool Af::getPhase(PdafRegions const &regions, double &phase, double &conf)
{
	libcamera::Size size = regions.size();
	if (size.height != phaseWeights_.rows || size.width != phaseWeights_.cols ||
	    phaseWeights_.sum == 0) {
		LOG(RPiAf, Debug) << "Recompute Phase weights " << size.width << 'x' << size.height;
		computeWeights(&phaseWeights_, size.height, size.width);
	}

	uint32_t sumWc = 0;
	int64_t sumWcp = 0;
	for (unsigned i = 0; i < regions.numRegions(); ++i) {
		unsigned w = phaseWeights_.w[i];
		if (w) {
			const PdafData &data = regions.get(i).val;
			unsigned c = data.conf;
			if (c >= cfg_.confThresh) {
				if (c > cfg_.confClip)
					c = cfg_.confClip;
				c -= (cfg_.confThresh >> 1);
				sumWc += w * c;
				sumWcp += (int64_t)(w * c) * (int64_t)data.phase;
			}
		}
	}

	if (0 < phaseWeights_.sum && phaseWeights_.sum <= sumWc) {
		phase = (double)sumWcp / (double)sumWc;
		conf = (double)sumWc / (double)phaseWeights_.sum;
		return true;
	} else {
		phase = 0.0;
		conf = 0.0;
		return false;
	}
}

double Af::getContrast(const FocusRegions &focusStats)
{
	libcamera::Size size = focusStats.size();
	if (size.height != contrastWeights_.rows ||
	    size.width != contrastWeights_.cols || contrastWeights_.sum == 0) {
		LOG(RPiAf, Debug) << "Recompute Contrast weights "
				  << size.width << 'x' << size.height;
		computeWeights(&contrastWeights_, size.height, size.width);
	}

	uint64_t sumWc = 0;
	for (unsigned i = 0; i < focusStats.numRegions(); ++i)
		sumWc += contrastWeights_.w[i] * focusStats.get(i).val;

	return (contrastWeights_.sum > 0) ? ((double)sumWc / (double)contrastWeights_.sum) : 0.0;
}

/*
 * Get the average R, G, B values in AF window[s] (from AWB statistics).
 * Optionally, check if all of {R,G,B} are within 4:5 of each other
 * across more than 50% of the counted area and within the AF window:
 * for an RGB sensor this strongly suggests that IR lighting is in use.
 */

bool Af::getAverageAndTestIr(const RgbyRegions &awbStats, double rgb[3])
{
	libcamera::Size size = awbStats.size();
	if (size.height != awbWeights_.rows ||
	    size.width != awbWeights_.cols || awbWeights_.sum == 0) {
		LOG(RPiAf, Debug) << "Recompute RGB weights " << size.width << 'x' << size.height;
		computeWeights(&awbWeights_, size.height, size.width);
	}

	uint64_t sr = 0, sg = 0, sb = 0, sw = 1;
	uint64_t greyCount = 0, allCount = 0;
	for (unsigned i = 0; i < awbStats.numRegions(); ++i) {
		uint64_t r = awbStats.get(i).val.rSum;
		uint64_t g = awbStats.get(i).val.gSum;
		uint64_t b = awbStats.get(i).val.bSum;
		uint64_t w = awbWeights_.w[i];
		if (w) {
			sw += w;
			sr += w * r;
			sg += w * g;
			sb += w * b;
		}
		if (cfg_.checkForIR) {
			if (4 * r < 5 * b && 4 * b < 5 * r &&
			    4 * r < 5 * g && 4 * g < 5 * r &&
			    4 * b < 5 * g && 4 * g < 5 * b)
				greyCount += awbStats.get(i).counted;
			allCount += awbStats.get(i).counted;
		}
	}

	rgb[0] = sr / (double)sw;
	rgb[1] = sg / (double)sw;
	rgb[2] = sb / (double)sw;

	return (cfg_.checkForIR && 2 * greyCount > allCount &&
		4 * sr < 5 * sb && 4 * sb < 5 * sr &&
		4 * sr < 5 * sg && 4 * sg < 5 * sr &&
		4 * sb < 5 * sg && 4 * sg < 5 * sb);
}

void Af::doPDAF(double phase, double conf)
{
	/* Apply loop gain */
	phase *= cfg_.speeds[speed_].pdafGain;

	if (mode_ == AfModeContinuous) {
		/*
		 * PDAF in Continuous mode. Scale down lens movement when
		 * delta is small or confidence is low, to suppress wobble.
		 */
		phase *= conf / (conf + cfg_.confEpsilon);
		if (std::abs(phase) < cfg_.speeds[speed_].pdafSquelch) {
			double a = phase / cfg_.speeds[speed_].pdafSquelch;
			phase *= a * a;
		}
	} else {
		/*
		 * PDAF in triggered-auto mode. Allow early termination when
		 * phase delta is small; scale down lens movements towards
		 * the end of the sequence, to ensure a stable image.
		 */
		if (stepCount_ >= cfg_.speeds[speed_].stepFrames) {
			if (std::abs(phase) < cfg_.speeds[speed_].pdafSquelch)
				stepCount_ = cfg_.speeds[speed_].stepFrames;
		} else
			phase *= stepCount_ / cfg_.speeds[speed_].stepFrames;
	}

	/* Apply slew rate limit. Report failure if out of bounds. */
	if (phase < -cfg_.speeds[speed_].maxSlew) {
		phase = -cfg_.speeds[speed_].maxSlew;
		reportState_ = (ftarget_ <= cfg_.ranges[range_].focusMin) ? AfState::Failed
									  : AfState::Scanning;
	} else if (phase > cfg_.speeds[speed_].maxSlew) {
		phase = cfg_.speeds[speed_].maxSlew;
		reportState_ = (ftarget_ >= cfg_.ranges[range_].focusMax) ? AfState::Failed
									  : AfState::Scanning;
	} else
		reportState_ = AfState::Focused;

	ftarget_ = fsmooth_ + phase;
}

bool Af::earlyTerminationByPhase(double phase)
{
	if (scanData_.size() > 0 &&
	    scanData_[scanData_.size() - 1].conf >= cfg_.confThresh) {
		double oldFocus = scanData_[scanData_.size() - 1].focus;
		double oldPhase = scanData_[scanData_.size() - 1].phase;

		/*
		 * Check that the gradient is finite and has the expected sign;
		 * Interpolate/extrapolate the lens position for zero phase.
		 * Check that the extrapolation is well-conditioned.
		 */
		if ((ftarget_ - oldFocus) * (phase - oldPhase) * cfg_.speeds[speed_].pdafGain < 0.0) {
			double param = phase / (phase - oldPhase);
			if ((-2.5 <= param || mode_ == AfModeContinuous) && param <= 3.0) {
				LOG(RPiAf, Debug) << "ETBP: param=" << param;
				param = std::max(param, -2.5);
				ftarget_ += param * (oldFocus - ftarget_);
				return true;
			}
		}
	}

	return false;
}

double Af::findPeak(unsigned i, int window) const
{
	double f = scanData_[i].focus;

	if (scanData_.size() >= 3) {
		/*
		 * Given the sample with the highest contrast score and its two
		 * neighbours either side (or same side if at the end of a scan),
		 * solve for the best lens position by fitting a parabola.
		 * Adapted from awb.cpp: interpolateQaudaratic()
		 */

		if (i == 0)
			i++;
		else if (i + 1 >= scanData_.size())
			i--;

		/*
		 * A defocus contrast curve is closer to a Gaussian than to a
		 * parabola; fitting the parabola to log(contrast) is then exact
		 * for a Gaussian and gives a better peak with coarse steps.
		 */
		double ya = sampleContrast(i - 1, window);
		double yb = sampleContrast(i, window);
		double yc = sampleContrast(i + 1, window);
		if (cfg_.gaussianPeak && ya > 0.0 && yb > 0.0 && yc > 0.0) {
			ya = std::log(ya);
			yb = std::log(yb);
			yc = std::log(yc);
		}

		double abx = scanData_[i - 1].focus - scanData_[i].focus;
		double aby = ya - yb;
		double cbx = scanData_[i + 1].focus - scanData_[i].focus;
		double cby = yc - yb;
		double denom = 2.0 * (aby * cbx - cby * abx);
		if (std::abs(denom) >= (1.0 / 64.0) && denom * abx > 0.0) {
			f = (aby * cbx * cbx - cby * abx * abx) / denom;
			f = std::clamp(f, std::min(abx, cbx), std::max(abx, cbx));
			f += scanData_[i].focus;
		}
	}

	LOG(RPiAf, Debug) << "FindPeak: " << f;
	return f;
}

/*
 * Least-squares fit of a parabola (to contrast, or to log(contrast) when
 * gaussianPeak is set) over the sweep samples around the maximum, i.e. the
 * contiguous samples above contrastRatio * max plus one on each side.
 */
double Af::fitSweepPeak(int window) const
{
	const unsigned n = scanData_.size();
	const unsigned m = window < 0 ? scanMaxIndex_ : analyseWindow(window).maxIndex;
	if (n == 0 || m >= n)
		return ftarget_;

	const double fm = scanData_[m].focus;
	const double thresh = cfg_.speeds[speed_].contrastRatio * sampleContrast(m, window);
	unsigned lo = m, hi = m;
	while (lo > 0 && sampleContrast(lo - 1, window) >= thresh)
		lo--;
	while (hi + 1 < n && sampleContrast(hi + 1, window) >= thresh)
		hi++;
	if (lo > 0)
		lo--;
	if (hi + 1 < n)
		hi++;

	bool useLog = cfg_.gaussianPeak;
	for (unsigned k = lo; k <= hi && useLog; k++)
		useLog = sampleContrast(k, window) > 0.0;

	double s0 = 0, s1 = 0, s2 = 0, s3 = 0, s4 = 0, t0 = 0, t1 = 0, t2 = 0;
	double xmin = 0.0, xmax = 0.0;
	for (unsigned k = lo; k <= hi; k++) {
		double x = scanData_[k].focus - fm;
		double y = useLog ? std::log(sampleContrast(k, window)) : sampleContrast(k, window);
		double x2 = x * x;
		s0 += 1;
		s1 += x;
		s2 += x2;
		s3 += x2 * x;
		s4 += x2 * x2;
		t0 += y;
		t1 += x * y;
		t2 += x2 * y;
		xmin = std::min(xmin, x);
		xmax = std::max(xmax, x);
	}

	double f = fm;
	/* Solve [s4 s3 s2; s3 s2 s1; s2 s1 s0] [a b c] = [t2 t1 t0] (Cramer). */
	double det = s4 * (s2 * s0 - s1 * s1) - s3 * (s3 * s0 - s1 * s2) +
		     s2 * (s3 * s1 - s2 * s2);
	if (hi - lo >= 2 && std::abs(det) > 1.0e-12) {
		double a = (t2 * (s2 * s0 - s1 * s1) - s3 * (t1 * s0 - s1 * t0) +
			    s2 * (t1 * s1 - s2 * t0)) / det;
		double b = (s4 * (t1 * s0 - t0 * s1) - t2 * (s3 * s0 - s1 * s2) +
			    s2 * (s3 * t0 - t1 * s2)) / det;
		if (a < 0.0)
			f = fm + std::clamp(-b / (2.0 * a), xmin, xmax);
	}

	LOG(RPiAf, Debug) << "FitSweepPeak: " << f << " from " << (hi - lo + 1)
			  << (window < 0 ? "" : " samples of window ") << (window < 0 ? "" : std::to_string(window))
			  << " samples" << (useLog ? " (log)" : "");
	return f;
}

/*
 * Closest-subject priority. With several exact AF windows, a scan records the
 * contrast of each window and focuses on the nearest one that shows a peak,
 * rather than on their combined contrast (which favours the window with the
 * most texture, often the background):
 * - a pass towards near scans up to the near limit, then takes the closest
 *   window whose peak it bracketed;
 * - a pass towards far stops at the first window whose peak it bracketed,
 *   which is the closest one beyond the start of the pass.
 * The scan therefore goes towards near first. Windows whose contrast does not
 * vary by more than contrastRatio over the pass are ignored.
 */
double Af::sampleContrast(unsigned k, int window) const
{
	return window < 0 ? scanData_[k].contrast : scanData_[k].win[window];
}

void Af::recordWindows(ScanRecord &record) const
{
	record.nwin = 0;
	if (!closestScan_ || !windowsValid_ ||
	    prevWindows_.size() != statsWindows_.size())
		return;
	for (unsigned w = 0; w < prevWindows_.size() && w < record.win.size(); w++)
		record.win[w] = prevWindows_[w] * windowsNorm_;
	record.nwin = std::min<unsigned>(prevWindows_.size(), record.win.size());
}

bool Af::windowsInScan() const
{
	if (!closestScan_ || statsWindows_.size() < 2 || scanData_.empty())
		return false;
	for (const auto &r : scanData_) {
		if (r.nwin != statsWindows_.size())
			return false;
	}
	return true;
}

Af::WindowScan Af::analyseWindow(unsigned window) const
{
	const double ratio = cfg_.speeds[speed_].contrastRatio;
	const unsigned n = scanData_.size();
	WindowScan ws = { 0.0, 1.0e18, 0, false, false, false };

	for (unsigned k = 0; k < n; k++) {
		double c = scanData_[k].win[window];
		if (k == 0 || c > ws.max) {
			ws.max = c;
			ws.maxIndex = k;
		}
		ws.min = std::min(ws.min, c);
	}
	if (!n)
		return ws;

	ws.significant = ws.min < ratio * ws.max;
	ws.startBracketed = scanData_[0].win[window] < ratio * ws.max;
	ws.dropped = n >= 2 && ws.maxIndex + 2 < n &&
		     scanData_[n - 1].win[window] < ratio * ws.max &&
		     scanData_[n - 2].win[window] < ratio * ws.max;
	return ws;
}

int Af::chooseClosest(bool nearward) const
{
	int best = -1;
	double bestFocus = 0.0;

	for (unsigned w = 0; w < statsWindows_.size(); w++) {
		WindowScan ws = analyseWindow(w);
		if (!ws.significant)
			continue;
		/* A peak at the very start may lie beyond it, unless at a limit. */
		if (!ws.startBracketed && !passFromEnd_)
			continue;
		/* Towards near, a peak still rising at the limit is at the limit. */
		bool peak = ws.dropped ||
			    (nearward && ws.maxIndex + 1 == scanData_.size());
		if (!peak)
			continue;
		double f = scanData_[ws.maxIndex].focus;
		if (best < 0 || f > bestFocus) {
			best = static_cast<int>(w);
			bestFocus = f;
		}
	}
	return best;
}

void Af::selectWindow(int window)
{
	WindowScan ws = analyseWindow(window);
	chosenWindow_ = window;
	scanMaxContrast_ = ws.max;
	scanMinContrast_ = ws.min;
	scanMaxIndex_ = ws.maxIndex;
	LOG(RPiAf, Debug) << "Closest subject in window " << window
			  << " at " << scanData_[ws.maxIndex].focus;
}

/*
 * Optionally compensate CDAF contrast for brightness changes (AE moving)
 * during a scan, relative to the luminance at the first scan sample.
 */
double Af::normaliseContrast(double contrast)
{
	if (cfg_.lumaNormExp <= 0.0)
		return contrast;

	double y = std::max(prevAverage_[1], 1.0);
	if (scanRefLuma_ <= 0.0)
		scanRefLuma_ = y;
	return contrast * std::pow(scanRefLuma_ / y, cfg_.lumaNormExp);
}

/*
 * Continuous sweep: the lens moves by sweepStep every frame and every frame's
 * contrast is recorded against the lens position that was in effect when that
 * frame was exposed, i.e. lensLatencyFrames frames earlier. This avoids the
 * stepFrames wait of a stepped scan.
 */
void Af::doSweep(double contrast)
{
	const auto &sp = cfg_.speeds[speed_];
	const auto &rg = cfg_.ranges[range_];
	const double lat = std::max(cfg_.lensLatencyFrames, 0.0);

	/* Lens position in effect since the previous frame. */
	sweepHistory_.push_back(fsmooth_);
	const size_t maxHist = static_cast<size_t>(std::ceil(lat)) + 2;
	while (sweepHistory_.size() > maxHist)
		sweepHistory_.pop_front();

	/*
	 * Position seen by this contrast sample, with linear interpolation for
	 * fractional latency. Before the sweep has run long enough, the oldest
	 * entry is the (stationary) start position, which is correct.
	 */
	double back = std::min(lat, static_cast<double>(sweepHistory_.size() - 1));
	size_t i0 = sweepHistory_.size() - 1 - static_cast<size_t>(std::floor(back));
	double frac = back - std::floor(back);
	double focus = sweepHistory_[i0];
	if (frac > 0.0 && i0 > 0)
		focus += frac * (sweepHistory_[i0 - 1] - sweepHistory_[i0]);

	if (scanData_.empty() || contrast > scanMaxContrast_) {
		scanMaxContrast_ = contrast;
		scanMaxIndex_ = scanData_.size();
		std::copy(prevAverage_, prevAverage_ + 3, oldSceneAverage_);
	}
	if (contrast < scanMinContrast_)
		scanMinContrast_ = contrast;
	scanData_.emplace_back(ScanRecord{ focus, contrast, 0.0, 0.0, {}, 0 });
	recordWindows(scanData_.back());

	/* At a limit, keep sampling until the in-flight frames have arrived. */
	bool atLimit = (scanStep_ >= 0.0) ? ftarget_ >= rg.focusMax
					  : ftarget_ <= rg.focusMin;
	if (atLimit)
		sweepTail_++;
	bool limitDone = atLimit && sweepTail_ > static_cast<unsigned>(std::ceil(lat));
	/* Require two consecutive low samples, as single frames can be noisy. */
	const size_t n = scanData_.size();
	bool dropped = n >= 2 &&
		       scanData_[n - 1].contrast < sp.contrastRatio * scanMaxContrast_ &&
		       scanData_[n - 2].contrast < sp.contrastRatio * scanMaxContrast_;

	/*
	 * Closest-subject priority: towards near, go on to the limit; towards
	 * far, stop at the first window whose peak has been passed.
	 */
	const bool closest = windowsInScan();
	if (closest)
		dropped = scanStep_ < 0.0 && chooseClosest(false) >= 0;

	if ((dropped || limitDone) && closest) {
		int w = chooseClosest(scanStep_ > 0.0);
		if (w < 0 && scanState_ == ScanState::Sweep1) {
			LOG(RPiAf, Debug) << "Sweep: no near subject, reverse";
			scanStep_ = -scanStep_;
			scanState_ = ScanState::Sweep2;
			scanData_.clear();
			scanMaxContrast_ = 0.0;
			scanMaxIndex_ = 0;
			sweepTail_ = 0;
			passFromEnd_ = true;
			ftarget_ = std::clamp(ftarget_ + scanStep_, rg.focusMin, rg.focusMax);
			return;
		}
		if (w >= 0) {
			selectWindow(w);
			ftarget_ = std::clamp(fitSweepPeak(w), rg.focusMin, rg.focusMax);
			scanState_ = ScanState::Settle;
			stepCount_ = sp.stepFrames;
			scanData_.clear();
			return;
		}
		/* No window shows a peak: fall back to the combined contrast. */
	}

	if (dropped || limitDone) {
		if (scanState_ == ScanState::Sweep1 &&
		    scanData_[0].contrast >= sp.contrastRatio * scanMaxContrast_) {
			/* Peak not bracketed: sweep back the other way. */
			LOG(RPiAf, Debug) << "Sweep: reverse";
			scanStep_ = -scanStep_;
			scanState_ = ScanState::Sweep2;
			scanData_.clear();
			scanMaxContrast_ = 0.0;
			scanMaxIndex_ = 0;
			sweepTail_ = 0;
			ftarget_ = std::clamp(ftarget_ + scanStep_, rg.focusMin, rg.focusMax);
		} else {
			ftarget_ = std::clamp(fitSweepPeak(), rg.focusMin, rg.focusMax);
			scanState_ = ScanState::Settle;
			stepCount_ = sp.stepFrames;
			scanData_.clear();
		}
		return;
	}

	ftarget_ = std::clamp(ftarget_ + scanStep_, rg.focusMin, rg.focusMax);
	stepCount_ = 0;
}

void Af::doScan(double contrast, double phase, double conf)
{
	/* Record lens position, contrast and phase values for the current scan */
	if (scanData_.empty() || contrast > scanMaxContrast_) {
		scanMaxContrast_ = contrast;
		scanMaxIndex_ = scanData_.size();
		if (scanState_ != ScanState::Fine)
			std::copy(prevAverage_, prevAverage_ + 3, oldSceneAverage_);
	}
	if (contrast < scanMinContrast_)
		scanMinContrast_ = contrast;
	scanData_.emplace_back(ScanRecord{ ftarget_, contrast, phase, conf, {}, 0 });
	if (scanState_ != ScanState::Fine)
		recordWindows(scanData_.back());

	const bool atLimit = (scanStep_ >= 0.0 && ftarget_ >= cfg_.ranges[range_].focusMax) ||
			     (scanStep_ <= 0.0 && ftarget_ <= cfg_.ranges[range_].focusMin);
	const bool closest = scanState_ != ScanState::Fine && windowsInScan();
	bool dropped = contrast < cfg_.speeds[speed_].contrastRatio * scanMaxContrast_;
	if (closest)
		dropped = scanStep_ < 0.0 && chooseClosest(false) >= 0;

	int window = -1;
	if (closest && (atLimit || dropped)) {
		window = chooseClosest(scanStep_ > 0.0);
		if (window < 0 && scanState_ == ScanState::Coarse1) {
			LOG(RPiAf, Debug) << "Scan: no near subject, reverse";
			scanStep_ = -scanStep_;
			scanState_ = ScanState::Coarse2;
			passFromEnd_ = true;
			scanData_.clear();
			scanMaxContrast_ = 0.0;
			scanMaxIndex_ = 0;
			stepCount_ = (ftarget_ == fsmooth_) ? 0 : cfg_.speeds[speed_].stepFrames;
			return;
		}
		if (window >= 0)
			selectWindow(window);
	}

	if (atLimit ||
	    (scanState_ == ScanState::Fine && scanData_.size() >= 3) ||
	    dropped) {
		double pk = findPeak(scanMaxIndex_, window);
		/*
		 * Finished a scan, by hitting a limit or due to constrast dropping off.
		 * If this is a first coarse scan and we didn't bracket the peak, reverse!
		 * If this is a fine scan, or no fine step was defined, we've finished.
		 * Otherwise, start fine scan in opposite direction.
		 */
		if (window < 0 && scanState_ == ScanState::Coarse1 &&
		    scanData_[0].contrast >= cfg_.speeds[speed_].contrastRatio * scanMaxContrast_) {
			scanStep_ = -scanStep_;
			scanState_ = ScanState::Coarse2;
		} else if (scanState_ == ScanState::Fine || cfg_.speeds[speed_].stepFine <= 0.0) {
			ftarget_ = pk;
			scanState_ = ScanState::Settle;
		} else if (scanState_ == ScanState::Coarse1 &&
			   scanData_[0].contrast >= cfg_.speeds[speed_].contrastRatio * scanMaxContrast_) {
			scanStep_ = -scanStep_;
			scanState_ = ScanState::Coarse2;
		} else if (scanStep_ >= 0.0) {
			ftarget_ = std::min(pk + cfg_.speeds[speed_].stepFine,
					    cfg_.ranges[range_].focusMax);
			scanStep_ = -cfg_.speeds[speed_].stepFine;
			scanState_ = ScanState::Fine;
		} else {
			ftarget_ = std::max(pk - cfg_.speeds[speed_].stepFine,
					    cfg_.ranges[range_].focusMin);
			scanStep_ = cfg_.speeds[speed_].stepFine;
			scanState_ = ScanState::Fine;
		}
		scanData_.clear();
	} else
		ftarget_ += scanStep_;

	stepCount_ = (ftarget_ == fsmooth_) ? 0 : cfg_.speeds[speed_].stepFrames;
}

void Af::doAF(double contrast, double phase, double conf)
{
	/* Skip frames at startup and after sensor mode change */
	if (skipCount_ > 0) {
		LOG(RPiAf, Debug) << "SKIP";
		skipCount_--;
		return;
	}

	/* Count frames for which PDAF phase has had same sign */
	if (phase * prevPhase_ <= 0.0)
		sameSignCount_ = 0;
	else
		sameSignCount_++;
	prevPhase_ = phase;

	if (mode_ == AfModeManual)
		return; /* nothing to do */

	if (scanState_ == ScanState::Pdaf) {
		/*
		 * Use PDAF closed-loop control whenever available, in both CAF
		 * mode and (for a limited number of iterations) when triggered.
		 * If PDAF fails (due to poor contrast, noise or large defocus)
		 * for at least dropoutFrames, fall back to a CDAF-based scan
		 * immediately (in triggered-auto) or on scene change (in CAF).
		 */
		if (conf >= cfg_.confEpsilon) {
			if (mode_ == AfModeAuto || sameSignCount_ >= 3)
				doPDAF(phase, conf);
			if (stepCount_ > 0)
				stepCount_--;
			else if (mode_ != AfModeContinuous)
				scanState_ = ScanState::Idle;
			oldSceneContrast_ = contrast;
			std::copy(prevAverage_, prevAverage_ + 3, oldSceneAverage_);
			sceneChangeCount_ = 0;
			dropCount_ = 0;
			return;
		} else {
			dropCount_++;
			if (dropCount_ < cfg_.speeds[speed_].dropoutFrames)
				return;
			if (mode_ != AfModeContinuous) {
				startProgrammedScan();
				return;
			}
			/* else fall through to waiting for a scene change */
		}
	}
	if (scanState_ < ScanState::Coarse1 && mode_ == AfModeContinuous) {
		/*
		 * In CAF mode, not in a scan, and PDAF is unavailable.
		 * Wait for a scene change, followed by stability.
		 */
		if (contrast + 1.0 < cfg_.speeds[speed_].retriggerRatio * oldSceneContrast_ ||
		    oldSceneContrast_ + 1.0 < cfg_.speeds[speed_].retriggerRatio * contrast ||
		    prevAverage_[0] + 1.0 < cfg_.speeds[speed_].retriggerRatio * oldSceneAverage_[0] ||
		    oldSceneAverage_[0] + 1.0 < cfg_.speeds[speed_].retriggerRatio * prevAverage_[0] ||
		    prevAverage_[1] + 1.0 < cfg_.speeds[speed_].retriggerRatio * oldSceneAverage_[1] ||
		    oldSceneAverage_[1] + 1.0 < cfg_.speeds[speed_].retriggerRatio * prevAverage_[1] ||
		    prevAverage_[2] + 1.0 < cfg_.speeds[speed_].retriggerRatio * oldSceneAverage_[2] ||
		    oldSceneAverage_[2] + 1.0 < cfg_.speeds[speed_].retriggerRatio * prevAverage_[2]) {
			oldSceneContrast_ = contrast;
			std::copy(prevAverage_, prevAverage_ + 3, oldSceneAverage_);
			sceneChangeCount_ = 1;
		} else if (sceneChangeCount_)
			sceneChangeCount_++;
		if (sceneChangeCount_ >= cfg_.speeds[speed_].retriggerDelay)
			startProgrammedScan();
	} else if (scanState_ >= ScanState::Coarse1 && fsmooth_ == ftarget_) {
		/*
		 * CDAF-based scanning sequence.
		 * Allow a delay between steps for CDAF FoM statistics to be
		 * updated, and a "settling time" at the end of the sequence.
		 * [A coarse or fine scan can be abandoned if two PDAF samples
		 * allow direct interpolation of the zero-phase lens position.]
		 */
		double c = normaliseContrast(contrast);
		windowsNorm_ = contrast > 0.0 ? c / contrast : 1.0;
		/* Once a window is chosen, the fine scan and the check use it. */
		if (chosenWindow_ >= 0) {
			if (windowsValid_ && static_cast<unsigned>(chosenWindow_) < prevWindows_.size())
				c = prevWindows_[chosenWindow_] * windowsNorm_;
			else
				c = scanMaxContrast_ * cfg_.speeds[speed_].contrastRatio;
		}

		if (stepCount_ > 0)
			stepCount_--;
		else if (scanState_ == ScanState::Settle) {
			if (c >= cfg_.speeds[speed_].contrastRatio * scanMaxContrast_ &&
			    scanMinContrast_ <= cfg_.speeds[speed_].contrastRatio * scanMaxContrast_)
				reportState_ = AfState::Focused;
			else
				reportState_ = AfState::Failed;
			focusedWindow_ = chosenWindow_;
			chosenWindow_ = -1;
			if (mode_ == AfModeContinuous && !pauseFlag_ &&
			    cfg_.speeds[speed_].dropoutFrames > 0)
				scanState_ = ScanState::Pdaf;
			else
				scanState_ = ScanState::Idle;
			dropCount_ = 0;
			sceneChangeCount_ = 0;
			oldSceneContrast_ = std::max(scanMaxContrast_, prevContrast_);
			scanData_.clear();
		} else if (scanState_ == ScanState::Sweep1 || scanState_ == ScanState::Sweep2) {
			doSweep(c);
		} else if (conf >= cfg_.confThresh && earlyTerminationByPhase(phase)) {
			std::copy(prevAverage_, prevAverage_ + 3, oldSceneAverage_);
			scanState_ = ScanState::Settle;
			stepCount_ = (mode_ == AfModeContinuous) ? 0 : cfg_.speeds[speed_].stepFrames;
		} else
			doScan(c, phase, conf);
	}
}

void Af::updateLensPosition()
{
	if (scanState_ >= ScanState::Pdaf) {
		ftarget_ = std::clamp(ftarget_,
				      cfg_.ranges[range_].focusMin,
				      cfg_.ranges[range_].focusMax);
	}

	if (initted_) {
		/* from a known lens position: apply slew rate limit */
		fsmooth_ = std::clamp(ftarget_,
				      fsmooth_ - cfg_.speeds[speed_].maxSlew,
				      fsmooth_ + cfg_.speeds[speed_].maxSlew);
	} else {
		/* from an unknown position: go straight to target, but add delay */
		fsmooth_ = ftarget_;
		initted_ = true;
		skipCount_ = cfg_.skipFrames;
	}
}

void Af::startAF()
{
	/* Use PDAF if the tuning file allows it; else CDAF. */
	if (cfg_.speeds[speed_].pdafGain != 0.0 &&
	    cfg_.speeds[speed_].dropoutFrames > 0 &&
	    (mode_ == AfModeContinuous || cfg_.speeds[speed_].pdafFrames > 0)) {
		if (!initted_) {
			ftarget_ = cfg_.ranges[range_].focusDefault;
			updateLensPosition();
		}
		stepCount_ = (mode_ == AfModeContinuous) ? 0 : cfg_.speeds[speed_].pdafFrames;
		scanState_ = ScanState::Pdaf;
		scanData_.clear();
		dropCount_ = 0;
		oldSceneContrast_ = 0.0;
		sceneChangeCount_ = 0;
		reportState_ = AfState::Scanning;
	} else {
		startProgrammedScan();
		updateLensPosition();
	}
}

void Af::startProgrammedScan()
{
	/*
	 * By default, a triggered (AfModeAuto) scan always starts from
	 * focusMin. With "scan_from_current", it starts from the current lens
	 * position like a CAF scan: Coarse1 probes one direction and reverses
	 * if the peak was not bracketed. This avoids a visible trip to infinity
	 * and a full sweep when the lens is already close to focus.
	 */
	bool fromCurrent = mode_ == AfModeContinuous || cfg_.scanFromCurrent;

	/*
	 * Closest-subject priority needs the near side first: from the near
	 * limit towards far (the first peak is the closest subject), or from
	 * the current position towards near (and back if nothing is found).
	 */
	closestScan_ = closestPriority_ && statsWindows_.size() >= 2;
	chosenWindow_ = -1;
	focusedWindow_ = -1;
	passFromEnd_ = false;

	if (closestScan_) {
		if (!initted_ || !fromCurrent ||
		    fsmooth_ >= cfg_.ranges[range_].focusMax - 2.0 * cfg_.speeds[speed_].stepCoarse) {
			ftarget_ = cfg_.ranges[range_].focusMax;
			scanStep_ = -cfg_.speeds[speed_].stepCoarse;
			scanState_ = ScanState::Coarse2;
			passFromEnd_ = true;
		} else {
			if (fsmooth_ <= cfg_.ranges[range_].focusMin + 2.0 * cfg_.speeds[speed_].stepCoarse) {
				ftarget_ = cfg_.ranges[range_].focusMin;
				passFromEnd_ = true;
			}
			scanStep_ = cfg_.speeds[speed_].stepCoarse;
			scanState_ = passFromEnd_ ? ScanState::Coarse2 : ScanState::Coarse1;
		}
	} else if (!initted_ || !fromCurrent ||
	    fsmooth_ <= cfg_.ranges[range_].focusMin + 2.0 * cfg_.speeds[speed_].stepCoarse) {
		ftarget_ = cfg_.ranges[range_].focusMin;
		scanStep_ = cfg_.speeds[speed_].stepCoarse;
		scanState_ = ScanState::Coarse2;
	} else if (fsmooth_ >= cfg_.ranges[range_].focusMax - 2.0 * cfg_.speeds[speed_].stepCoarse) {
		ftarget_ = cfg_.ranges[range_].focusMax;
		scanStep_ = -cfg_.speeds[speed_].stepCoarse;
		scanState_ = ScanState::Coarse2;
	} else {
		scanStep_ = -cfg_.speeds[speed_].stepCoarse;
		scanState_ = ScanState::Coarse1;
	}
	if (cfg_.speeds[speed_].sweepStep > 0.0) {
		/* Lens must follow ftarget_ exactly, so never exceed maxSlew. */
		double step = std::min(cfg_.speeds[speed_].sweepStep,
				       cfg_.speeds[speed_].maxSlew);
		scanStep_ = std::copysign(step, scanStep_);
		scanState_ = (scanState_ == ScanState::Coarse1) ? ScanState::Sweep1
								: ScanState::Sweep2;
		sweepHistory_.clear();
		sweepTail_ = 0;
	}
	scanMaxContrast_ = 0.0;
	scanMinContrast_ = 1.0e9;
	scanMaxIndex_ = 0;
	scanRefLuma_ = 0.0;
	scanData_.clear();
	stepCount_ = cfg_.speeds[speed_].stepFrames;
	reportState_ = AfState::Scanning;
}

void Af::goIdle()
{
	chosenWindow_ = -1;
	scanState_ = ScanState::Idle;
	reportState_ = AfState::Idle;
	scanData_.clear();
}

/*
 * PDAF phase data are available in prepare(), but CDAF statistics are not
 * available until process(). We are gambling on the availability of PDAF.
 * To expedite feedback control using PDAF, issue the V4L2 lens control from
 * prepare(). Conversely, during scans, we must allow an extra frame delay
 * between steps, to retrieve CDAF statistics from the previous process()
 * so we can terminate the scan early without having to change our minds.
 */

void Af::prepare(Metadata *imageMetadata)
{
	/*
	 * Initialize for triggered scan or start of CAF mode. When the AF
	 * windows have just changed, wait (a few frames at most) for statistics
	 * measured on them, so that the scan does not start on the old windows.
	 */
	bool waiting = false;
	if (scanState_ == ScanState::Trigger) {
		if (!statsWindows_.empty() && !windowsValid_ && !windowsTimedOut_ &&
		    windowsWait_ < cfg_.floatingWaitFrames) {
			windowsWait_++;
			waiting = true;
			LOG(RPiAf, Debug) << "Trigger waits for the windows' statistics";
		} else {
			if (windowsWait_ && !windowsValid_ && !statsWindows_.empty()) {
				/* Don't wait again until exact statistics come back. */
				windowsTimedOut_ = true;
				LOG(RPiAf, Debug) << "No exact window statistics, using the grid";
			}
			windowsWait_ = 0;
			startAF();
		}
	}

	if (initted_ && !waiting) {
		/* Get PDAF from the embedded metadata, and run AF algorithm core */
		PdafRegions regions;
		double phase = 0.0, conf = 0.0;
		double oldFt = ftarget_;
		double oldFs = fsmooth_;
		ScanState oldSs = scanState_;
		uint32_t oldSt = stepCount_;
		if (imageMetadata->get("pdaf.regions", regions) == 0)
			getPhase(regions, phase, conf);
		doAF(prevContrast_, phase, irFlag_ ? 0 : conf);
		updateLensPosition();
		LOG(RPiAf, Debug) << std::fixed << std::setprecision(2)
				  << static_cast<unsigned int>(reportState_)
				  << " sst" << static_cast<unsigned int>(oldSs)
				  << "->" << static_cast<unsigned int>(scanState_)
				  << " stp" << oldSt << "->" << stepCount_
				  << " ft" << oldFt << "->" << ftarget_
				  << " fs" << oldFs << "->" << fsmooth_
				  << " cont=" << (int)prevContrast_
				  << " phase=" << (int)phase << " conf=" << (int)conf
				  << (irFlag_ ? " IR" : "");
	}

	/* Report status and produce new lens setting */
	AfStatus status;
	if (pauseFlag_)
		status.pauseState = (scanState_ == ScanState::Idle) ? AfPauseState::Paused
								    : AfPauseState::Pausing;
	else
		status.pauseState = AfPauseState::Running;

	if (mode_ == AfModeAuto && scanState_ != ScanState::Idle)
		status.state = AfState::Scanning;
	else if (mode_ == AfModeManual)
		status.state = AfState::Idle;
	else
		status.state = reportState_;
	status.lensSetting = initted_ ? std::optional<int>(cfg_.map.eval(fsmooth_))
				      : std::nullopt;
	if (focusedWindow_ >= 0 && status.state == AfState::Focused)
		status.focusedWindow = focusedWindow_;
	imageMetadata->set("af.status", status);
}

void Af::process(StatisticsPtr &stats, Metadata *imageMetadata)
{
	std::vector<double> fom;
	windowsValid_ = getWindowsContrast(*stats, prevContrast_, fom);
	prevWindows_ = windowsValid_ ? fom : std::vector<double>{};
	if (windowsValid_) {
		windowsTimedOut_ = false;
		AfWindowsStatus windowsStatus;
		windowsStatus.fom = std::move(fom);
		imageMetadata->set("af.windows.status", windowsStatus);
	} else {
		prevContrast_ = getContrast(stats->focusRegions);
	}
	irFlag_ = getAverageAndTestIr(stats->awbRegions, prevAverage_);
}

/* Controls */

void Af::setRange(AfRange r)
{
	LOG(RPiAf, Debug) << "setRange: " << (unsigned)r;
	if (r < AfAlgorithm::AfRangeMax)
		range_ = r;
}

void Af::setSpeed(AfSpeed s)
{
	LOG(RPiAf, Debug) << "setSpeed: " << (unsigned)s;
	if (s < AfAlgorithm::AfSpeedMax) {
		if (scanState_ == ScanState::Pdaf &&
		    cfg_.speeds[s].pdafFrames > cfg_.speeds[speed_].pdafFrames)
			stepCount_ += cfg_.speeds[s].pdafFrames - cfg_.speeds[speed_].pdafFrames;
		speed_ = s;
	}
}

void Af::setClosestPriority(bool closest)
{
	closestPriority_ = closest;
}

void Af::setMetering(bool mode)
{
	if (useWindows_ != mode) {
		useWindows_ = mode;
		invalidateWeights();
		updateStatsWindows();
	}
}

void Af::setWindows(std::span<libcamera::Rectangle const> wins)
{
	windows_.clear();
	for (auto &w : wins) {
		LOG(RPiAf, Debug) << "Window: "
				  << w.x << ", "
				  << w.y << ", "
				  << w.width << ", "
				  << w.height;
		windows_.push_back(w);
		if (windows_.size() >= MaxWindows)
			break;
	}

	if (useWindows_)
		invalidateWeights();
	updateStatsWindows();
}

double Af::getDefaultLensPosition() const
{
	return cfg_.ranges[AfRangeNormal].focusDefault;
}

void Af::getLensLimits(double &min, double &max) const
{
	/* Limits for manual focus are set by map, not by ranges */
	min = cfg_.map.domain().start;
	max = cfg_.map.domain().end;
}

bool Af::setLensPosition(double dioptres, int *hwpos, bool force)
{
	bool changed = false;

	if (mode_ == AfModeManual || force) {
		LOG(RPiAf, Debug) << "setLensPosition: " << dioptres;
		ftarget_ = cfg_.map.domain().clamp(dioptres);
		changed = !(initted_ && fsmooth_ == ftarget_);
		updateLensPosition();
	}

	if (hwpos)
		*hwpos = cfg_.map.eval(fsmooth_);

	return changed;
}

bool Af::syncLensPosition(int32_t hwpos)
{
	auto [inv, ok] = cfg_.map.inverse();
	if (inv.empty()) {
		LOG(RPiAf, Warning) << "syncLensPosition: lens map cannot be inverted";
		return false;
	}
	if (!ok)
		LOG(RPiAf, Warning) << "syncLensPosition: lens map is not monotonic";

	double d = cfg_.map.domain().clamp(inv.eval(inv.domain().clamp(hwpos)));
	LOG(RPiAf, Debug) << "syncLensPosition: hw " << hwpos << " -> " << d;

	/* No slew and no skip: the lens is already there. */
	ftarget_ = d;
	fsmooth_ = d;
	initted_ = true;
	return true;
}

std::optional<double> Af::getLensPosition() const
{
	/*
	 * \todo We ought to perform some precise timing here to determine
	 * the current lens position.
	 */
	return initted_ ? std::optional<double>(fsmooth_) : std::nullopt;
}

void Af::cancelScan()
{
	LOG(RPiAf, Debug) << "cancelScan";
	if (mode_ == AfModeAuto)
		goIdle();
}

void Af::triggerScan()
{
	LOG(RPiAf, Debug) << "triggerScan";
	if (mode_ == AfModeAuto && scanState_ == ScanState::Idle)
		scanState_ = ScanState::Trigger;
}

void Af::setMode(AfAlgorithm::AfMode mode)
{
	LOG(RPiAf, Debug) << "setMode: " << (unsigned)mode;
	if (mode_ != mode) {
		mode_ = mode;
		pauseFlag_ = false;
		if (mode == AfModeContinuous)
			scanState_ = ScanState::Trigger;
		else if (mode != AfModeAuto || scanState_ < ScanState::Coarse1)
			goIdle();
	}
}

AfAlgorithm::AfMode Af::getMode() const
{
	return mode_;
}

void Af::pause(AfAlgorithm::AfPause pause)
{
	LOG(RPiAf, Debug) << "pause: " << (unsigned)pause;
	if (mode_ == AfModeContinuous) {
		if (pause == AfPauseResume && pauseFlag_) {
			pauseFlag_ = false;
			if (scanState_ < ScanState::Coarse1)
				scanState_ = ScanState::Trigger;
		} else if (pause != AfPauseResume && !pauseFlag_) {
			pauseFlag_ = true;
			if (pause == AfPauseImmediate || scanState_ < ScanState::Coarse1) {
				scanState_ = ScanState::Idle;
				scanData_.clear();
			}
		}
	}
}

// Register algorithm with the system.
static Algorithm *create(Controller *controller)
{
	return (Algorithm *)new Af(controller);
}
static RegisterAlgorithm reg(NAME, &create);
