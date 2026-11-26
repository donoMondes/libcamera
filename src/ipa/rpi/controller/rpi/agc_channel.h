/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2023, Raspberry Pi Ltd
 *
 * AGC/AEC control algorithm
 */
#pragma once

#include <map>
#include <string>
#include <vector>

#include <libcamera/base/utils.h>

#include <libipa/pwl.h>

#include "../agc_status.h"
#include "../awb_status.h"
#include "../controller.h"

/* This is our implementation of AGC. */

namespace RPiController {

using AgcChannelTotalExposures = std::vector<libcamera::utils::Duration>;

struct AgcMeteringMode {
	std::vector<double> weights;
	int read(const libcamera::ValueNode &params);
};

struct AgcExposureMode {
	std::vector<libcamera::utils::Duration> exposureTime;
	std::vector<double> gain;
	/*
	 * Optional f-number per stage, used only when the aperture is
	 * automatic; 0 means wide open. Empty: smallest opening at stage 0,
	 * wide open from stage 1.
	 */
	std::vector<double> aperture;
	int read(const libcamera::ValueNode &params);
};

struct AgcConstraint {
	enum class Bound { LOWER = 0,
			   UPPER = 1 };
	Bound bound;
	double qLo;
	double qHi;
	libcamera::ipa::Pwl yTarget;
	int read(const libcamera::ValueNode &params);
};

typedef std::vector<AgcConstraint> AgcConstraintMode;

struct AgcChannelConstraint {
	enum class Bound { LOWER = 0,
			   UPPER = 1 };
	Bound bound;
	unsigned int channel;
	double factor;
	int read(const libcamera::ValueNode &params);
};

struct AgcConfig {
	int read(const libcamera::ValueNode &params);
	std::map<std::string, AgcMeteringMode> meteringModes;
	std::map<std::string, AgcExposureMode> exposureModes;
	std::map<std::string, AgcConstraintMode> constraintModes;
	std::vector<AgcChannelConstraint> channelConstraints;
	libcamera::ipa::Pwl yTarget;
	double speed;
	uint16_t startupFrames;
	unsigned int convergenceFrames;
	double maxChange;
	double minChange;
	double fastReduceThreshold;
	double speedUpThreshold;
	std::string defaultMeteringMode;
	std::string defaultExposureMode;
	std::string defaultConstraintMode;
	double baseEv;
	libcamera::utils::Duration defaultExposureTime;
	double defaultAnalogueGain;
	double stableRegion;
	bool desaturate;
	double maxDigitalGain;
};

class AgcChannel
{
public:
	AgcChannel();
	int read(const libcamera::ValueNode &params,
		 const Controller::HardwareConfig &hardwareConfig);
	unsigned int getConvergenceFrames() const;
	std::vector<double> const &getWeights() const;
	void setEv(double ev);
	void setFlickerPeriod(libcamera::utils::Duration flickerPeriod);
	void setMaxExposureTime(libcamera::utils::Duration maxExposureTime);
	void setFixedExposureTime(libcamera::utils::Duration fixedExposureTime);
	void setFixedGain(double fixedGain);
	void setMeteringMode(std::string const &meteringModeName);
	void setExposureMode(std::string const &exposureModeName);
	void setConstraintMode(std::string const &contraintModeName);
	void setApertureAuto(bool apertureAuto);
	void enableAutoExposure();
	void disableAutoExposure();
	bool autoExposureEnabled() const;
	void enableAutoGain();
	void disableAutoGain();
	bool autoGainEnabled() const;
	void switchMode(CameraMode const &cameraMode, Metadata *metadata);
	void prepare(Metadata *imageMetadata);
	void process(StatisticsPtr &stats, DeviceStatus const &deviceStatus, Metadata *imageMetadata,
		     const AgcChannelTotalExposures &channelTotalExposures);

private:
	bool updateLockStatus(DeviceStatus const &deviceStatus);
	AgcConfig config_;
	void housekeepConfig();
	void fetchApertureStatus(Metadata *imageMetadata, double &frameFactor);
	void fetchCurrentExposure(DeviceStatus const &deviceStatus, double frameFactor);
	void fetchAwbStatus(Metadata *imageMetadata);
	void computeGain(StatisticsPtr &statistics, Metadata *imageMetadata,
			 double &gain, double &targetY);
	void computeTargetExposure(double gain);
	void filterExposure();
	bool applyChannelConstraints(const AgcChannelTotalExposures &channelTotalExposures);
	bool applyDigitalGain(double gain, double targetY, bool channelBound);
	void divideUpExposure();
	bool apertureAutoActive() const;
	double stageAperture(unsigned int stage) const;
	double quantiseAperture(double aperture);
	void writeAndFinish(Metadata *imageMetadata, bool desaturate);
	libcamera::utils::Duration limitExposureTime(libcamera::utils::Duration exposureTime);
	double limitGain(double gain) const;
	AgcMeteringMode *meteringMode_;
	AgcExposureMode *exposureMode_;
	AgcConstraintMode *constraintMode_;
	CameraMode mode_;
	uint64_t frameCount_;
	AwbStatus awb_;
	struct ExposureValues {
		ExposureValues();

		libcamera::utils::Duration exposureTime;
		double analogueGain;
		double digitalGain;
		libcamera::utils::Duration totalExposure;
		libcamera::utils::Duration totalExposureNoDG; /* without digital gain */
	};
	ExposureValues current_; /* values for the current frame */
	ExposureValues target_; /* calculate the values we want here */
	ExposureValues filtered_; /* these values are filtered towards target */
	AgcStatus status_;
	int lockCount_;
	DeviceStatus lastDeviceStatus_;
	libcamera::utils::Duration lastTargetExposure_;
	/* Below here the "settings" that applications can change. */
	std::string meteringModeName_;
	std::string exposureModeName_;
	std::string constraintModeName_;
	double ev_;
	libcamera::utils::Duration flickerPeriod_;
	libcamera::utils::Duration maxExposureTime_;
	/*
	 * With a known lens aperture N, exposures are handled internally as
	 * exposureTime * gain / N^2 ("effective" exposure), so that an iris
	 * change is compensated on the same frame. apertureFactor_ is N^2 for
	 * the most recently commanded aperture, 1.0 while it is unknown.
	 */
	double apertureFactor_;
	bool apertureKnown_;
	/* Automatic aperture (patch B): requested, and what the iris allows. */
	bool apertureAuto_;
	bool irisControllable_;
	double apertureMin_;
	double apertureMax_;
	int lastApertureStep_; /* 1/3-stop steps from apertureMin_, -1 = none */
	libcamera::utils::Duration fixedExposureTime_;
	double fixedGain_;
};

} /* namespace RPiController */
