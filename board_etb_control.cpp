#include "pch.h"

#include "board_etb_control.h"
#include "board_learn_run.h"

#include <algorithm>

static constexpr uint8_t HD_MODE_ROAD = 0x1;
static constexpr uint8_t HD_MODE_SPORT = 0x3;
static constexpr uint8_t HD_MODE_TRACK = 0x4;
static constexpr uint8_t HD_MODE_TRACK_PLUS = 0x7;
static constexpr uint8_t HD_MODE_USER_A = 0x8;
static constexpr uint8_t HD_MODE_USER_B = 0x9;
static constexpr uint8_t HD_MODE_RAIN = 0xC;

extern StoredValueSensor luaGauges[LUA_GAUGE_COUNT];

namespace {
static constexpr float ENGINE_BRAKING_DEFAULT_ETB_OFFSET_MODE_1 = 1.7f;
static constexpr float ENGINE_BRAKING_DEFAULT_ETB_OFFSET_MODE_2 = 1.2f;
static constexpr float ENGINE_BRAKING_DEFAULT_ETB_OFFSET_MODE_3 = 0.8f;
static constexpr float ENGINE_BRAKING_DEFAULT_ETB_OFFSET_MODE_4 = 0.5f;
static constexpr float ENGINE_BRAKING_DEFAULT_ETB_OFFSET_MODE_5 = 0.0f;
static constexpr float ENGINE_BRAKING_DEFAULT_RPM_ENGAGE = 1300.0f;
static constexpr float ENGINE_BRAKING_DEFAULT_RPM_FULL = 4500.0f;
static constexpr float ENGINE_BRAKING_DEFAULT_MIN_VSS = 3.0f;
static constexpr float ENGINE_BRAKING_DEFAULT_MAX_BASE_ETB_TARGET = 10.0f;
static constexpr uint16_t VMAX_DEFAULT_LIMIT = 0;
static constexpr uint16_t VMAX_DEFAULT_LIMIT_RANGE = 10;
static constexpr float VMAX_LIMIT_RELEASE_HYSTERESIS = 2.0f;
static constexpr float VMAX_LIMIT_MAX_DT = 0.25f;
static constexpr float VMAX_LIMIT_MIN_CLOSE_RATE = 60.0f;
static constexpr float VMAX_LIMIT_CLOSE_RATE_PER_KPH = 25.0f;
static constexpr float VMAX_LIMIT_OPEN_RATE = 10.0f;

static constexpr float etbTargetSlewDefaultOpeningBins[ETB_TARGET_SLEW_BINS_COUNT] = {
	0.0f, 5.0f, 10.0f, 15.0f, 20.0f, 25.0f, 30.0f, 40.0f, 50.0f, 60.0f, 80.0f, 100.0f
};

static constexpr float etbTargetSlewDefaultMaxUpRate[ETB_TARGET_SLEW_BINS_COUNT] = {
	20.0f, 25.0f, 50.0f, 62.5f, 100.0f, 166.7f, 200.0f, 230.0f, 260.0f, 300.0f, 350.0f, 400.0f
};

static constexpr float etbTargetSlewDefaultMaxDownRate[ETB_TARGET_SLEW_BINS_COUNT] = {
	20.0f, 25.0f, 50.0f, 62.5f, 100.0f, 166.7f, 200.0f, 230.0f, 260.0f, 300.0f, 350.0f, 400.0f
};

struct HarleyRideModeState {
	uint8_t activeMode = HD_MODE_SPORT;
	uint8_t requestedMode = HD_MODE_SPORT;
	uint8_t engineMap = 0x3;
	uint8_t engineBrake = 0x1;
	uint8_t throttleResponse = 0x1;
	float engineBrakeEtbOffset = 0.0f;
};

HarleyRideModeState harleyRideModeState;

struct EtbTargetSlewState {
	Timer timer;
	float limitedTarget = 0.0f;
	bool initialized = false;
};

EtbTargetSlewState etbTargetSlewState;

struct VmaxLimiterState {
	Timer timer;
	float lastValidSpeed = 0.0f;
	float targetCap = 100.0f;
	bool hasLastValidSpeed = false;
	bool active = false;
	bool initialized = false;
};

VmaxLimiterState vmaxLimiterState;

float getEtbTargetSlewRate(float target, const float (&rates)[ETB_TARGET_SLEW_BINS_COUNT]) {
	float rate = interpolate2d(target, config->etbTargetSlewOpeningBins, rates);
	return std::max(rate, 0.0f);
}

float slewEtbTargetToward(float currentTarget, float requestedTarget, float maxOpeningRate, float maxClosingRate, float dt) {
	const float delta = requestedTarget - currentTarget;

	if (delta > 0.0f) {
		return currentTarget + std::min(delta, maxOpeningRate * dt);
	}

	if (delta < 0.0f) {
		if (maxClosingRate <= 0.0f) {
			// Fail toward the old behavior: an invalid/unset closing rate should not hold the throttle open.
			return requestedTarget;
		}

		return currentTarget - std::min(-delta, maxClosingRate * dt);
	}

	return currentTarget;
}

uint8_t highNibble(uint8_t value) {
	return (value >> 4) & 0x0F;
}

uint8_t lowNibble(uint8_t value) {
	return value & 0x0F;
}

bool isValidHarleyRideMode(uint8_t mode) {
	switch (mode) {
		case HD_MODE_ROAD:
		case HD_MODE_SPORT:
		case HD_MODE_TRACK:
		case HD_MODE_TRACK_PLUS:
		case HD_MODE_USER_A:
		case HD_MODE_USER_B:
		case HD_MODE_RAIN:
			return true;
		default:
			return false;
	}
}

bool isValidHarleyEngineMap(uint8_t map) {
	switch (map) {
		case 0x1:
		case 0x2:
		case 0x3:
		case 0x5:
			return true;
		default:
			return false;
	}
}

bool isValidHarleyEngineBrake(uint8_t engineBrake) {
	return engineBrake >= 0x1 && engineBrake <= 0x5;
}

bool isValidHarleyThrottleResponse(uint8_t throttleResponse) {
	return throttleResponse >= 0x1 && throttleResponse <= 0x5;
}

float getDecelEtbOffsetByEngineBrakeMode(uint8_t engineBrakeMode) {
	// Higher engineBrakeMode means stronger engine braking (more throttle closing).
	switch (engineBrakeMode) {
		case 0x1:
			return config->engineBrakingEtbOffsetMode1;
		case 0x2:
			return config->engineBrakingEtbOffsetMode2;
		case 0x3:
			return config->engineBrakingEtbOffsetMode3;
		case 0x4:
			return config->engineBrakingEtbOffsetMode4;
		case 0x5:
			return config->engineBrakingEtbOffsetMode5;
		default:
			return config->engineBrakingEtbOffsetMode5;
	}
}

float applyEngineBrakingOffset(float currentEtbTarget) {
	if (!engine->rpmCalculator.isRunning()) {
		harleyRideModeState.engineBrakeEtbOffset = 0.0f;
		return currentEtbTarget;
	}

	auto app = Sensor::get(SensorType::AcceleratorPedal);
	if (!app || app.Value > 1.0f) {
		harleyRideModeState.engineBrakeEtbOffset = 0.0f;
		return currentEtbTarget;
	}

	float rpm = Sensor::getOrZero(SensorType::Rpm);
	float vss = Sensor::getOrZero(SensorType::VehicleSpeed);

	float minRpmEngage = config->engineBrakingRpmEngage;
	if (minRpmEngage < 0.0f) {
		minRpmEngage = 0.0f;
	}

	float rpmFullEffect = config->engineBrakingRpmFull;
	if (rpmFullEffect <= minRpmEngage) {
		rpmFullEffect = minRpmEngage + 1.0f;
	}

	float minVss = config->engineBrakingMinVss;
	if (minVss < 0.0f) {
		minVss = 0.0f;
	}

	float maxBaseEtbTarget = config->engineBrakingMaxBaseEtbTarget;
	if (maxBaseEtbTarget < 0.0f) {
		maxBaseEtbTarget = 0.0f;
	}

	bool isCurrentlyCoasting = engine->module<IdleController>().unmock().isIdleCoasting;
	// Only influence closed-throttle decel, not idle or pedal-driven operation.
	if (rpm < minRpmEngage || vss < minVss || currentEtbTarget > maxBaseEtbTarget || !isCurrentlyCoasting) {
		harleyRideModeState.engineBrakeEtbOffset = 0.0f;
		return currentEtbTarget;
	}

	float modeOffset = getDecelEtbOffsetByEngineBrakeMode(harleyRideModeState.engineBrake);
	float rpmFactor = interpolateClamped(minRpmEngage, 0.0f, rpmFullEffect, 1.0f, rpm);
	harleyRideModeState.engineBrakeEtbOffset = modeOffset * rpmFactor;

	return currentEtbTarget + harleyRideModeState.engineBrakeEtbOffset;
}

float applyVmaxLimit(float currentEtbTarget) {
	auto& state = vmaxLimiterState;
	const auto vmaxLimit = config->vmaxLimit;
	if (vmaxLimit == 0) {
		state.active = false;
		state.initialized = false;
		state.targetCap = currentEtbTarget;
		return currentEtbTarget;
	}

	auto vss = Sensor::get(SensorType::VehicleSpeed);
	if (vss.Valid) {
		state.lastValidSpeed = std::max(vss.Value, 0.0f);
		state.hasLastValidSpeed = true;
	} else {
		// If already limiting, keep using the last valid speed instead of reopening.
		if (!state.active || !state.hasLastValidSpeed) {
			return currentEtbTarget;
		}
	}

	const float range = std::max(static_cast<float>(config->vmaxLimitRange), 1.0f);
	const float limitStartSpeed = static_cast<float>(vmaxLimit);
	const float fullyLimitedSpeed = limitStartSpeed + range;
	const float releaseSpeed = std::max(limitStartSpeed - VMAX_LIMIT_RELEASE_HYSTERESIS, 0.0f);
	const float speed = state.hasLastValidSpeed ? state.lastValidSpeed : vss.Value;
	efitick_t nowNt = getTimeNowNt();

	if (!state.initialized) {
		state.timer.reset(nowNt);
		state.targetCap = currentEtbTarget;
		state.initialized = true;
	}

	float dt = state.timer.getElapsedSecondsAndReset(nowNt);
	if (dt <= 0.0f || dt > VMAX_LIMIT_MAX_DT) {
		dt = 0.0f;
	}

	if (!state.active && speed < limitStartSpeed) {
		state.targetCap = currentEtbTarget;
		return currentEtbTarget;
	}

	state.active = true;

	// Ratchet closed above Vmax, hold through the deadband, and only reopen slowly below release.
	if (speed >= limitStartSpeed) {
		const float linearTarget = clampPercentValue(interpolateClamped(
			limitStartSpeed,
			currentEtbTarget,
			fullyLimitedSpeed,
			0.0f,
			speed
		));
		const float overspeed = std::max(speed - limitStartSpeed, 0.0f);
		const float closeRate = VMAX_LIMIT_MIN_CLOSE_RATE + overspeed * VMAX_LIMIT_CLOSE_RATE_PER_KPH;

		state.targetCap = std::min(state.targetCap, linearTarget);
		if (overspeed > 0.0f) {
			state.targetCap -= closeRate * dt;
		}
	} else if (speed < releaseSpeed) {
		state.targetCap += VMAX_LIMIT_OPEN_RATE * dt;
	}

	state.targetCap = clampPercentValue(state.targetCap);

	if (speed < releaseSpeed && state.targetCap >= currentEtbTarget) {
		state.active = false;
		state.targetCap = currentEtbTarget;
		return currentEtbTarget;
	}

	return std::min(currentEtbTarget, state.targetCap);
}

float applyEtbTargetSlewLimit(float requestedEtbTarget) {
	auto& state = etbTargetSlewState;

	if (!engine->rpmCalculator.isRunning()) {
		state.initialized = false;
		return requestedEtbTarget;
	}

	// Invalid pedal should immediately pass through the safe (usually closed) command.
	auto app = Sensor::get(SensorType::AcceleratorPedal);
	if (!app) {
		state.initialized = false;
		return requestedEtbTarget;
	}

	efitick_t nowNt = getTimeNowNt();
	if (!state.initialized) {
		state.timer.reset(nowNt);
		state.limitedTarget = requestedEtbTarget;
		state.initialized = true;
		return requestedEtbTarget;
	}

	float dt = state.timer.getElapsedSecondsAndReset(nowNt);
	constexpr float ETB_TARGET_SLEW_MAX_DT = 0.25f;
	if (dt <= 0.0f || dt > ETB_TARGET_SLEW_MAX_DT) {
		// After long pauses, re-sync to avoid one giant stale-dt slew step.
		state.limitedTarget = requestedEtbTarget;
		return requestedEtbTarget;
	}

	float upRate = getEtbTargetSlewRate(state.limitedTarget, config->etbTargetSlewMaxUpRate);
	float downRate = getEtbTargetSlewRate(state.limitedTarget, config->etbTargetSlewMaxDownRate);
	float limitedTarget = slewEtbTargetToward(state.limitedTarget, requestedEtbTarget, upRate, downRate, dt);

	state.limitedTarget = clampPercentValue(limitedTarget);
	return state.limitedTarget;
}
} // namespace

void boardEtbControlApplyDefaults() {
	config->engineBrakingEtbOffsetMode1 = ENGINE_BRAKING_DEFAULT_ETB_OFFSET_MODE_1;
	config->engineBrakingEtbOffsetMode2 = ENGINE_BRAKING_DEFAULT_ETB_OFFSET_MODE_2;
	config->engineBrakingEtbOffsetMode3 = ENGINE_BRAKING_DEFAULT_ETB_OFFSET_MODE_3;
	config->engineBrakingEtbOffsetMode4 = ENGINE_BRAKING_DEFAULT_ETB_OFFSET_MODE_4;
	config->engineBrakingEtbOffsetMode5 = ENGINE_BRAKING_DEFAULT_ETB_OFFSET_MODE_5;
	config->engineBrakingRpmEngage = ENGINE_BRAKING_DEFAULT_RPM_ENGAGE;
	config->engineBrakingRpmFull = ENGINE_BRAKING_DEFAULT_RPM_FULL;
	config->engineBrakingMinVss = ENGINE_BRAKING_DEFAULT_MIN_VSS;
	config->engineBrakingMaxBaseEtbTarget = ENGINE_BRAKING_DEFAULT_MAX_BASE_ETB_TARGET;
	config->vmaxLimit = VMAX_DEFAULT_LIMIT;
	config->vmaxLimitRange = VMAX_DEFAULT_LIMIT_RANGE;

	copyArray(config->etbTargetSlewOpeningBins, etbTargetSlewDefaultOpeningBins);
	copyArray(config->etbTargetSlewMaxUpRate, etbTargetSlewDefaultMaxUpRate);
	copyArray(config->etbTargetSlewMaxDownRate, etbTargetSlewDefaultMaxDownRate);
}

void boardRidingModesPublishLive() {
	const efitick_t nowNt = getTimeNowNt();
	luaGauges[0].setValidValue(harleyRideModeState.activeMode, nowNt);
	luaGauges[1].setValidValue(harleyRideModeState.requestedMode, nowNt);
	luaGauges[2].setValidValue(harleyRideModeState.engineMap, nowNt);
	luaGauges[3].setValidValue(harleyRideModeState.engineBrake, nowNt);
	luaGauges[4].setValidValue(harleyRideModeState.throttleResponse, nowNt);
	luaGauges[5].setValidValue(harleyRideModeState.engineBrakeEtbOffset, nowNt);
}

void boardRidingModesProcessRx134(const CANRxFrame& frame) {
	const uint8_t engineMap = highNibble(frame.data8[0]);
	const uint8_t engineBrake = lowNibble(frame.data8[0]);
	const uint8_t throttleResponse = highNibble(frame.data8[1]);
	const uint8_t activeConfirmedMode = lowNibble(frame.data8[2]);
	const uint8_t requestedMode = highNibble(frame.data8[3]);

	if (isValidHarleyEngineMap(engineMap)) {
		harleyRideModeState.engineMap = engineMap;
	}

	if (isValidHarleyEngineBrake(engineBrake)) {
		harleyRideModeState.engineBrake = engineBrake;
	}

	if (isValidHarleyThrottleResponse(throttleResponse)) {
		harleyRideModeState.throttleResponse = throttleResponse;
	}

	if (isValidHarleyRideMode(requestedMode)) {
		harleyRideModeState.requestedMode = requestedMode;
		harleyRideModeState.activeMode = requestedMode;
	} else if (isValidHarleyRideMode(activeConfirmedMode)) {
		harleyRideModeState.activeMode = activeConfirmedMode;
	}
}

void boardRidingModesComposeTx148(uint8_t& b0, uint8_t& b1) {
	b0 = (harleyRideModeState.engineMap << 4) | harleyRideModeState.engineBrake;
	b1 = (harleyRideModeState.throttleResponse << 4);
}

uint8_t boardGetHarleyEngineMap() {
	return harleyRideModeState.engineMap;
}

float boardAdjustEtbTarget(float currentEtbTarget) {
	return applyEngineBrakingOffset(currentEtbTarget);
}

float boardAdjustEtbTargetFinal(float currentEtbTarget) {
	// The learning run holds the throttle at its VE column instead of following the pedal.
	// Vmax limiter, slew limit, ETB rev limiter and min/max position still apply.
	if (learnRun.isThrottleOverrideActive()) {
		currentEtbTarget = learnRun.getThrottleTarget();
	}

	float targetWithVmaxLimit = applyVmaxLimit(currentEtbTarget);
	return applyEtbTargetSlewLimit(targetWithVmaxLimit);
}
