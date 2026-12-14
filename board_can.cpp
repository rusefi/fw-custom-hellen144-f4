#include "pch.h"
#include "storage.h"

#include "engine_state.h"
#include "board_types.h"

#include "board_can.h"
#include "generated/live_data_generated/board_actuator_state_generated.h"

#include <cmath>
#include <cstdint>

#include "board_etb_control.h"
#include "board_uds.h"
#include "board_config.h"
#include "board_autotune.h"
#include "board_atIdleBase.h"
#include "board_learn_run.h"
#include "cruise_control.h"
#include "electronic_throttle.h"
#include "error_handling.h"
#include "exp_average.h"
#include "malfunction_central.h"
#include "shutdown_controller.h"
#include "trigger_central.h"

static uint8_t frameCounter142 = 0x0;
// Alpha-filtered RPM for the dashboard only; control paths keep using the raw sensor
static ExpAverage dashboardRpmFilter;
static uint8_t frameCounter144 = 0x0;
static uint8_t frameCounter146_342 = 0x0;
static uint8_t frameCounter148 = 0x40;

static bool harleyKeepAlive = true;
static bool harleyIgnitionOffRequested = false;
static bool harleyIgnitionOffRequestedPrev = false;
static bool harleyIgnitionOnRequested = false;
static bool harleyIgnitionOnRequestedPrev = false;
// Starts as "pressed" so a switch already reporting pressed at power-up is not taken as a press
static bool cruiseEnablePressedPrev = true;
static bool cruiseDecPressedPrev = false;
static bool cruiseIncPressedPrev = false;
static efitick_t cruiseDecPressStartNt = 0;
static efitick_t cruiseIncPressStartNt = 0;
static efitick_t cruiseDecLastRepeatNt = 0;
static efitick_t cruiseIncLastRepeatNt = 0;
static bool jssStopRequestActive = false;
static uint32_t lastReceivedOdometer = 0;

// CFC
static bool  cfcForce         = false;
static bool  cfcHighSpeedMode = false;
static Timer cfcRunOnTimer;

static bool  cfcUserForceOn     = false;
static bool  cfcTgsHoldArmed    = false;
static bool  cfcTgsPressHandled = false;
static Timer cfcUserForceTimer;
static Timer cfcUserForceInhibitTimer;

// CCFC
static bool ccfcForce       = false;
static bool ccfcHighAmbMode = false;

// Are set by CAN Bus frame 0x3C4
static ccfcModes_e ccfcMode      = ccfcModes_e::Off; 
static bool        ccfcActivated = false;

// Purge Valve Solenoid
static bool prgselForce = false;

// CPC
static bool cpcForce       = false;
static bool cpcUserForceOn = false;

static board_actuator_state_s boardActuatorState;

template<>
const board_actuator_state_s* getLiveData(size_t) {
	return &boardActuatorState;
}

// Vehicles without a jiffy stand switch must never report the stand as down
static bool isJssDown() {
	return config->jssInstalled && engine->engineState.jssState != 0;
}

void setCfcForce(bool state) {
	cfcForce = state;
}

void inhibitCfcUserForce() {
	cfcUserForceInhibitTimer.reset();
}

void setCcfcForce(bool state) {
	ccfcForce = state;
}

void setPrgselForce(bool state) {
	if(!config->prgselInstalled) {
		prgselPwm.setFrequency(NAN);
		prgselForce = false;
		return;
	}

	if(state && !config->prgselActive)
		prgselPwm.setFrequency(config->prgselPWMFreq);
	else if(!state && !config->prgselActive)
		prgselPwm.setFrequency(NAN);

	prgselForce = state;
}

void setCpcForce(bool state) {
	cpcForce = state;
}

struct CruiseGearLimits {
	bool allowCruise;
	float minSpeedKph;
	float maxSpeedKph;
};

namespace {

/* Gear voltages (Pin 29 - Pin 78) for respective gears
	1: 0.484V => 09.68% => 0x10
	N: 0.872V => 17.44% => 0xA0
	2: 1.262V => 25,24% => 0x20
	3: 2.098V => 41,96% => 0x30
	4: 2.874V => 57,48% => 0x40
	5: 3.643V => 72,86% => 0x50
	6: 4.439V => 88,78% => 0x60
*/
constexpr float   harleyGearVoltages[] = {0.872f, 0.484f, 1.262f, 2.098f, 2.874f, 3.643f, 4.439f};
constexpr float   harleyGearRange      = 0.250f;
constexpr float   harleyNGearRange     = 0.125f;

constexpr uint8_t HARLEY_GEAR_UNKNOWN  = 7;

struct HarleyGearRange {
	float rangeMin;
	float rangeMax;
};

// Index order matches harleyGearVoltages: N, 1st, 2nd, 3rd, 4th, 5th, 6th.
constexpr HarleyGearRange harleyGearRanges[] = {
	{harleyGearVoltages[0] - harleyNGearRange, harleyGearVoltages[0] + harleyNGearRange}, // N
	{harleyGearVoltages[1] - harleyGearRange,  harleyGearVoltages[0] - harleyNGearRange}, // 1st
	{harleyGearVoltages[0] + harleyNGearRange, harleyGearVoltages[2] + harleyGearRange},  // 2nd
	{harleyGearVoltages[3] - harleyGearRange,  harleyGearVoltages[3] + harleyGearRange},  // 3rd
	{harleyGearVoltages[4] - harleyGearRange,  harleyGearVoltages[4] + harleyGearRange},  // 4th
	{harleyGearVoltages[5] - harleyGearRange,  harleyGearVoltages[5] + harleyGearRange},  // 5th
	{harleyGearVoltages[6] - harleyGearRange,  harleyGearVoltages[6] + harleyGearRange},  // 6th
};

uint8_t calculateHarleyGearIndex() {
	float sensorValue = Sensor::getRaw(SensorType::AuxLinear1);

	for (uint8_t i = 0; i < sizeof(harleyGearRanges) / sizeof(harleyGearRanges[0]); i++) {
		if (sensorValue >= harleyGearRanges[i].rangeMin && sensorValue <= harleyGearRanges[i].rangeMax) {
			return i;
		}
	}

	return HARLEY_GEAR_UNKNOWN;
}

/*bool hasSensorError(SensorType sensorType) {
	return Sensor::hasSensor(sensorType) && !Sensor::get(sensorType).Valid;
}*/

bool hasHarleyMilRequestingFault() {
	/*const bool hasTpsError = hasSensorError(SensorType::Tps1);
	const bool hasTps2Error = hasSensorError(SensorType::Tps2);
	const bool hasPedalError = hasSensorError(SensorType::AcceleratorPedal);
	const bool hasCltError = hasSensorError(SensorType::Clt);
	const bool hasIatError = hasSensorError(SensorType::Iat);
	const bool hasMapError = hasSensorError(SensorType::Map);
#if EFI_ENGINE_CONTROL && EFI_SHAFT_POSITION_INPUT
	const bool hasTriggerError = engine->triggerCentral.triggerState.someSortOfTriggerError()
		|| engine->triggerCentral.isTriggerDecoderError();
#else
	const bool hasTriggerError = false;
#endif

	return hasFirmwareError()
		|| hasConfigError()
		|| hasErrorCodes()
		|| hasTpsError
		|| hasTps2Error
		|| hasPedalError
		|| hasCltError
		|| hasMapError
		|| hasIatError
		|| hasTriggerError;*/

	return false;
}

uint8_t calculateHarleyGearCANValue() {
	switch (calculateHarleyGearIndex()) {
		case 0:
			return 0xA0; // N
		case 1:
			return 0x10; // 1
		case 2:
			return 0x20; // 2
		case 3:
			return 0x30; // 3
		case 4:
			return 0x40; // 4
		case 5:
			return 0x50; // 5
		case 6:
			return 0x60; // 6
		case HARLEY_GEAR_UNKNOWN:
		default:
			return 0xD0;
	}
}

CruiseGearLimits getCruiseGearLimitsForCurrentGear() {
	switch (calculateHarleyGearIndex()) {
		case 2: // 2nd
			return { true, 42.0f, 98.0f };
		case 3: // 3rd
			return { true, 42.0f, 132.0f };
		case 4: // 4th
			return { true, 42.0f, 148.0f };
		case 5: // 5th
			return { true, 50.0f, 148.0f };
		case 6: // 6th
			return { true, 60.0f, 148.0f };
		case 0: // N
		case 1: // 1st
		default:
			return { false, 0.0f, 0.0f };
	}
}

uint32_t getFourBytesMsb(const CANRxFrame& frame, size_t offset) {
	return (static_cast<uint32_t>(frame.data8[offset]) << 24) |
		(static_cast<uint32_t>(frame.data8[offset + 1]) << 16) |
		(static_cast<uint32_t>(frame.data8[offset + 2]) << 8) |
		static_cast<uint32_t>(frame.data8[offset + 3]);
}

void setFourBytesMsb(CanTxMessage& msg, uint32_t value, size_t offset) {
	msg[offset] = (value >> 24) & 0xFF;
	msg[offset + 1] = (value >> 16) & 0xFF;
	msg[offset + 2] = (value >> 8) & 0xFF;
	msg[offset + 3] = value & 0xFF;
}

float clampDesiredCcSpeedForCurrentGear(float requestedKph) {
	auto limits = getCruiseGearLimitsForCurrentGear();
	if (!limits.allowCruise) {
		return 0.0f;
	}

	return clampF(limits.minSpeedKph, requestedKph, limits.maxSpeedKph);
}

uint8_t getHarleyTractionControlStatus() {
	if (engine->engineState.tractionControlSparkSkip != 0) {
		return 0x40;
	}

	if (engine->ignitionState.tractionAdvanceDrop != 0) {
		return 0x10;
	}

	return 0x00;
}

float getEstimatedTorqueFromTable(float rpm, float tps) {
	const float estimatedTorque = interpolate3d(
		config->estimatedEngineTorqueTable,
		config->estimatedEngineTorqueTpsBins,
		tps,
		config->estimatedEngineTorqueRpmBins,
		rpm
	);

	return clampF(-400.0f, estimatedTorque, 400.0f);
}

uint16_t scaleTorqueForCan(float torque) {
	return static_cast<uint16_t>(((torque + 0.1f) * 5) + 5000);
}

bool isCurrentSpeedAllowedForCurrentGear() {
	auto speed = Sensor::get(SensorType::VehicleSpeed);
	if (!speed.Valid) {
		return false;
	}

	auto limits = getCruiseGearLimitsForCurrentGear();
	if (!limits.allowCruise) {
		return false;
	}

	return speed.Value >= limits.minSpeedKph && speed.Value <= limits.maxSpeedKph;
}

void engageCCAtCurrentSpeedForCurrentGear() {
	auto speed = Sensor::get(SensorType::VehicleSpeed);
	if (!speed.Valid) {
		return;
	}

	if (!isCurrentSpeedAllowedForCurrentGear()) {
		return;
	}

	setDesiredCCSpeed(clampDesiredCcSpeedForCurrentGear(speed.Value));
	setCCStatus(CruiseControlStatus::Enabled);
}

void resumeCCForCurrentGear() {
	auto limits = getCruiseGearLimitsForCurrentGear();
	if (!limits.allowCruise) {
		return;
	}

	float desiredSpeed = getDesiredCCSpeed();
	if (desiredSpeed <= 0) {
		return;
	}

	float clampedDesired = clampF(limits.minSpeedKph, desiredSpeed, limits.maxSpeedKph);
	setDesiredCCSpeed(clampedDesired);

	if (isCurrentSpeedAllowedForCurrentGear()) {
		resumeCC();
	}
}

void increaseDesiredCCSpeedForCurrentGear() {
	if (!getCruiseGearLimitsForCurrentGear().allowCruise) {
		setCCStatus(CruiseControlStatus::Standby);
		return;
	}

	setDesiredCCSpeed(clampDesiredCcSpeedForCurrentGear(getDesiredCCSpeed() + 1.0f));
}

void decreaseDesiredCCSpeedForCurrentGear() {
	if (!getCruiseGearLimitsForCurrentGear().allowCruise) {
		setCCStatus(CruiseControlStatus::Standby);
		return;
	}

	setDesiredCCSpeed(clampDesiredCcSpeedForCurrentGear(getDesiredCCSpeed() - 1.0f));
}
} // namespace

float boardCruiseSetpointRampRate() {
	return config->cruiseSetpointRampRate;
}

void boardPeriodicSlow() {
	learnRun.update();

	bool jssDown        = isJssDown();
	uint8_t currentGear = calculateHarleyGearIndex();
	bool isNeutral      = currentGear == 0;

	if (currentGear == HARLEY_GEAR_UNKNOWN) {
		harleyDetectedGearSensor.invalidate();
	} else if (currentGear == 0) {
		harleyDetectedGearSensor.setValidValue(0.5, getTimeNowNt());
	} else {
		harleyDetectedGearSensor.setValidValue(currentGear, getTimeNowNt());
	}
	bool isEngineActive = engine->rpmCalculator.isRunning() || engine->rpmCalculator.isCranking();
	
	float currRPM     = Sensor::getOrZero(SensorType::Rpm);
	float currSpeed   = Sensor::getOrZero(SensorType::VehicleSpeed);
	float currEngTemp = Sensor::getOrZero(SensorType::AuxTemp1);
	float currAmbTemp = Sensor::getOrZero(SensorType::AmbientTemperature);
	float currCltTemp = Sensor::getOrZero(SensorType::AuxTemp2);
	float currTGS     = Sensor::getOrZero(SensorType::AcceleratorPedal);
	float currCltTmp2 = Sensor::getOrZero(SensorType::Clt);
	float currRuntime = engine->fuelComputer.running.timeSinceCrankingInSecs;

	bool shouldRequestStop = jssDown && !isNeutral && isEngineActive;
	if (shouldRequestStop && !jssStopRequestActive) {
		doScheduleStopEngine(StopRequestedReason::Board1);
	}

	jssStopRequestActive = shouldRequestStop;

	// Purge Valve Solenoid routines
	bool prgselRunning = config->prgselInstalled && config->prgselActive &&
						 (prgselForce || ((currRPM     >= config->prgselRPM) &&
		 				                  (currSpeed   >= config->prgselSpeed) &&
		 				                  (currTGS     >= config->prgselLowerTGS) &&
		 				                  (currTGS     <= config->prgselUpperTGS) &&
		 				                  (currCltTmp2 >= config->prgselCltTemp) &&
		 				                  (currRuntime >= config->prgselActAfterTime)));
	if (prgselRunning) {
		prgselPwm.setFrequency(config->prgselPWMFreq);
	} else {
		prgselPwm.setFrequency(NAN); // setFrequency(NAN) deactivates the PWM schedule
	}
	
	// Cooling Fan Controller
	//TODO Idle Adder is not implemented yet
	bool cfcRunning = cfcPin.getLogicValue();

	// Manual CFC Force mode routine as in OEM EMC
	bool cfcUserForceInhibit = !cfcUserForceInhibitTimer.hasElapsedSec(5.0f);
	bool cfcUserForceTGSHeld = (currTGS > 95.0f) && !isEngineActive && !cfcUserForceInhibit;

	if (!cfcUserForceTGSHeld) {
		cfcTgsHoldArmed    = false;
		cfcTgsPressHandled = false;
	} else if (!cfcTgsHoldArmed) {
		cfcTgsHoldArmed = true;
		cfcUserForceTimer.reset();
	} else if (!cfcTgsPressHandled && cfcUserForceTimer.hasElapsedSec(3.0f)) {
		bool cfcRunningFromTempCond = cfcRunning && !cfcUserForceOn && !cfcForce;
		if (cfcUserForceOn || !cfcRunningFromTempCond) {
			cfcUserForceOn = !cfcUserForceOn;
			cpcUserForceOn = cfcUserForceOn;
		}
		cfcTgsPressHandled = true;
	}

	if (isEngineActive) {
		cfcUserForceOn = false;
		cpcUserForceOn = false;
	}

	// Speed hysteresis cases
	if(currSpeed >= config->cfcHighSpeedThreshold) {
		cfcHighSpeedMode = true;
	} else if(currSpeed < config->cfcLowSpeedThreshold) {
		cfcHighSpeedMode = false;
	}

	// Normal speed/temperature hysteresis applies while the engine runs, or with ignition on when the
	// fan may run with the engine stopped. Otherwise only the run-on window, which starts when normal
	// operation ends, decides. ON and OFF conditions both use it, so they can't contradict each other.
	bool cfcIgnitionOff        = harleyIgnitionOffRequested && !harleyIgnitionOnRequested;
	bool cfcNormalOperation    = isEngineActive || (!cfcIgnitionOff && !config->cfcDisableWhenEngineStopped);
	if (cfcNormalOperation) {
		cfcRunOnTimer.reset();
	}

	bool cfcShutdownWindowOpen = !cfcRunOnTimer.hasElapsedSec(config->cfcMaxRuntimeAfterEngShutdown)
	                             && currCltTemp > config->cfcEngShutdownOffTemp;
	bool cfcIsShutdownComplete = cfcRunning && !cfcNormalOperation && !cfcShutdownWindowOpen;
	bool cfcDisabledEngCond    = cfcNormalOperation || (!config->cfcDisableWhenEngineStopped && cfcShutdownWindowOpen);
	bool cfcOnTempCond         = ((currCltTemp >  config->cfcLowSpeedOnTemp   && !cfcHighSpeedMode) ||
	     				          (currCltTemp >  config->cfcHighSpeedOnTemp  && cfcHighSpeedMode)) && !cfcRunning;
	bool cfcOffTempCond        = ((currCltTemp <= config->cfcLowSpeedOffTemp  && !cfcHighSpeedMode) || 
						          (currCltTemp <= config->cfcHighSpeedOffTemp && cfcHighSpeedMode)) && cfcRunning;

	if ((cfcOnTempCond && cfcDisabledEngCond) || cfcForce || cfcUserForceOn) {
		cfcPin.setValue(true);
	} else if ((cfcOffTempCond || cfcIsShutdownComplete) && !cfcForce && !cfcUserForceOn) {
		cfcPin.setValue(false);
	}

	// Chassis Cooling Fan Controller
	//TODO Idle Adder is not implemented yet
	// Bikes without Amb. Temp. run... (!)
	//		i) for currSpeed <= 64 km/h && currCltTemp >= 95° C
	//      ii) not for currSpeed > 72 km/h || currCltTemp < 82°C
	bool ccfcRunning = ccfcPin.getLogicValue();

	// Ambient temparature hysteresis cases
	if(currAmbTemp >= config->ccfcHighAmbTempThreshold) {
		ccfcHighAmbMode = true;
	} else if(currAmbTemp <  config->ccfcLowAmbTempThreshold) {
		ccfcHighAmbMode = false;
	}

	bool ccfcOnSpeedCond  = (currSpeed < config->ccfcEnableBelowSpeed) && !ccfcRunning;
	bool ccfcOffSpeedCond = (currSpeed >= config->ccfcDisableAboveSpeed) && ccfcRunning;
	bool ccfcOnTempCond   = ((currEngTemp >  config->ccfcLowAmbEnableAboveEngTemp   && !ccfcHighAmbMode) ||
	     				     (currEngTemp >  config->ccfcHighAmbEnableAboveEngTemp  && ccfcHighAmbMode)) && !ccfcRunning;
	bool ccfcOffTempCond  = ((currEngTemp <= config->ccfcLowAmbDisableBelowEngTemp  && !ccfcHighAmbMode) || 
						     (currEngTemp <= config->ccfcHighAmbDisableBelowEngTemp && ccfcHighAmbMode)) && ccfcRunning;

	if(ccfcMode == ccfcModes_e::Off) {						
		if(ccfcForce && ccfcActivated) {
			ccfcPin.setValue(true);	
		} else {
			ccfcPin.setValue(false);
		}
	} else {
		if(ccfcMode == ccfcModes_e::On) {
			if((ccfcOnSpeedCond && isEngineActive) || ccfcForce) {
				ccfcPin.setValue(true);
			} else if((ccfcOffSpeedCond || (!isEngineActive && ccfcRunning)) && !ccfcForce) {
				ccfcPin.setValue(false);
			}
		} else if(ccfcMode == ccfcModes_e::Auto) {
			if((ccfcOnSpeedCond && ccfcOnTempCond && isEngineActive) || ccfcForce) {
				ccfcPin.setValue(true);
			} else if(((ccfcOffSpeedCond || ccfcOffTempCond) || (!isEngineActive && ccfcRunning)) && !ccfcForce) {
				ccfcPin.setValue(false);
			}
		}
	}	

	// Coolant Pump Control
	bool cpcRunning         = cpcPin.getLogicValue();
	bool cpcOnTempCond      = (currCltTemp >  config->cpcOnTemp)  && isEngineActive && !cpcRunning;
	bool cpcOffTempCond     = (currCltTemp <= config->cpcOffTemp) && cpcRunning;
	bool cpcDisabledEngCond = isEngineActive || !config->cpcDisableWhenEngineStopped;
	bool cpcCurrentCfc      = cfcPin.getLogicValue();

	if (((cpcCurrentCfc || cpcOnTempCond) && cpcDisabledEngCond) || cpcForce || cpcUserForceOn) {
		cpcPin.setValue(true);
	} else if (!cpcForce && !cpcUserForceOn && !cpcCurrentCfc && (!isEngineActive || cpcOffTempCond)) {
		cpcPin.setValue(false);
	}

	// ccfcState: 0=Disabled, 1=Off, 2=Auto, 3=On
	boardActuatorState.cfcActive     = cfcPin.getLogicValue();
	boardActuatorState.ccfcActive    = ccfcPin.getLogicValue();
	boardActuatorState.cpcActive     = cpcPin.getLogicValue();
	boardActuatorState.prgselRunning = prgselRunning;
	boardActuatorState.ccfcState     = ccfcActivated ? (3 - static_cast<uint8_t>(ccfcMode)) : 0;
	// For the app: errors that only a restart clears (warnings are not included)
	boardActuatorState.hasFirmwareError = hasFirmwareError();
	boardActuatorState.hasConfigError   = hasConfigError();

	// Put cruise control in standby for negative TGS when CC is enabled
	 if(currTGS < -5.0f && getCCStatus() == CruiseControlStatus::Enabled) {
		setCCStatus(CruiseControlStatus::Standby);
	}

	if(harleyIgnitionOffRequested && !harleyIgnitionOnRequested) {
		cfcForce    = false;
		ccfcForce   = false;
		prgselForce = false;
		cpcForce    = false;
	}

	// AtIdleBase processing
	atIdleBaseState.periodicSlowCallback();
}

void boardHandleCan(CanCycle cycle) {
	boardRidingModesPublishLive();

	uint32_t tripDistanceMeters = engine->module<TripOdometer>()->getDistanceMeters();

	if (cycle.isInterval(CI::_10ms)) {
		CanTxMessage msg(CanCategory::NBC, 0x142);
		const float rawRpm = Sensor::getOrZero(SensorType::Rpm);
		float dashboardRpm = 0;
		if (rawRpm <= 0) {
			// Engine stopped: drop to zero immediately and restart the filter from the next real value
			dashboardRpmFilter.reset();
		} else {
			// Sanitize is only applied on burn, so guard against an unset/invalid value loaded at boot
			const float alpha = config->canRpmFilterAlpha;
			dashboardRpmFilter.setSmoothingFactor((alpha > 0.0f && alpha <= 1.0f) ? alpha : 1.0f);
			dashboardRpm = dashboardRpmFilter.initOrAverage(rawRpm);
		}
		msg.setShortValueMsb(dashboardRpm, 0x0);
		msg.setShortValueMsb(Sensor::getOrZero(SensorType::VehicleSpeed) * 10.f, 0x2);
		msg[4] = calculateHarleyGearCANValue();
		msg[6] = frameCounter142;
		msg[7] = crc8(msg.getFrame()->data8, 7);
		frameCounter142 = (frameCounter142 + 1) % 64;
	}

	if (cycle.isInterval(CI::_20ms)) {
		CanTxMessage msg(CanCategory::NBC, 0x144);

		const float rpm = Sensor::getOrZero(SensorType::Rpm);
		const float currentTps = Sensor::getOrZero(SensorType::Tps1);
		float targetTps = 0.0f;
		if (auto controller = engine->etbControllers[0]) {
			targetTps = controller->getCurrentTarget();
		}

		const float targetTorque = getEstimatedTorqueFromTable(rpm, targetTps);
		const float estimatedTorque = getEstimatedTorqueFromTable(rpm, currentTps);

		msg.setShortValueMsb(scaleTorqueForCan(targetTorque), 0x0); // TARGET ESTIMATED TORQUE
		msg.setShortValueMsb(scaleTorqueForCan(estimatedTorque), 0x2); // ACTUAL ESTIMATED TORQUE
		msg[4] = Sensor::getOrZero(SensorType::AcceleratorPedal) / 0.5; // Note that for negative values this stays 0 implicitly
		msg[5] = getHarleyTractionControlStatus();
		msg[6] = frameCounter144;
		msg[7] = crc8(msg.getFrame()->data8, 7);
		frameCounter144 = (frameCounter144 + 1) % 64;
	}

	if (cycle.isInterval(CI::_50ms)) {
		if (getCCStatus() == CruiseControlStatus::Enabled && !isCurrentSpeedAllowedForCurrentGear()) {
			setCCStatus(CruiseControlStatus::Standby);
		}

		bool running = engine->rpmCalculator.isRunning();

		{
			CanTxMessage msg(CanCategory::NBC, 0x146);
			msg[0] = 0x00;
			if (getCCStatus() == CruiseControlStatus::Enabled) {
				msg[0] |= 0x20;
			} else {
				msg[0] |= 0x10;
			}
			
			if (!isJssDown()) {
				msg[0] |= 0x01;
			} else {
				msg[0] |= 0x02;
			}

			float desiredSpeed = getDesiredCCSpeed();
			if (desiredSpeed < 0) {
				desiredSpeed = 0;
			}
			uint16_t desiredSpeed10 = static_cast<uint16_t>(minF(desiredSpeed * 10.0f, 65535.0f));
			msg[1] = (desiredSpeed10 >> 8) & 0xFF;
			msg[2] = desiredSpeed10 & 0xFF;

			// msg[3]:  bit 7  6  5  4  3  2  1  0
			//              |  |  │  |  │  │  │  └── 0 (Always off?, observation)
			//              |  |  │  |  │  │  └───── 0 (Always off?, observation)
			//              |  |  │  |  │  └──────── 1 (Always on?,  observation)
			// 				|  |  |  |  └─────────── 0 (Always off?, observation)
			//              |  |  |  └────────────── 0 (Always off?, observation)
			//              |  |  └───────────────── 0 (Always off?, observation)
			//				|  └──────────────────── running
			//              └─────────────────────── 1 MIL aka Check Engine Light
			msg[3] = 0x04;

			if (running) {
				msg[3] |= 0x40;
			}

			/* MIL aka Check Engine Light
			| Vehicle state                                      | Expected MIL indication |
			| -------------------------------------------------- | ----------------------- |
			| Ignition off                                       | MIL off                 |
			| Ignition on, engine not running                    | MIL continuously on     |
			| Engine successfully running, no relevant fault     | MIL off                 |
			| Engine running with confirmed MIL-requesting fault | MIL continuously on     |
			| Severe misfire/catalyst-damage condition           | MIL may flash           |
			*/
			if (!running || hasHarleyMilRequestingFault()) {
				msg[3] |= 0x80;
			}

			msg[4] = 0x00;
			msg[5] = 0x00;
			msg[6] = frameCounter146_342;
			msg[7] = crc8(msg.getFrame()->data8, 7);
		}

		//{
			//CanTxMessage msg(CanCategory::NBC, 0x133);
			// msg[0]:  bit 7  6  5  4  3  2  1  0
			//              |  |  │  |  │  │  │  └── 0 (Always off?, observation)
			//              |  |  │  |  │  │  └───── 1 (Always on?,  observation)
			//              |  |  │  |  │  └──────── 1 (Always on?,  observation)
			// 				|  |  |  |  └─────────── 0 (Always off?, observation)
			//              |  |  |  └────────────── 0 (Always off?, observation)
			//              |  |  └───────────────── 0 (Always off?, observation)
			//				|  └──────────────────── 0 (Always off?, observation)
			//              └─────────────────────── 0 (Always off?, observation)
			// msg[0] = 0x60;

			// msg[1] = 0x00;
			// msg[2] = 0x00;

			// msg[3]:  bit 7  6  5  4  3  2  1  0
			//              |  |  │  |  │  │  │  └── 0 (Always off?, observation)
			//              |  |  │  |  │  │  └───── 0 (Always off?, observation)
			//              |  |  │  |  │  └──────── 0 (Always off?, observation)
			// 				|  |  |  |  └─────────── Foot brake switch (not analogue), lights?
			//              |  |  |  └────────────── 0 (Always off?, observation)
			//              |  |  └───────────────── 0 (Always off?, observation)
			//				|  └──────────────────── 1 (Always on?,  observation)
			//              └─────────────────────── 0 (Always off?, observation)
			// msg[3] = ...

			// msg[4]:  bit 7  6  5  4  3  2  1  0
			//              |  |  │  |  │  │  │  └── 0 (Always off?, observation)
			//              |  |  │  |  │  │  └───── 0 (Always off?, observation)
			//              |  |  │  |  │  └──────── 0 (Always off?, observation)
			// 				|  |  |  |  └─────────── 1 (Always on?,  observation)
			//              |  |  |  └────────────── 0 (Always off?, observation)
			//              |  |  └───────────────── 0 (Always off?, observation)
			//				|  └──────────────────── 0 (Always off?, observation)
			//              └─────────────────────── 0 (Always off?, observation)

			// msg[5] = 0x00; 
		//}

		{
			CanTxMessage msg(CanCategory::NBC, 0x342);

			// Remaining Range in Km = Tank volume [L] * (FuelLevel [0% - 100%] / 100) / Consumption [km / L]
			//                       = Tank volume [L] * (FuelLevel [0% - 100%] / 100) * (100 / Consumption [L / (100 km)])
			//                       = Tank volume [L] * (FuelLevel [0% - 100%]) / Consumption [L / (100 km)]
			uint16_t remainingRangeKM = static_cast<uint16_t>(minF(config->fuelLevelTankVolume * (Sensor::getOrZero(SensorType::FuelLevel) / config->fuelLevelAvgConsumption), 65535.0f));

			// msg[0]:  bit 7  6  5  4  3  2  1  0
			//              |  |  │  |  │  │  │  └── 0 (Always off?, observation)
			//              |  |  │  |  │  │  └───── JSS
			//              |  |  │  |  │  └──────── !(JSS && (Gear != N))
			// 				|  |  |  |  └─────────── JSS && (Gear != N)
			//              |  |  |  └────────────── CC Disabled
			//              |  |  └───────────────── CC Standby
			//				|  └──────────────────── !CC Enabled
			//              └─────────────────────── CC Enabled
			msg[0] = 0x04;

			switch (getCCStatus()) {
				case CruiseControlStatus::Enabled:
					msg[0] |= 0xA0; // 0b1010 0000
					break;
				case CruiseControlStatus::Standby:
					msg[0] |= 0x60; // 0b0110 0000
					break;
				case CruiseControlStatus::Disabled:
				default:
					msg[0] |= 0x50; // 0b0101 0000
					break;
			}

			if(isJssDown()) {
				if(calculateHarleyGearIndex() != 0) {
					msg[0] |= 0x0A;
					msg[0] &= ~0x04;
				} else {
					msg[0] |= 0x02;
				}
			}

			// msg[1]:  bit 7  6  5  4  3  2  1  0
			//              |  |  │  |  │  │  │  └── FuelLevel <= 1%
			//              |  |  │  |  │  │  └───── FuelLevel <= 10%
			//              |  |  │  |  │  └──────── !opsSwitchedState
			// 				|  |  |  |  └─────────── opsSwitchedState (0b11 and 0b00 not observed, 0b10 causes OP warn lamp)
			//              |  |  |  └────────────── Ignition Switch off
			//              |  |  └───────────────── running (successful start and running)
			//				|  └──────────────────── ?
			//              └─────────────────────── ?
			if (running) {
				msg[1] |= 0x20;
			}

			if(harleyIgnitionOffRequested && !harleyIgnitionOnRequested) {
				msg[1] |= 0x10;
			}

			if (!getOPSState()) {
				msg[1] |= 0x8;
			} else {
				msg[1] |= 0x4;
			}

			if (Sensor::getOrZero(SensorType::FuelLevel) <= 1.0f) {
				msg[1] |= 0x3;
			} else if (Sensor::getOrZero(SensorType::FuelLevel) <= 10.0f) {
				msg[1] |= 0x2;
			}

			msg[2] = 0x54; // ?

			// msg[3]: Upper byte, lower nibble of 16-bit uint, capped lower 4-bit
			// msg[4]: Lower byte of 16-bit uint
			msg[3] = 0x10;
			msg[3] |= ((remainingRangeKM >> 8) & 0x0F);
			msg[4] = remainingRangeKM & 0xFF;

			msg[5] = Sensor::getOrZero(SensorType::FuelLevel);
			msg[6] = frameCounter146_342;
			msg[7] = crc8(msg.getFrame()->data8, 7);
		}

		{
			CanTxMessage msg(CanCategory::NBC, 0x344);
			msg[0] = 0x00;
			msg[1] = Sensor::getOrZero(SensorType::Clt) + 40;
			msg[2] = Sensor::getOrZero(SensorType::AuxTemp2) + 40;
			msg[3] = 0xFF;
			msg[4] = 0xCC;
			msg[5] = 0x21;
			msg[6] = 0x00;
			msg[7] = 0x00;
		}

		frameCounter146_342 = (frameCounter146_342 + 1) % 64;
	}

	if (cycle.isInterval(CI::_200ms)) {
		CanTxMessage msg(CanCategory::NBC, 0x540);
		setFourBytesMsb(msg, tripDistanceMeters, 0);
		msg[4] = 0x00;
		msg[5] = 0x00;
		msg[6] = 0x00;
		msg[7] = 0x00;
	}

	if (cycle.isInterval(CI::_1000ms)) {
		{
			CanTxMessage msg(CanCategory::NBC, 0x34D);
			msg[0] = engineConfiguration->vinNumber[0];
			msg[1] = engineConfiguration->vinNumber[1];
			msg[2] = engineConfiguration->vinNumber[2];
			msg[3] = engineConfiguration->vinNumber[3];
			msg[4] = engineConfiguration->vinNumber[4];
			msg[5] = engineConfiguration->vinNumber[5];
		}

		{
			CanTxMessage msg(CanCategory::NBC, 0x34E);
			msg[0] = engineConfiguration->vinNumber[6];
			msg[1] = engineConfiguration->vinNumber[7];
			msg[2] = engineConfiguration->vinNumber[8];
			msg[3] = engineConfiguration->vinNumber[9];
			msg[4] = engineConfiguration->vinNumber[10];
			msg[5] = engineConfiguration->vinNumber[11];
		}

		{
			CanTxMessage msg(CanCategory::NBC, 0x34F);
			msg[0] = engineConfiguration->vinNumber[12];
			msg[1] = engineConfiguration->vinNumber[13];
			msg[2] = engineConfiguration->vinNumber[14];
			msg[3] = engineConfiguration->vinNumber[15];
			msg[4] = engineConfiguration->vinNumber[16];
			msg[5] = engineConfiguration->vinNumber[17];
		}

		{
			uint8_t modeB0 = 0;
			uint8_t modeB1 = 0;
			boardRidingModesComposeTx148(modeB0, modeB1);

			CanTxMessage msg(CanCategory::NBC, 0x148);
			msg[0] = modeB0;
			msg[1] = modeB1;
			msg[2] = 0x00;
			msg[3] = 0x00;
			msg[4] = 0x00;
			msg[5] = 0x00;
			msg[6] = frameCounter148;
			msg[7] = crc8(msg.getFrame()->data8, 7);
		}
		frameCounter148++;
		if (frameCounter148 > 0x7F) {
			frameCounter148 = 0x40;
		}

		{
			CanTxMessage msg(CanCategory::NBC, 0x346);
			setFourBytesMsb(msg, tripDistanceMeters, 0);
			msg[4] = 0x00;
			msg[5] = Sensor::getOrZero(SensorType::AmbientTemperature) * 2 + 80;
			msg[6] = 0x80;
			msg[7] = 0x00;
		}

		{
			CanTxMessage msg(CanCategory::NBC, 0x348);

			uint32_t consumedFuel = static_cast<uint64_t>(engine->module<TripOdometer>()->getConsumedGrams()) * 10000 / 740;
			// with consumedFuelGrams we got an indication of about 4.8l/100km that is unrealistically low
			// so we probably have to send milliliters here

			// 3-byte message
			msg[0] = (consumedFuel >> 16) & 0xFF;
			msg[1] = (consumedFuel >> 8) & 0xFF;
			msg[2] = consumedFuel & 0xFF;

			msg[3] = 0x0D;
			msg[4] = 0xAC;
			msg[5] = 0x00;
			msg[6] = 0x00;
			msg[7] = 0x00;
		}

		{
			CanTxMessage msg(CanCategory::NBC, 0x502, 0x1/* DLC */);
			if (harleyKeepAlive == 0x00 && getNeedToWriteConfiguration()) {
				msg[0] = 0x1;
			} else {
				msg[0] = harleyKeepAlive;
			}
		}
	}
}

void boardProcessCanRx(size_t busIndex, const CANRxFrame& frame, efitick_t nowNt) {
	handleUdsCanRx(busIndex, frame, nowNt);

	if (CAN_SID(frame) == 0x134) {
		boardRidingModesProcessRx134(frame);
		boardRidingModesPublishLive();
	}

	//if (CAN_SID(frame) == 0x128) {
	// 	msg[0] = 0x27; 
	// 	msg[1] = 0x10;
	// 	msg[2] = 0x00;  
	// 	msg[3] = 0x00; 
	// 	msg[4] = 0x90; 

 	// 	msg[5]:  bit 7  6  5  4  3  2  1  0
	//  	         |  |  │  |  │  │  │  └── Handbrake on
	//      	     |  |  │  |  │  │  └───── Handbrake off
	//         	     |  |  │  |  │  └──────── 0 (Always off?,  observation)
	// 		   		 |  |  |  |  └─────────── 0 (Always off?, observation)
	//             	 |  |  |  └────────────── 0 (Always off?, observation)
	//             	 |  |  └───────────────── 0 (Always off?, observation)
	//				 |  └──────────────────── 0 (Always off?,  observation)
	//               └─────────────────────── 0 (Always off?, observation)
	// 	msg[5] = 0x60;
	//}

	//if (CAN_SID(frame) == 0x133) {
	// 	msg[0]:  bit 7  6  5  4  3  2  1  0
	//  	         |  |  │  |  │  │  │  └── 0 (Always off?, observation)
	//      	     |  |  │  |  │  │  └───── 0 (Always off?,  observation)
	//         	     |  |  │  |  │  └──────── 0 (Always off?,  observation)
	// 		   		 |  |  |  |  └─────────── 0 (Always off?, observation)
	//             	 |  |  |  └────────────── 0 (Always off?, observation)
	//             	 |  |  └───────────────── 1 (Always on?, observation)
	//				 |  └──────────────────── 1 (Always on?, observation, 0 in shutdown)
	//               └─────────────────────── 0 (Always off?, observation)
	// 	msg[0] = 0x60; ?

	// 	msg[1] = 0x00;
	// 	msg[2] = 0x00;

	// 	msg[3]:  bit 7  6  5  4  3  2  1  0
	//               |  |  │  |  │  │  │  └── 0 (Always off?, observation)
	//               |  |  │  |  │  │  └───── 1 (Always on?, observation, 1 When Battery good?)
	//               |  |  │  |  │  └──────── 0 (Always off?, observation, 1 When Battery low?)
	// 				 |  |  |  |  └─────────── 0 (Always off?, observation)
	//               |  |  |  └────────────── Foot brake switch (not analogue), lights?
	//               |  |  └───────────────── 0 (Always off?, observation)
	//				 |  └──────────────────── 0 (Always off?, observation)
	//               └─────────────────────── 0 (Always off?, observation)
	// 	msg[3] = ...

	// 	msg[4]:  bit 7  6  5  4  3  2  1  0
	//               |  |  │  |  │  │  │  └── 0 (Always off?, observation)
	//               |  |  │  |  │  │  └───── 0 (Always off?, observation)
	//               |  |  │  |  │  └──────── 0 (Always off?, observation)
	// 				 |  |  |  |  └─────────── 0 (Always off?,  observation)
	//               |  |  |  └────────────── 1 (Always on?, observation, 1 when running?)
	//               |  |  └───────────────── 0 (Always off?, observation, 1 when finally shutting down?)
	//				 |  └──────────────────── 0 (Always off?, observation)
	//               └─────────────────────── 0 (Always off?, observation)

	// 	msg[5] = 0x00; 
	//}

	if (CAN_SID(frame) == 0x500) {
			bool cfcRunning = !cfcUserForceOn && cfcPin.getLogicValue();
			if(!cfcRunning || config->cfcDisableWhenEngineStopped) {
				if(frame.data8[0] == 0x00) {
					// Before the autotune shutdown, which stops the autotune the run may have started
					learnRun.requestAbort(LearnRunAbortReason::Shutdown);
					autotuneState.onShutdown();
					atIdleBaseState.onShutdown();
				}

				harleyKeepAlive = frame.data8[0];
			}
	}

	// RHCM
	if (CAN_SID(frame) == 0x15A) {
		//  msg[0] = 0x00; means "Right-Hand braked pressed slightly", or rather inbetween pressed and not pressed
		// 	msg[0]:  bit 7  6  5  4  3  2  1  0
		//               |  |  │  |  │  │  │  └── Right-Hand braked pressed
		//               |  |  │  |  │  │  └───── 0 (Always off?, observation)
		//               |  |  │  |  │  └──────── 0 (Always off?, observation)
		// 				 |  |  |  |  └─────────── 0 (Always off?, observation)	
		//               |  |  |  └────────────── Right-Hand brake not pressed
		//               |  |  └───────────────── 0 (Always off?, observation)
		//				 |  └──────────────────── 0 (Always off?, observation)
		//               └─────────────────────── 0 (Always off?, observation)

		// 	msg[1]:  bit 7  6  5  4  3  2  1  0
		//               |  |  │  |  │  │  │  └── !Ign On
		//               |  |  │  |  │  │  └───── 0 (Always off?, observation)
		//               |  |  │  |  │  └──────── 0 (Always off?, observation)
		// 				 |  |  |  |  └─────────── 0 (Always off?, observation)	
		//               |  |  |  └────────────── Warning lamp switch
		//               |  |  └───────────────── 0 (Always off?, observation)
		//				 |  └──────────────────── 0 (Always off?, observation)
		//               └─────────────────────── 0 (Always off?, observation)

		// 	msg[2]:  bit 7  6  5  4  3  2  1  0
		//               |  |  │  |  │  │  │  └── Ign On
		//               |  |  │  |  │  │  └───── 0 (Always off?, observation)
		//               |  |  │  |  │  └──────── 0 (Always off?, observation)
		// 				 |  |  |  |  └─────────── 0 (Always off?, observation)
		//               |  |  |  └────────────── Mode Switch
		//               |  |  └───────────────── 0 (Always off?, observation)
		//				 |  └──────────────────── 0 (Always off?, observation)
		//               └─────────────────────── 0 (Always off?, observation)	

		// 	msg[3]:  bit 7  6  5  4  3  2  1  0
		//               |  |  │  |  │  │  │  └── TC Switch
		//               |  |  │  |  │  │  └───── 0 (Always off?, observation)
		//               |  |  │  |  │  └──────── 0 (Always off?, observation)
		// 				 |  |  |  |  └─────────── 0 (Always off?, observation)
		//               |  |  |  └────────────── Engine starting switch
		//               |  |  └───────────────── 0 (Always off?, observation)
		//				 |  └──────────────────── 0 (Always off?, observation)
		//               └─────────────────────── 0 (Always off?, observation)	

		harleyIgnitionOffRequested = (frame.data8[1] & 0x01) == 1 && (frame.data8[2] & 0x01) == 0;
		harleyIgnitionOnRequested = (frame.data8[1] & 0x01) == 0 && (frame.data8[2] & 0x01) == 1;
		if (harleyIgnitionOffRequested && !harleyIgnitionOffRequestedPrev) {
			doScheduleStopEngine(StopRequestedReason::StartButton);
			setCCStatus(CruiseControlStatus::Disabled);
			setDesiredCCSpeed(0.0f);
		}
		if (harleyIgnitionOnRequested && !harleyIgnitionOnRequestedPrev) {
			doCancelStopEngine();
		}
		harleyIgnitionOffRequestedPrev = harleyIgnitionOffRequested;
		harleyIgnitionOnRequestedPrev = harleyIgnitionOnRequested;
		bool rightHandBrake = frame.data8[5] & 0x40;
		if (rightHandBrake) {
			learnRun.requestAbort(LearnRunAbortReason::HandBrake);
		}
		if (getCCStatus() == CruiseControlStatus::Enabled && rightHandBrake) {
			setCCStatus(CruiseControlStatus::Standby);
		}
	}

	// LHCM
	if (CAN_SID(frame) == 0x154) {
		// msg[0] = 0x00;

		// 	msg[1]:  bit 7  6  5  4  3  2  1  0
		//               |  |  │  |  │  │  │  └── SET/- Switch
		//               |  |  │  |  │  │  └───── 0 (Always off?, observation)
		//               |  |  │  |  │  └──────── 0 (Always off?, observation)
		// 				 |  |  |  |  └─────────── 0 (Always off?, observation)
		//               |  |  |  └────────────── RES/+ Switch
		//               |  |  └───────────────── 0 (Always off?, observation)
		//				 |  └──────────────────── 0 (Always off?, observation)
		//               └─────────────────────── 0 (Always off?, observation)		

		// 	msg[2]:  bit 7  6  5  4  3  2  1  0
		//               |  |  │  |  │  │  │  └── 0 (Always off?, observation)
		//               |  |  │  |  │  │  └───── 0 (Always off?, observation)
		//               |  |  │  |  │  └──────── 0 (Always off?, observation)
		// 				 |  |  |  |  └─────────── 0 (Always off?, observation)
		//               |  |  |  └────────────── Cruise Control Switch
		//               |  |  └───────────────── 0 (Always off?, observation)
		//				 |  └──────────────────── 0 (Always off?, observation)
		//               └─────────────────────── 0 (Always off?, observation)

		// 	msg[3]:  bit 7  6  5  4  3  2  1  0
		//               |  |  │  |  │  │  │  └── 0 (Always off?, observation)
		//               |  |  │  |  │  │  └───── 0 (Always off?, observation)
		//               |  |  │  |  │  └──────── 0 (Always off?, observation)
		// 				 |  |  |  |  └─────────── 0 (Always off?, observation)
		//               |  |  |  └────────────── Left turn switch
		//               |  |  └───────────────── 0 (Always off?, observation)
		//				 |  └──────────────────── 0 (Always off?, observation)
		//               └─────────────────────── 0 (Always off?, observation)

		bool cruiseEnablePressed = (frame.data8[2] & 0x10) != 0;
		bool cruiseDecPressed = (frame.data8[1] & 0x01) != 0;
		bool cruiseIncPressed = (frame.data8[1] & 0x10) != 0;
		const efitick_t cruiseHoldDelayNt = MS2NT(500);
		const efitick_t cruiseRepeatDelayNt = MS2NT(200);

		// Speed dependent standby when enabled
		if (getCCStatus() == CruiseControlStatus::Enabled) {
			if (Sensor::getOrZero(SensorType::VehicleSpeed) - 16.0f >= getDesiredCCSpeed()) {
				setCCStatus(CruiseControlStatus::Standby);
			}
		}

		// CC Switch handle
		// timeSinceCrankingInSecs is huge before the first crank, so also require a running engine
		if (cruiseEnablePressed && !cruiseEnablePressedPrev && engine->rpmCalculator.isRunning()
				&& (engine->fuelComputer.running.timeSinceCrankingInSecs > 5.0f)) {
			if (getCCStatus() == CruiseControlStatus::Disabled) {
				setCCStatus(CruiseControlStatus::Standby);
			} else {
				setDesiredCCSpeed(0.0f);
				setCCStatus(CruiseControlStatus::Disabled);
			}
		}

		// CC SET/- Switch handle
		if (cruiseDecPressed && !cruiseDecPressedPrev) {
			cruiseDecPressStartNt = nowNt;
			cruiseDecLastRepeatNt = nowNt;
			if (getDesiredCCSpeed() > 0 && getCCStatus() == CruiseControlStatus::Enabled) {
				if (Sensor::getOrZero(SensorType::VehicleSpeed) - getDesiredCCSpeed() >= 5.0f) {
					engageCCAtCurrentSpeedForCurrentGear();
				}

				decreaseDesiredCCSpeedForCurrentGear();
			} else if (getCCStatus() == CruiseControlStatus::Standby) {
				engageCCAtCurrentSpeedForCurrentGear();
			}
		}

		if (!cruiseDecPressed && cruiseDecPressedPrev) {
			cruiseDecPressStartNt = 0;
			cruiseDecLastRepeatNt = 0;
		}

		if (cruiseDecPressed && cruiseDecPressStartNt != 0) { // Delay of dec when pressed
			if ((nowNt - cruiseDecPressStartNt) >= cruiseHoldDelayNt &&
				(nowNt - cruiseDecLastRepeatNt) >= cruiseRepeatDelayNt) {
				if (getDesiredCCSpeed() > 0 && getCCStatus() == CruiseControlStatus::Enabled) {
					decreaseDesiredCCSpeedForCurrentGear();
				}
				cruiseDecLastRepeatNt = nowNt;
			}
		}

		// CC RES/+ Switch handle
		if (cruiseIncPressed && !cruiseIncPressedPrev) {
			cruiseIncPressStartNt = nowNt;
			cruiseIncLastRepeatNt = nowNt;
			if (getCCStatus() == CruiseControlStatus::Enabled) {
				increaseDesiredCCSpeedForCurrentGear();
			} else if (getCCStatus() == CruiseControlStatus::Standby) {
				if (!(Sensor::getOrZero(SensorType::VehicleSpeed) + 24.0f <= getDesiredCCSpeed())) {
					resumeCCForCurrentGear();
				}
			}
		}

		if (!cruiseIncPressed && cruiseIncPressedPrev) {
			cruiseIncPressStartNt = 0;
			cruiseIncLastRepeatNt = 0;
		}

		if (cruiseIncPressed && cruiseIncPressStartNt != 0) { // Delay of inc when pressed
			if ((nowNt - cruiseIncPressStartNt) >= cruiseHoldDelayNt &&
				(nowNt - cruiseIncLastRepeatNt) >= cruiseRepeatDelayNt) {
				if (getCCStatus() == CruiseControlStatus::Enabled) {
					increaseDesiredCCSpeedForCurrentGear();
				}
				cruiseIncLastRepeatNt = nowNt;
			}
		}

		// Current/Prev setting
		cruiseEnablePressedPrev = cruiseEnablePressed;
		cruiseDecPressedPrev = cruiseDecPressed;
		cruiseIncPressedPrev = cruiseIncPressed;
	}

	// LHCM, Gear Clutch related
	if (CAN_SID(frame) == 0x152) {
		//  msg[0] = 0x00; means "Clutch pressed slightly"
		// 	msg[0]:  bit 7  6  5  4  3  2  1  0
		//               |  |  │  |  │  │  │  └── 0 (Always off?, observation)
		//               |  |  │  |  │  │  └───── 0 (Always off?, observation)
		//               |  |  │  |  │  └──────── Clutch not pressed
		// 				 |  |  |  |  └─────────── 0 (Always off?, observation)	
		//               |  |  |  └────────────── 0 (Always off?, observation)	
		//               |  |  └───────────────── 0 (Always off?, observation)
		//				 |  └──────────────────── Clutch pressed strongly
		//               └─────────────────────── 0 (Always off?, observation)

		//  msg[1] = 0x00;
		//  msg[2] = 0x00;

		// 	msg[3]:  bit 7  6  5  4  3  2  1  0
		//               |  |  │  |  │  │  │  └── 0 (Always off?, observation)
		//               |  |  │  |  │  │  └───── 0 (Always off?, observation)
		//               |  |  │  |  │  └──────── 0 (Always off?, observation)
		// 				 |  |  |  |  └─────────── 0 (Always off?, observation)	
		//               |  |  |  └────────────── Clutch not pressed	
		//               |  |  └───────────────── Clutch pressed slightly
		//				 |  └──────────────────── Clutch pressed strongly
		//               └─────────────────────── 0 (Always off?, observation)

		//  msg[4] = 0x00;
		//  msg[5] = 0x00;

		
		uint8_t clutchState = frame.data8[3] & 0x30;
		bool clutchEngagedLight = clutchState == 0x20;
		bool clutchEngagedStrong = clutchState == 0x30;
		if (clutchEngagedLight || clutchEngagedStrong) {
			learnRun.requestAbort(LearnRunAbortReason::Clutch);
		}
		if (getCCStatus() == CruiseControlStatus::Enabled && (clutchEngagedLight || clutchEngagedStrong)) {
			setCCStatus(CruiseControlStatus::Standby);
		}
	}

	if (CAN_SID(frame) == 0x324) {
		// This value ranges from 0x0000 to 0x0DA4 (foot brake pressed to the maximum)
		uint16_t footBrakeValue = (static_cast<uint16_t>(frame.data8[2]) << 8) | frame.data8[3];

		bool footBrakeEngaged = footBrakeValue > config->ccFootBrakeDisengageThreshold;
		if (footBrakeEngaged) {
			learnRun.requestAbort(LearnRunAbortReason::FootBrake);
		}
		if (getCCStatus() == CruiseControlStatus::Enabled && footBrakeEngaged) {
			setCCStatus(CruiseControlStatus::Standby);
		}
	}

	if(CAN_SID(frame) == 0x3C4) {
		// frame.data8[4]:  bit 7  6  5  4  3  2  1  0
		//                      │  │     │           └── Unknown sub-state
		//                      │  │     └────────────── Front fog lights
		//                      └──┴──────────────────── mode: 0b00=inactive, 0b01=Off, 0b10=On, 0b11=Auto
		uint8_t ifcuVehicleFunctionSetup = frame.data8[4];
		uint8_t ifcuCcfcState            = ifcuVehicleFunctionSetup & 0xC0;

		if(ifcuCcfcState == 0x00) {  
			ccfcActivated = false;
			ccfcMode      = ccfcModes_e::Off;
		} else {
			ccfcActivated = true;
			if(ifcuCcfcState == 0x40) {
				ccfcMode = ccfcModes_e::Off;
			} else if(ifcuCcfcState == 0xC0) {
				ccfcMode = ccfcModes_e::Auto;
			} else if(ifcuCcfcState == 0x80) {
				ccfcMode = ccfcModes_e::On;
			}
		}
	}

	if (CAN_SID(frame) == 0x3C6) {
		uint32_t newOdometer = getFourBytesMsb(frame, 0);
		if (newOdometer != lastReceivedOdometer) {
			// Speedometer has a new odometer for us, set this as base value and count from that upwards
			lastReceivedOdometer = newOdometer;
			engine->module<TripOdometer>()->setDistanceMeters(newOdometer);
		}
	}

	// LHCM
	// if (CAN_SID(frame) == 0x354) {
		// 	msg[0]:  bit 7  6  5  4  3  2  1  0
		//               |  |  │  |  │  │  │  └── Menu display switch 
		//               |  |  │  |  │  │  └───── 0 (Always off?, observation)
		//               |  |  │  |  │  └──────── 0 (Always off?, observation)
		// 				 |  |  |  |  └─────────── 0 (Always off?, observation)	
		//               |  |  |  └────────────── 0 (Always off?, observation)	
		//               |  |  └───────────────── 0 (Always off?, observation)
		//				 |  └──────────────────── 0 (Always off?, observation)
		//               └─────────────────────── 0 (Always off?, observation)
	//}
}
