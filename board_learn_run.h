#pragma once

#include "pch.h"
#include "generated/live_data_generated/board_learn_run_state_generated.h"
#include "board_autotune.h"
#include <rusefi/timer.h>

// DP-113: automated VE autotune learning run, for an inertia dyno with eddy current brake.
// Started and aborted through TS commands. The brake only provides load, the ECM controls the
// RPM through the throttle. For each VE load column (TPS), lowest to highest enabled one:
//  1. Return: throttle to learnRunReturnTps until the brake pulls the RPM down to learnRunMinRpm.
//  2. Sweep: throttle to the column TPS, the engine pulls up against the brake. The sweep ends at
//     learnRunMaxRpm, or where the RPM stops rising (low throttle cannot reach the maximum).
// A column is swept again (up to learnRunMaxSweeps) while cells up to the RPM it reached still
// miss weight, then the next column follows.

// Values of learnRunState
enum class LearnRunState : uint8_t {
	Idle      = 0,
	Returning = 1, // Throttle closed until the RPM is back at the minimum, samples are not counted
	Sweeping  = 2, // Throttle at the column, RPM rising, samples are counted
	Finished  = 3,
	Aborted  = 4, // Also a refused start, see learnRunAbortReason
};

// Values of learnRunAbortReason, read by the front end through the TS output channels.
// Keep in sync with the list in board_panels.ini and getLearnRunAbortReasonName().
enum class LearnRunAbortReason : uint8_t {
	None               = 0,
	UserCommand        = 1,
	NotEnabled         = 2,  // learnRunEnabled is "No"
	VeAxisNotTps       = 3,  // VE load axis is not TPS (veOverrideMode)
	NoCells            = 4,  // TPS/RPM range of the run contains no VE cell
	EngineNotRunning   = 5,
	NoGear             = 6,  // Neutral or unknown gear
	GripOpened         = 7,  // Real grip above learnRunMaxPedal
	GripRolledBack     = 8,  // Real grip rolled back below closed, as for the cruise control
	HandBrake          = 9,  // Front brake lever (CAN), as for the cruise control
	FootBrake          = 10, // Rear brake pedal (CAN), as for the cruise control
	Clutch             = 11, // Clutch pulled (CAN), as for the cruise control
	RpmLimit           = 12,
	TempLimit          = 13,
	LeanLimit          = 14,
	SensorInvalid      = 15, // TPS, real grip (AcceleratorPedalPrimary), CLT or lambda invalid
	ThrottleTracking   = 16, // Measured TPS does not reach or follow the target
	AutotuneStopped    = 17,
	Shutdown           = 18,
	IdleAutotuneActive = 19, // Both control the virtual pedal
	ReturnTimeout      = 20, // RPM did not fall back to the minimum in time
	InvalidConfig      = 21, // Min RPM not below max RPM, or abort RPM not above max RPM
};

const char* getLearnRunAbortReasonName(LearnRunAbortReason reason);

// Values of the page 4 table learnRunCellStatus
enum class LearnRunCellStatus : uint8_t {
	NotInRun   = 0,
	NotReached = 1,
	Reached    = 2, // Valid samples, but not enough to count as learned
	Learned    = 3,
};

class LearnRun : public board_learn_run_state_s {
public:
	// TS commands (TS thread): only flag the request, update() acts on it
	void requestStart();
	void requestAbort(LearnRunAbortReason reason);

	// Slow callback: state machine and limit checks
	void update();

	// Autotune (fast callback): a sample passed the autotune conditions and was used for these cells
	void onValidSample(const bilinear_cell_selection_s& selection);

	// ETB target hook
	bool isThrottleOverrideActive() const { return m_throttleOverride; }
	float getThrottleTarget() const { return m_throttleTarget; }

	void fillCellStatus(uint8_t (&status)[VE_LOAD_COUNT][VE_RPM_COUNT]) const;

private:
	bool isActive() const;
	LearnRunAbortReason checkStartConditions() const;
	LearnRunAbortReason checkLimits(float rpm);
	void start();
	void finish(LearnRunState endState, LearnRunAbortReason reason);
	bool selectColumn(int fromLoadIdx);
	void setThrottle(float target);
	void beginReturn();
	void beginSweep();
	void sweep(float rpm);
	void endSweep(float peakRpm);
	bool isCellInRun(size_t loadIdx, size_t rpmIdx) const;
	bool isCellLearned(size_t loadIdx, size_t rpmIdx) const;
	void updateLiveData();
	void applyVirtualPedal(bool active);

	volatile bool m_startRequested = false;
	volatile LearnRunAbortReason m_abortRequest = LearnRunAbortReason::None;

	// Read by the ETB controller
	volatile bool  m_throttleOverride = false;
	volatile float m_throttleTarget   = 0.0f;

	// Written by the slow callback, read by onValidSample() in the fast callback
	volatile LearnRunState m_state = LearnRunState::Idle;
	volatile bool m_throttleArrived = false; // TPS reached the column target in this sweep

	int     m_loadIdx = -1;
	uint8_t m_sweepCount = 0;      // Completed sweeps of the current column
	float   m_sweepPeakRpm = 0.0f;
	bool    m_startedAutotune = false;
	bool    m_hasRun = false;

	Timer m_phaseTimer;      // Since the return or sweep began
	Timer m_stallTimer;      // Since the RPM last rose by LEARN_RUN_STALL_RPM_DELTA
	Timer m_leanTimer;       // Since the mixture was last not too lean
	Timer m_trackingTimer;   // Since the TPS last followed the target

	// Accumulated bilinear weight of valid samples per cell, ~1 per sample at the cell centre
	float m_cellWeight[VE_LOAD_COUNT][VE_RPM_COUNT];
};

extern LearnRun learnRun;
