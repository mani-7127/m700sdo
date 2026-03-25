package motordriver

/**
M700MotorDriver — implementation of IMotorDriver for Control Techniques Unidrive M700
over EtherCAT (CiA 402 profile).

Phase 1 scope:
  - Jog (VL velocity mode) fully operational
  - I/O signals (clamp/declamp/ECS/FIN) stubbed out — enable in later phases
  - hasTargetReached uses CiA 402 status word bit 10 (PP mode) or always-true for VL

To activate this driver, motor_driver_factory.go must return &M700MotorDriver{}.
**/

import (
	ethercatDevice "EtherCAT/ethercatdevicedatatypes"
	helper "EtherCAT/helper"
	logger "EtherCAT/logger"
	"EtherCAT/motordriver/statusnotifier"
	"time"
)

// M700MotorDriver implements IMotorDriver for Unidrive M700 (CiA 402 / CoE).
type M700MotorDriver struct{}

// -----------------------------------------------------------------------------
// hasTargetReached
// In VL (jog) mode the M700 does not use a "target reached" bit — motion runs
// continuously until velocity is zeroed.  For PP (profile position) mode,
// status word bit 10 = "Target reached" when (statusWord & 0x0400) != 0.
//
// This implementation polls the status word and returns when bit 10 is set,
// matching the PP mode contract used by doRotate → hasTargetReached.
// For VL-only jog the caller (ManualJog/StopJog) never calls this function.
// -----------------------------------------------------------------------------
func (m M700MotorDriver) hasTargetReached(masterDevice MasterDevice, action int, immediate int, operation ethercatDevice.Operation) error {
	logger.Trace("M700 waiting for target reached (status word bit 10)")

	if len(operation.Steps) < 1 {
		logger.Error("M700 hasTargetReached: no steps in operation")
		return nil
	}

	// operation "jog" steps[0] = read 0x6041 status word
	readStep := operation.Steps[0]

	const maxWaitMs = 30000 // 30 second safety timeout
	start := time.Now()

	for {
		raw, err := SDOUpload2(masterDevice.Master, masterDevice.Position, readStep)
		if err != nil {
			logger.Error("M700 hasTargetReached SDOUpload error:", err)
			time.Sleep(50 * time.Millisecond)
			continue
		}

		statusWord := uint16(raw)
		toBinary := helper.IntToBinary(raw)
		logger.Trace("M700 status word:", toBinary, "hex:", statusWord)

		// CiA 402 "Operation enabled" state check: mask 0x006F == 0x0027
		opEnabled := (statusWord & 0x006F) == 0x0027

		// PP mode: bit 10 = target reached
		targetReached := (statusWord & 0x0400) != 0

		// Fault check: mask 0x004F == 0x0008 means Fault state
		isFault := (statusWord & 0x004F) == 0x0008
		if isFault {
			logger.Error("M700 drive entered FAULT state during motion, status word:", statusWord)
			statusnotifier.Alarm("M700 drive fault during motion")
			return nil
		}

		if opEnabled && targetReached {
			logger.Trace("M700 target reached confirmed")
			return nil
		}

		if time.Since(start).Milliseconds() > int64(maxWaitMs) {
			logger.Error("M700 hasTargetReached timed out after", maxWaitMs, "ms")
			statusnotifier.Alarm("M700 target not reached — timeout")
			return nil
		}

		time.Sleep(20 * time.Millisecond)
	}
}

// -----------------------------------------------------------------------------
// potNotEnabled
// M700 does not expose POT/NOT via the same input register as A6 Minas.
// Soft limits are checked in checkPotNotLimit via the position poller.
// This stub always returns false (not exceeded).
// -----------------------------------------------------------------------------
func (m M700MotorDriver) potNotEnabled(masterDevice MasterDevice) (bool, error) {
	logger.Trace("M700 potNotEnabled: stubbed, always returns false")
	return false, nil
}

// -----------------------------------------------------------------------------
// readDeclampSignal
// M700 Phase 1: no physical clamp/declamp hardware wired.
// Returns true immediately so motion is never blocked by clamp checks.
// When hardware brake is wired, read the appropriate digital input object here.
// -----------------------------------------------------------------------------
func (m M700MotorDriver) readDeclampSignal(masterDevice MasterDevice, declampTiming int) (bool, error) {
	logger.Trace("M700 readDeclampSignal: stubbed, returning declamped=true")
	return true, nil
}

// -----------------------------------------------------------------------------
// readClampSignal
// M700 Phase 1: no physical clamp hardware wired.
// Returns true immediately so StopJog never blocks waiting for brake.
// -----------------------------------------------------------------------------
func (m M700MotorDriver) readClampSignal(masterDevice MasterDevice, clampTiming int) (bool, error) {
	logger.Trace("M700 readClampSignal: stubbed, returning clamped=true")
	return true, nil
}

// -----------------------------------------------------------------------------
// receivedECS
// M700 Phase 1: ECS signal not wired to drive I/O.
// Returns 1 (ECS received) immediately so program execution is never blocked.
// When ECS hardware is wired, poll the appropriate digital input here.
// -----------------------------------------------------------------------------
func (m M700MotorDriver) receivedECS(masterDevice MasterDevice, operation ethercatDevice.Operation, stopECSChan chan bool) int {
	logger.Trace("M700 receivedECS: stubbed, returning 1 (received)")
	select {
	case <-stopECSChan:
		logger.Debug("M700 receivedECS: stop signal received")
		return 2
	default:
		return 1
	}
}

// -----------------------------------------------------------------------------
// receivedECSZero
// M700 Phase 1: ECS zero (low) check stubbed.
// Returns 1 immediately.
// -----------------------------------------------------------------------------
func (m M700MotorDriver) receivedECSZero(masterDevice MasterDevice, operation ethercatDevice.Operation, stopECSChan chan bool) int {
	logger.Trace("M700 receivedECSZero: stubbed, returning 1")
	select {
	case <-stopECSChan:
		logger.Debug("M700 receivedECSZero: stop signal received")
		return 2
	default:
		return 1
	}
}

// -----------------------------------------------------------------------------
// sendFinishSignal
// M700 Phase 1: no finish signal output wired.
// No-op — returns nil immediately.
// -----------------------------------------------------------------------------
func (m M700MotorDriver) sendFinishSignal(masterDevice MasterDevice, operation ethercatDevice.Operation) error {
	logger.Trace("M700 sendFinishSignal: stubbed, no-op")
	return nil
}

// -----------------------------------------------------------------------------
// pollIOStat
// M700 Phase 1: I/O polling disabled.
// The A6 Minas version read hardware inputs for ECS, hard-reset, clamp/declamp
// and POT/NOT signals.  On M700 these are not yet wired.
//
// A background goroutine still runs so the channel infrastructure does not
// break — it simply emits safe/neutral values.
// -----------------------------------------------------------------------------
var m700StopIOStatChan chan bool

func (m M700MotorDriver) pollIOStat(avilableDevices []MasterDevice) {
	logger.Debug("M700 pollIOStat: starting (Phase 1 — I/O stubbed)")
	m700StopIOStatChan = make(chan bool)
	for _, d := range avilableDevices {
		go m.m700IOStatusListener(d)
	}
}

func (m M700MotorDriver) stopPollIOStat() {
	m700StopIOStatChan <- true
}

func (m M700MotorDriver) m700IOStatusListener(masterDev MasterDevice) {
	logger.Debug("M700 IO status listener running (stubbed) for", masterDev.Name)

	// Emit safe neutral I/O state at a low rate so the UI does not alarm.
	// All signals off / not active.
	for {
		select {
		default:
			var ioStat statusnotifier.IOStatus
			ioStat.ECS = false
			ioStat.NOT = false
			ioStat.POT = false
			ioStat.HOME = false
			ioStat.CL = false
			ioStat.DCL = false
			ioStat.ALMIN = false
			ioStat.FIN = false
			ioStat.SOLOP = false
			statusnotifier.NotifyIOStatus(ioStat)

			// Poll at 100 ms — low rate since all values are stubbed
			time.Sleep(100 * time.Millisecond)

		case <-m700StopIOStatChan:
			logger.Debug("M700 IO status listener stopped for", masterDev.Name)
			return
		}
	}
}

// -----------------------------------------------------------------------------
// waitForOperationEnabled
// Helper used by drive_rotation.go after FastPowerOn to ensure the drive has
// actually reached "Operation Enabled" state before writing velocity.
// Polls 0x6041 status word: mask 0x006F must equal 0x0027.
// -----------------------------------------------------------------------------
func (m M700MotorDriver) waitForOperationEnabled(masterDevice MasterDevice, timeoutMs int) error {
	logger.Trace("M700 waiting for Operation Enabled state on", masterDevice.Name)

	// Build a minimal step to read 0x6041
	readStep := ethercatDevice.Step{}
	readStep.Address = 0x6041
	readStep.SubIndex = 0x00
	readStep.Value = "0xFFFF"
	readStep.DataType = "U16"
	readStep.Action = "read"

	start := time.Now()
	for {
		raw, err := SDOUpload2(masterDevice.Master, masterDevice.Position, readStep)
		if err == nil {
			sw := uint16(raw)
			if (sw & 0x006F) == 0x0027 {
				logger.Trace("M700 Operation Enabled confirmed, status word:", sw)
				return nil
			}
			logger.Trace("M700 waiting op-enabled, status word:", sw)
		}

		if time.Since(start).Milliseconds() > int64(timeoutMs) {
			logger.Error("M700 waitForOperationEnabled timed out after", timeoutMs, "ms")
			statusnotifier.Alarm("M700 drive did not reach Operation Enabled")
			// Return nil so motion can still attempt — caller will see behaviour
			return nil
		}

		time.Sleep(40 * time.Millisecond)
	}
}
