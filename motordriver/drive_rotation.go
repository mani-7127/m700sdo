package motordriver

import (
	helper "EtherCAT/helper"
	logger "EtherCAT/logger"
	"EtherCAT/motordriver/statusnotifier"
	settings "EtherCAT/settings"
	"errors"
	"fmt"
	"strconv"
)

// reverseDir / nonReverseDir on M700:
// Direction is controlled by the sign of the VL target velocity (0x6042).
// Negative RPM = reverse, positive = forward.
// These functions are kept as no-ops so the rest of the codebase compiles
// and works unchanged — InitMaster calls them based on MotorDirection setting.

func reverseDir(masterDevice MasterDevice) error {
	logger.Trace("M700 reverseDir: direction handled via signed RPM in manualjog, no SDO needed for", masterDevice.Name)
	return nil
}

func nonReverseDir(masterDevice MasterDevice) error {
	logger.Trace("M700 nonReverseDir: direction handled via signed RPM in manualjog, no SDO needed for", masterDevice.Name)
	return nil
}

// ManualJog starts VL (velocity) mode jogging on the M700.
//
// M700 CiA 402 VL jog sequence:
//   1. manualjog operation steps: set mode 0x6060=2, enable 0x6040=0x000F
//   2. Poll status word until Operation Enabled (mask 0x006F == 0x0027)
//   3. Write signed RPM to 0x6042 (positive=CW, negative=CCW)
//
// direction param: 1 = forward (CW), -1 = reverse (CCW)
func ManualJog(masterDevice MasterDevice, direction int) error {
	driverStatus := getCurrentDriverStatus(masterDevice.Device.Name)
	if driverStatus.potNotExceeded {
		logger.Error("pot/not exceeded, exiting from jog command")
		return errors.New("pot/not exceeded, exiting from jog command")
	}

	logger.Trace("M700 manual jog, driver:", masterDevice.Name, "direction:", direction)
	envSettings := settings.GetDriverSettings(masterDevice.Name)
	notifyDriverStatus("set_backlash", fmt.Sprintf("%f", 0.00), masterDevice)

	// FastPowerOn writes 0x6040=0x000F — brings drive to Operation Enabled.
	FastPowerOn(masterDevice)

	// M700 Phase 1: clamp/declamp stubbed — hasDeclamped returns true immediately.
	_, declampErr := hasDeclamped(masterDevice, envSettings)
	if declampErr != nil {
		logger.Error(declampErr)
		statusnotifier.Alarm(declampErr.Error())
		return declampErr
	}

	// Wait for drive to confirm Operation Enabled state before writing velocity.
	// This prevents the velocity write being ignored if the state machine is still
	// transitioning (drive needs up to ~40 ms per CiA 402 state transition).
	m700Driver := &M700MotorDriver{}
	m700Driver.waitForOperationEnabled(masterDevice, 3000)

	notifyDriverStatus("motor_running", "true", masterDevice)

	operation, err := GetEtherCATOperation("manualjog", masterDevice.Device.AddressConfigName)
	if err != nil {
		return err
	}

	// Calculate signed RPM: direction * RPMConst * JogFeed
	// Negative direction (-1) produces negative RPM → M700 reverses automatically.
	settings := settings.GetDriverSettings(masterDevice.Name)
	rpm := direction * int(masterDevice.Device.RPMConst*settings.JogFeed)

	logger.Trace("M700 jog RPM:", rpm, "(signed, negative=reverse)")

	for _, step := range operation.Steps {
		if step.Value == "jog_rpm_placeholder" {
			step.Value = strconv.Itoa(rpm)
		}
		SDODownload(masterDevice.Master, masterDevice.Position, step)
	}
	return nil
}

// StopJog stops VL mode jog on M700.
//
// Sequence: zero velocity (0x6042=0) → shutdown (0x6040=0x0006)
// M700 Phase 1: hasClamped is stubbed (returns true immediately).
func StopJog(masterDevice MasterDevice) error {
	logger.Trace("M700 stop jog, driver:", masterDevice.Name)

	operation, err := GetEtherCATOperation("stopjog", masterDevice.Device.AddressConfigName)
	if err != nil {
		return err
	}
	for _, step := range operation.Steps {
		SDODownload(masterDevice.Master, masterDevice.Position, step)
	}

	notifyDriverStatus("motor_running", "false", masterDevice)

	// M700 Phase 1: hasClamped stubbed — returns false, nil (no physical brake).
	envSettings := settings.GetDriverSettings(masterDevice.Name)
	_, clampErr := hasClamped(masterDevice, envSettings)
	if clampErr != nil {
		logger.Error(clampErr)
		statusnotifier.Alarm(clampErr.Error())
		return clampErr
	}
	return nil
}

// hasTargetReached delegates to the M700 driver's status-word polling.
// Uses the "jog" operation which reads 0x6041 status word.
func hasTargetReached(masterDevice MasterDevice) error {
	operation, err := GetEtherCATOperation("jog", masterDevice.Device.AddressConfigName)
	if err != nil {
		return err
	}
	driver := GetMotorDriver()
	driver.hasTargetReached(masterDevice, 0, 0, operation)
	return nil
}

// freeRotate performs a position move without waiting for ECS or sending fin signal.
func freeRotate(masterDevice MasterDevice, valueinDegree float64) error {
	logger.Trace("M700 freeRotate to position, driver:", masterDevice.Name, "degree:", valueinDegree)
	err := doRotate(masterDevice, valueinDegree)
	if err != nil {
		return err
	}
	doneDriverAction()
	logger.Trace("M700 freeRotate completed, driver:", masterDevice.Name)
	return nil
}

// doRotate powers on, waits for declamp (stubbed), moves to position,
// waits for target reached, then waits for clamp (stubbed).
//
// For M700 in PP mode the sequence is:
//   1. FastPowerOn → 0x6040=0x000F (Operation Enabled)
//   2. Write target position + new-setpoint trigger via moveToPosition operation
//   3. Poll status word bit 10 for "target reached"
//   4. hasClamped (stubbed)
func doRotate(masterDevice MasterDevice, valueinDegree float64) error {
	FastPowerOn(masterDevice)

	// Wait for Operation Enabled before writing target
	m700Driver := &M700MotorDriver{}
	m700Driver.waitForOperationEnabled(masterDevice, 3000)

	envSettings := settings.GetDriverSettings(masterDevice.Name)
	_, declampErr := hasDeclamped(masterDevice, envSettings)
	if declampErr != nil {
		logger.Error(declampErr)
		statusnotifier.Alarm(declampErr.Error())
		return declampErr
	}

	notifyDriverStatus("motor_running", "true", masterDevice)
	operation, err := GetEtherCATOperation("moveToPosition", masterDevice.Device.AddressConfigName)
	if err != nil {
		return err
	}

	pulses := getPulsesFromDegree(masterDevice, helper.RoundFloatTo3(valueinDegree))
	for _, step := range operation.Steps {
		if step.Value == "move_to_pos_val" {
			step.Value = fmt.Sprintf("%d", pulses)
			logger.Trace("M700 move to position pulses:", step.Value)
		}
		sdoErr := SDODownload(masterDevice.Master, masterDevice.Position, step)
		if sdoErr != nil {
			logger.Error("M700 SDODownload failed for driver:", masterDevice.Name,
				"step:", step.Name, "error:", sdoErr)
			statusnotifier.Alarm(fmt.Sprintf("M700 SDO failed for %s, stopping program", masterDevice.Name))
			return fmt.Errorf("SDODownload failed: %v", sdoErr)
		}
	}

	hasTargetReached(masterDevice)

	notifyDriverStatus("motor_running", "false", masterDevice)
	_, clampErr := hasClamped(masterDevice, envSettings)
	if clampErr != nil {
		logger.Error(clampErr)
		statusnotifier.Alarm(clampErr.Error())
		return clampErr
	}
	return nil
}
