package motordriver

import "sync/atomic"

// pdo_atomics.go — all PDO atomic variables shared across the motordriver package.
// Declared here (no cgo) so all files can reference them without depending
// on ether_cat_gateway.go's cgo build.
//
// Written exclusively by the PDO cyclic goroutine in ether_cat_gateway.go.
// Read by drive_rotation.go, reset.go, poll_drive_position.go, etc.

// --- Feedback (TxPDO — written by cyclic, read by callers) ---
var pdoFbActual  atomic.Int32  // 0x6064 actual position (encoder counts)
var pdoFbStatus  atomic.Uint32 // 0x6041 status word
// pdoFbErrCode — 0x603F not in TxPDO (SM3 only 6 bytes).
// Error polling reads via SDO instead (poll_driver_alarm.go).
// Kept as stub so poll_driver_alarm.go compiles unchanged.
var pdoFbErrCode atomic.Uint32
var pdoFbMode    atomic.Int32  // stub — 0x6061 not in TxPDO

// --- Commands (RxPDO — written by callers, read by cyclic) ---
var pdoCmdMode     atomic.Int32  // 0x6060 mode of operation (2=VL, 1=PP)
var pdoCmdVelocity atomic.Int32  // 0x6042 VL target velocity (signed RPM, I16)

// --- CiA402 control ---
var pdoEnableRequested atomic.Bool // true = request Operation Enabled state
var pdoNewSetPoint     atomic.Bool // one-shot: assert bit4 (new setpoint) next cycle

// --- Fault reset state machine ---
var pdoResetState  atomic.Int32 // 0=idle 1-4=in progress
var pdoResetCycles atomic.Int32 // cycle counter for reset pulse timing
var pdoDomainValid atomic.Bool  // true once first valid WC=COMPLETE frame received

// --- EtherCAT AL state ---
var pdoAlState atomic.Uint32 // 1=INIT 2=PREOP 4=SAFEOP 8=OP

// --- Stop request ---
var pdoStopRequest atomic.Bool
var pdoStopUntil   atomic.Int64