package motordriver

// GetMotorDriver returns the active motor driver implementation.
// Switched from A6Minas to M700MotorDriver for Control Techniques Unidrive M700.
// To revert to A6 Minas: return &A6Minas{}
func GetMotorDriver() IMotorDriver {
	return &M700MotorDriver{}
}
