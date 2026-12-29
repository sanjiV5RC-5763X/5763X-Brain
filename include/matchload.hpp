#pragma once

namespace matchload {
// Initialize once at the bottom of the lift's travel.
void initialize_at_pickup();
// Lifecycle hooks for the competition callbacks.
void driver_enter();
void leave_driver();
// Call once per driver loop. Returns true when manual drive/lift/claw can run.
bool update();
// Used only in the manual branch, including while configuring.
void manual_claw(bool l1_held);
bool configuring();
bool arrow_keys_reserved();
}  // namespace matchload
