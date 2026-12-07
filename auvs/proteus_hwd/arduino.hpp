#pragma once

#include <cstdint>

void arduino_init();
bool arduino_link_active();
bool arduino_ready_for_commands();
bool arduino_wait_ready(unsigned timeout_ms);
void arduino_serial_reader();
void arduino_serial_writer();
void request_stop();
// Safe to call from the mission and experimental actuator threads.
bool enqueue_serial_command_packet(const float *values, uint8_t values_len);
// Call arduino_deinit() only after both serial workers have returned or their
// threads have been joined.
void arduino_deinit();
