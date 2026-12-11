#include "mcp_server.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"

namespace {

constexpr const char* kTag = "VEHICLE_MCP";

// Pemetaan pin relay 4 channel pada ESP32-S3 N16R8
constexpr gpio_num_t kPinEngine    = GPIO_NUM_17;  // CH1: Mesin
constexpr gpio_num_t kPinLeftTurn  = GPIO_NUM_18;  // CH2: Sein kiri
constexpr gpio_num_t kPinRightTurn = GPIO_NUM_21;  // CH3: Sein kanan
constexpr gpio_num_t kPinHeadlight = GPIO_NUM_47;  // CH4: Lampu utama

// Ubah ke false jika modul relay kamu bertipe Active HIGH (nyala saat level 1)
constexpr bool kRelayActiveLow = true;

// Interval kedip sein dalam mikrodetik (500 ms = 0.5 detik per setengah siklus -> ~1 Hz kedip)
constexpr uint64_t kBlinkPeriodUs = 500000ULL;

bool engine_on = false;
bool left_turn_on = false;
bool right_turn_on = false;
bool headlight_on = false;

bool left_blink_level = false;
bool right_blink_level = false;

esp_timer_handle_t left_blink_timer = nullptr;
esp_timer_handle_t right_blink_timer = nullptr;

inline void WritePinState(gpio_num_t pin, bool logical_on) {
  int level = kRelayActiveLow ? (logical_on ? 0 : 1) : (logical_on ? 1 : 0);
  gpio_set_level(pin, level);
}

void StopLeftBlinkTimer() {
  if (left_blink_timer != nullptr && esp_timer_is_active(left_blink_timer)) {
    esp_timer_stop(left_blink_timer);
  }
  left_blink_level = false;
  WritePinState(kPinLeftTurn, false);
}

void StopRightBlinkTimer() {
  if (right_blink_timer != nullptr && esp_timer_is_active(right_blink_timer)) {
    esp_timer_stop(right_blink_timer);
  }
  right_blink_level = false;
  WritePinState(kPinRightTurn, false);
}

void LeftBlinkCallback(void* arg) {
  if (!left_turn_on) {
    StopLeftBlinkTimer();
    return;
  }
  left_blink_level = !left_blink_level;
  WritePinState(kPinLeftTurn, left_blink_level);
}

void RightBlinkCallback(void* arg) {
  if (!right_turn_on) {
    StopRightBlinkTimer();
    return;
  }
  right_blink_level = !right_blink_level;
  WritePinState(kPinRightTurn, right_blink_level);
}

void SetEngineState(bool on) {
  engine_on = on;
  WritePinState(kPinEngine, engine_on);
  ESP_LOGI(kTag, "Mesin: %s", engine_on ? "ON" : "OFF");
}

void SetHeadlightState(bool on) {
  headlight_on = on;
  WritePinState(kPinHeadlight, headlight_on);
  ESP_LOGI(kTag, "Lampu utama: %s", headlight_on ? "ON" : "OFF");
}

void SetLeftTurnState(bool on) {
  left_turn_on = on;
  if (left_turn_on) {
    if (right_turn_on) {
      right_turn_on = false;
      StopRightBlinkTimer();
    }
    if (left_blink_timer != nullptr) {
      StopLeftBlinkTimer();
      left_blink_level = true;
      WritePinState(kPinLeftTurn, true);
      esp_timer_start_periodic(left_blink_timer, kBlinkPeriodUs);
    }
  } else {
    StopLeftBlinkTimer();
  }
  ESP_LOGI(kTag, "Sein kiri: %s", left_turn_on ? "ON (berkedip)" : "OFF");
}

void SetRightTurnState(bool on) {
  right_turn_on = on;
  if (right_turn_on) {
    if (left_turn_on) {
      left_turn_on = false;
      StopLeftBlinkTimer();
    }
    if (right_blink_timer != nullptr) {
      StopRightBlinkTimer();
      right_blink_level = true;
      WritePinState(kPinRightTurn, true);
      esp_timer_start_periodic(right_blink_timer, kBlinkPeriodUs);
    }
  } else {
    StopRightBlinkTimer();
  }
  ESP_LOGI(kTag, "Sein kanan: %s", right_turn_on ? "ON (berkedip)" : "OFF");
}

void InitRelayPinsAndTimers() {
  const gpio_num_t pins[] = {kPinEngine, kPinLeftTurn, kPinRightTurn, kPinHeadlight};
  for (gpio_num_t pin : pins) {
    gpio_reset_pin(pin);
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    WritePinState(pin, false);
  }

  esp_timer_create_args_t left_args = {};
  left_args.callback = &LeftBlinkCallback;
  left_args.name = "left_turn_blink";
  esp_timer_create(&left_args, &left_blink_timer);

  esp_timer_create_args_t right_args = {};
  right_args.callback = &RightBlinkCallback;
  right_args.name = "right_turn_blink";
  esp_timer_create(&right_args, &right_blink_timer);
}

}  // namespace

void RegisterVehicleMcpTools(McpServer& mcp_server) {
  InitRelayPinsAndTimers();

  mcp_server.AddTool(
      "self.vehicle.set_engine",
      "Turn the vehicle engine on or off.",
      PropertyList({
          Property("on", kPropertyTypeBoolean)
      }),
      [](const PropertyList& properties) -> ReturnValue {
        bool on = properties["on"].value<bool>();
        SetEngineState(on);
        return true;
      });

  mcp_server.AddTool(
      "self.vehicle.set_left_turn",
      "Turn the left turn signal (blinking) on or off.",
      PropertyList({
          Property("on", kPropertyTypeBoolean)
      }),
      [](const PropertyList& properties) -> ReturnValue {
        bool on = properties["on"].value<bool>();
        SetLeftTurnState(on);
        return true;
      });

  mcp_server.AddTool(
      "self.vehicle.set_right_turn",
      "Turn the right turn signal (blinking) on or off.",
      PropertyList({
          Property("on", kPropertyTypeBoolean)
      }),
      [](const PropertyList& properties) -> ReturnValue {
        bool on = properties["on"].value<bool>();
        SetRightTurnState(on);
        return true;
      });

  mcp_server.AddTool(
      "self.vehicle.set_headlight",
      "Turn the main headlight on or off.",
      PropertyList({
          Property("on", kPropertyTypeBoolean)
      }),
      [](const PropertyList& properties) -> ReturnValue {
        bool on = properties["on"].value<bool>();
        SetHeadlightState(on);
        return true;
      });
}
