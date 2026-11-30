#include <Arduino.h>
#include "ArmControl.h"

#include "esp_err.h"
#include "usb/usb_host.h"

namespace {

constexpr uint16_t XBOX_360_VID = 0x045E;
constexpr uint16_t XBOX_360_PID = 0x028E;
constexpr uint8_t XBOX_INTERFACE_CLASS = 0xFF;
constexpr uint8_t XBOX_INTERFACE_SUBCLASS = 0x5D;
constexpr uint8_t XBOX_INTERFACE_PROTOCOL = 0x01;
constexpr uint16_t SWITCH_PRO_VID = 0x057E;
constexpr uint16_t SWITCH_PRO_PID = 0x2009;
constexpr uint8_t HID_SET_REPORT = 0x09;
constexpr uint8_t HID_SET_IDLE = 0x0A;
constexpr uint8_t HID_OUTPUT_REPORT = 0x02;
constexpr uint8_t HID_REPORT_DESCRIPTOR_TYPE = 0x22;

enum class GamepadProtocol : uint8_t {
  None,
  Xbox360,
  SwitchPro,
};

usb_host_client_handle_t clientHandle = nullptr;
usb_device_handle_t deviceHandle = nullptr;
usb_transfer_t *inputTransfer = nullptr;
usb_transfer_t *controlTransfer = nullptr;
usb_transfer_t *outputTransfer = nullptr;

volatile uint8_t pendingDeviceAddress = 0;
volatile bool deviceGone = false;
bool interfaceClaimed = false;
bool transferInFlight = false;
bool transferNeedsRestart = false;
bool controlInFlight = false;
bool outputInFlight = false;
uint8_t claimedInterface = 0;
uint8_t inputEndpoint = 0;
uint8_t outputEndpoint = 0;
uint16_t outputMps = 0;
GamepadProtocol activeProtocol = GamepadProtocol::None;

enum class SwitchOutputTransport : uint8_t { Control, InterruptOut };
SwitchOutputTransport switchOutputTransport = SwitchOutputTransport::Control;
enum class SwitchSubcommandFormat : uint8_t { Native, Wrapped };
SwitchSubcommandFormat switchSubcommandFormat = SwitchSubcommandFormat::Native;
bool switchInitFailed = false;
bool outputWatchdogFired = false;
bool outputEndpointNeedsClear = false;
uint32_t outputSubmittedAt = 0;
uint32_t reportModeSentAt = 0;
uint16_t switchReportDescriptorLength = 0;
bool switchDescriptorRequested = false;
enum class ControlPurpose : uint8_t { InitCommand, ReportDescriptor, XboxMagic };
ControlPurpose controlPurpose = ControlPurpose::InitCommand;
bool xboxMagicRequested = false;
bool xboxLedRequested = false;
uint32_t inputPacketCount = 0;
uint32_t lastInputPacketAt = 0;
uint32_t lastStatusAt = 0;

uint8_t switchInitStep = 0;
uint8_t switchSubmittedStep = 0;
uint8_t switchInitRetries = 0;
uint8_t switchOutputSequence = 0;
uint32_t nextSwitchCommandAt = 0;

uint8_t lastReport[64] = {};
int lastReportLength = -1;

const char *transferTypeName(uint8_t attributes) {
  switch (attributes & USB_BM_ATTRIBUTES_XFERTYPE_MASK) {
    case USB_BM_ATTRIBUTES_XFER_CONTROL: return "Control";
    case USB_BM_ATTRIBUTES_XFER_ISOC:    return "Isochronous";
    case USB_BM_ATTRIBUTES_XFER_BULK:    return "Bulk";
    case USB_BM_ATTRIBUTES_XFER_INT:     return "Interrupt";
    default:                             return "Unknown";
  }
}

const char *transferStatusName(usb_transfer_status_t status) {
  switch (status) {
    case USB_TRANSFER_STATUS_COMPLETED: return "COMPLETED";
    case USB_TRANSFER_STATUS_ERROR:     return "ERROR";
    case USB_TRANSFER_STATUS_TIMED_OUT: return "TIMED_OUT";
    case USB_TRANSFER_STATUS_CANCELED:  return "CANCELED";
    case USB_TRANSFER_STATUS_STALL:     return "STALL";
    case USB_TRANSFER_STATUS_OVERFLOW:  return "OVERFLOW";
    case USB_TRANSFER_STATUS_SKIPPED:   return "SKIPPED";
    case USB_TRANSFER_STATUS_NO_DEVICE: return "NO_DEVICE";
    default:                            return "UNKNOWN";
  }
}

void printHex(const uint8_t *data, size_t length) {
  for (size_t i = 0; i < length; ++i) {
    if (data[i] < 0x10) Serial.print('0');
    Serial.print(data[i], HEX);
    if (i + 1 != length) Serial.print(' ');
  }
  Serial.println();
}

int16_t readInt16LE(const uint8_t *data) {
  return static_cast<int16_t>(static_cast<uint16_t>(data[0]) |
                              (static_cast<uint16_t>(data[1]) << 8));
}

void appendButton(char *output, size_t outputSize, const char *name) {
  const size_t used = strlen(output);
  if (used != 0 && used + 1 < outputSize) {
    strncat(output, ",", outputSize - used - 1);
  }
  const size_t nowUsed = strlen(output);
  if (nowUsed + 1 < outputSize) {
    strncat(output, name, outputSize - nowUsed - 1);
  }
}

void printXboxReport(const uint8_t *data, int length, bool log) {
  // Standard wired Xbox 360 input packet: byte 0 = type, byte 1 = 0x14.
  // The useful controls occupy bytes 2..13; some devices pad to 20 bytes.
  if (length < 14 || data[0] != 0x00 || data[1] != 0x14) {
    Serial.println("  Packet is not a standard 0x00/0x14 Xbox 360 report");
    return;
  }

  const uint16_t buttons = static_cast<uint16_t>(data[2]) |
                           (static_cast<uint16_t>(data[3]) << 8);
  armPublishGamepad(readInt16LE(&data[6])/32768.0f,
                    readInt16LE(&data[8])/32768.0f,
                    readInt16LE(&data[12])/32768.0f,
                    buttons & 1, buttons & 2,
                    buttons & (1U << 12), buttons & (1U << 10), buttons & (1U << 13));
  if (!log) return;
  char names[96] = {};
  // Xbox 360: byte 2 is D-pad/Start/Back/L3/R3; byte 3 is LB/RB/Guide/ABXY.
  if (buttons & (1U << 0))  appendButton(names, sizeof(names), "UP");
  if (buttons & (1U << 1))  appendButton(names, sizeof(names), "DOWN");
  if (buttons & (1U << 2))  appendButton(names, sizeof(names), "LEFT");
  if (buttons & (1U << 3))  appendButton(names, sizeof(names), "RIGHT");
  if (buttons & (1U << 4))  appendButton(names, sizeof(names), "START");
  if (buttons & (1U << 5))  appendButton(names, sizeof(names), "BACK");
  if (buttons & (1U << 6))  appendButton(names, sizeof(names), "L3");
  if (buttons & (1U << 7))  appendButton(names, sizeof(names), "R3");
  if (buttons & (1U << 8))  appendButton(names, sizeof(names), "LB");
  if (buttons & (1U << 9))  appendButton(names, sizeof(names), "RB");
  if (buttons & (1U << 10)) appendButton(names, sizeof(names), "XBOX");
  if (buttons & (1U << 11)) appendButton(names, sizeof(names), "SYNC");
  if (buttons & (1U << 12)) appendButton(names, sizeof(names), "A");
  if (buttons & (1U << 13)) appendButton(names, sizeof(names), "B");
  if (buttons & (1U << 14)) appendButton(names, sizeof(names), "X");
  if (buttons & (1U << 15)) appendButton(names, sizeof(names), "Y");

  Serial.printf("  Buttons: %s (0x%04X)\r\n",
                names[0] ? names : "none", buttons);
  Serial.printf("  LT=%3u RT=%3u | LX=%6d LY=%6d RX=%6d RY=%6d\r\n",
                data[4], data[5],
                readInt16LE(&data[6]), readInt16LE(&data[8]),
                readInt16LE(&data[10]), readInt16LE(&data[12]));
}

void printSwitchProReport(const uint8_t *data, int length, bool log) {
  if (length >= 12 && data[0] == 0x3F) {
    // Button semantics of this fallback format have not been confirmed.
    armGamepadDisconnected();
    if (!log) return;
    const uint16_t buttons = data[1] | (static_cast<uint16_t>(data[2]) << 8);
    Serial.printf("  Simple report: buttons=0x%04X hat=%u "
                  "LX=%u LY=%u RX=%u RY=%u\r\n",
                  buttons, data[3],
                  static_cast<unsigned>(data[4] | (data[5] << 8)),
                  static_cast<unsigned>(data[6] | (data[7] << 8)),
                  static_cast<unsigned>(data[8] | (data[9] << 8)),
                  static_cast<unsigned>(data[10] | (data[11] << 8)));
    return;
  }
  if (length < 12 || (data[0] != 0x30 && data[0] != 0x21)) {
    if (length > 0 && data[0] == 0x81) {
      Serial.println("  Switch Pro USB command reply");
    } else {
      Serial.println("  Switch Pro report is not a standard 0x30/0x21 report");
    }
    return;
  }

  const uint32_t buttons = static_cast<uint32_t>(data[3]) |
                           (static_cast<uint32_t>(data[4]) << 8) |
                           (static_cast<uint32_t>(data[5]) << 16);
  armPublishGamepad((int(data[6] | ((data[7] & 15) << 8))-2048)/2048.0f,
                    (int((data[7] >> 4) | (data[8] << 4))-2048)/2048.0f,
                    (int((data[10] >> 4) | (data[11] << 4))-2048)/2048.0f,
                    buttons & (1UL << 17), buttons & (1UL << 16),
                    buttons & (1UL << 3), buttons & (1UL << 12), buttons & (1UL << 2));
  if (!log) return;
  char names[128] = {};
  if (buttons & (1UL << 0))  appendButton(names, sizeof(names), "Y");
  if (buttons & (1UL << 1))  appendButton(names, sizeof(names), "X");
  if (buttons & (1UL << 2))  appendButton(names, sizeof(names), "B");
  if (buttons & (1UL << 3))  appendButton(names, sizeof(names), "A");
  if (buttons & (1UL << 6))  appendButton(names, sizeof(names), "R");
  if (buttons & (1UL << 7))  appendButton(names, sizeof(names), "ZR");
  if (buttons & (1UL << 8))  appendButton(names, sizeof(names), "MINUS");
  if (buttons & (1UL << 9))  appendButton(names, sizeof(names), "PLUS");
  if (buttons & (1UL << 10)) appendButton(names, sizeof(names), "R3");
  if (buttons & (1UL << 11)) appendButton(names, sizeof(names), "L3");
  if (buttons & (1UL << 12)) appendButton(names, sizeof(names), "HOME");
  if (buttons & (1UL << 13)) appendButton(names, sizeof(names), "CAPTURE");
  if (buttons & (1UL << 16)) appendButton(names, sizeof(names), "DOWN");
  if (buttons & (1UL << 17)) appendButton(names, sizeof(names), "UP");
  if (buttons & (1UL << 18)) appendButton(names, sizeof(names), "RIGHT");
  if (buttons & (1UL << 19)) appendButton(names, sizeof(names), "LEFT");
  if (buttons & (1UL << 22)) appendButton(names, sizeof(names), "L");
  if (buttons & (1UL << 23)) appendButton(names, sizeof(names), "ZL");

  const uint16_t leftX = data[6] | ((data[7] & 0x0F) << 8);
  const uint16_t leftY = (data[7] >> 4) | (data[8] << 4);
  const uint16_t rightX = data[9] | ((data[10] & 0x0F) << 8);
  const uint16_t rightY = (data[10] >> 4) | (data[11] << 4);
  const uint8_t batteryAndCharge = data[2] >> 4;

  Serial.printf("  Buttons: %s (0x%06lX)\r\n",
                names[0] ? names : "none",
                static_cast<unsigned long>(buttons));
  Serial.printf("  LX=%5d LY=%5d RX=%5d RY=%5d | battery=%u/4 charging=%s\r\n",
                static_cast<int>(leftX) - 2048, 2048 - static_cast<int>(leftY),
                static_cast<int>(rightX) - 2048, 2048 - static_cast<int>(rightY),
                batteryAndCharge >> 1,
                (batteryAndCharge & 0x01) ? "yes" : "no");
}

bool reportChanged(const uint8_t *data, int length) {
  // Byte 1 is a continuously changing timer in reports 0x30/0x21. IMU data also
  // changes continuously, so compare only battery/buttons/sticks (bytes 2..11).
  if (activeProtocol == GamepadProtocol::SwitchPro && length >= 12 &&
      (data[0] == 0x30 || data[0] == 0x21)) {
    uint8_t state[11] = {data[0]};
    memcpy(&state[1], &data[2], 10);
    const bool changed = lastReportLength != static_cast<int>(sizeof(state)) ||
                         memcmp(state, lastReport, sizeof(state)) != 0;
    if (changed) {
      memcpy(lastReport, state, sizeof(state));
      lastReportLength = sizeof(state);
    }
    return changed;
  }

  const int compareLength = min(length, static_cast<int>(sizeof(lastReport)));
  const bool changed = (length != lastReportLength) ||
                       (memcmp(data, lastReport, compareLength) != 0);
  if (changed) {
    memcpy(lastReport, data, compareLength);
    lastReportLength = length;
  }
  return changed;
}

const char *protocolName() {
  switch (activeProtocol) {
    case GamepadProtocol::Xbox360: return "Xbox 360";
    case GamepadProtocol::SwitchPro: return "Switch Pro";
    default: return "gamepad";
  }
}

const char *switchCommandName(uint8_t step) {
  switch (step) {
    case 0: return "HID SET_IDLE";
    case 1: return "USB handshake";
    case 2: return "disable USB timeout";
    case 3: return "full input report mode";
    default: return "complete";
  }
}

void controlTransferCallback(usb_transfer_t *transfer) {
  controlInFlight = false;
  if (controlPurpose == ControlPurpose::XboxMagic) {
    Serial.printf("Xbox 360 vendor init reply: %s, received=%d bytes\r\n",
                  transferStatusName(transfer->status),
                  transfer->actual_num_bytes);
    if (transfer->status == USB_TRANSFER_STATUS_COMPLETED &&
        transfer->actual_num_bytes > USB_SETUP_PACKET_SIZE) {
      Serial.print("Xbox 360 vendor init data: ");
      printHex(transfer->data_buffer + USB_SETUP_PACKET_SIZE,
               transfer->actual_num_bytes - USB_SETUP_PACKET_SIZE);
    }
    if (transfer->status != USB_TRANSFER_STATUS_COMPLETED) {
      Serial.println("Vendor init unsupported; trying Xbox interrupt OUT LED command anyway");
    }
    return;
  }
  if (controlPurpose == ControlPurpose::ReportDescriptor) {
    Serial.printf("Switch Pro HID report descriptor: %s, received=%d bytes\r\n",
                  transferStatusName(transfer->status),
                  transfer->actual_num_bytes);
    if (transfer->status == USB_TRANSFER_STATUS_COMPLETED &&
        transfer->actual_num_bytes > USB_SETUP_PACKET_SIZE) {
      Serial.print("HID report descriptor hex: ");
      printHex(transfer->data_buffer + USB_SETUP_PACKET_SIZE,
               transfer->actual_num_bytes - USB_SETUP_PACKET_SIZE);
    }
    controlPurpose = ControlPurpose::InitCommand;
    return;
  }
  if (transfer->status == USB_TRANSFER_STATUS_COMPLETED) {
    Serial.printf("Switch Pro init: %s OK\r\n",
                  switchCommandName(switchSubmittedStep));
    switchInitStep = switchSubmittedStep + 1;
    switchInitRetries = 0;
    if (switchSubmittedStep == 3) reportModeSentAt = millis();
  } else {
    Serial.printf("Switch Pro init: %s failed (%s)\r\n",
                  switchCommandName(switchSubmittedStep),
                  transferStatusName(transfer->status));
    if (switchSubmittedStep == 0 &&
        transfer->status == USB_TRANSFER_STATUS_STALL) {
      // HIDComposite tolerates SET_IDLE STALL, too.
      Serial.println("HID SET_IDLE is unsupported; continuing");
      switchInitStep = 1;
      switchInitRetries = 0;
    } else if (outputEndpoint != 0 &&
        transfer->status == USB_TRANSFER_STATUS_STALL) {
      // Many third-party 057E:2009 devices reject HID SET_REPORT on EP0,
      // while advertising a working interrupt OUT endpoint.
      switchOutputTransport = SwitchOutputTransport::InterruptOut;
      switchInitRetries = 0;
      Serial.printf("Trying interrupt OUT endpoint 0x%02X instead\r\n",
                    outputEndpoint);
    } else if (++switchInitRetries >= 3) {
      switchInitFailed = true;
      Serial.println("Switch Pro initialization stopped after 3 failures");
    }
  }
  nextSwitchCommandAt = millis() + 30;
}

bool submitXboxVendorInit() {
  if (controlTransfer == nullptr) return false;
  auto *setup = reinterpret_cast<usb_setup_packet_t *>(
      controlTransfer->data_buffer);
  // Linux xpad sends this vendor IN request after starting Xbox 360 input;
  // some third-party pads do not report controls until they receive it.
  setup->bmRequestType = USB_BM_REQUEST_TYPE_DIR_IN |
                         USB_BM_REQUEST_TYPE_TYPE_VENDOR |
                         USB_BM_REQUEST_TYPE_RECIP_INTERFACE;
  setup->bRequest = 0x01;
  setup->wValue = 0x0100;
  setup->wIndex = 0;
  setup->wLength = 20;
  controlTransfer->device_handle = deviceHandle;
  controlTransfer->bEndpointAddress = 0;
  controlTransfer->num_bytes = USB_SETUP_PACKET_SIZE + 20;
  controlTransfer->callback = controlTransferCallback;
  controlTransfer->context = nullptr;
  controlPurpose = ControlPurpose::XboxMagic;
  const esp_err_t err = usb_host_transfer_submit_control(clientHandle,
                                                          controlTransfer);
  if (err != ESP_OK) {
    Serial.printf("Cannot submit Xbox 360 vendor init: %s\r\n",
                  esp_err_to_name(err));
    return false;
  }
  controlInFlight = true;
  Serial.println("Xbox 360: requesting 20-byte vendor init (C1 01 0100 0000)...");
  return true;
}

void outputTransferCallback(usb_transfer_t *transfer) {
  outputInFlight = false;
  if (activeProtocol == GamepadProtocol::Xbox360) {
    Serial.printf("Xbox 360 player LED via interrupt OUT: %s\r\n",
                  transferStatusName(transfer->status));
    return;
  }
  if (outputWatchdogFired) {
    outputWatchdogFired = false;
    Serial.printf("Switch Pro OUT watchdog: transfer ended with %s\r\n",
                  transferStatusName(transfer->status));
    if (switchSubmittedStep == 3 &&
        switchSubcommandFormat == SwitchSubcommandFormat::Native) {
      switchSubcommandFormat = SwitchSubcommandFormat::Wrapped;
      switchInitRetries = 0;
      Serial.println("Retrying report mode with wrapped USB command format");
    } else {
      switchInitFailed = true;
      Serial.println("Switch Pro init stopped: OUT endpoint did not accept the command");
    }
    nextSwitchCommandAt = millis() + 100;
    return;
  }
  if (transfer->status == USB_TRANSFER_STATUS_COMPLETED) {
    Serial.printf("Switch Pro init: %s sent via OUT endpoint\r\n",
                  switchCommandName(switchSubmittedStep));
    switchInitStep = switchSubmittedStep + 1;
    switchInitRetries = 0;
    if (switchSubmittedStep == 3) reportModeSentAt = millis();
  } else {
    Serial.printf("Switch Pro init: %s OUT failed (%s)\r\n",
                  switchCommandName(switchSubmittedStep),
                  transferStatusName(transfer->status));
    if (switchSubmittedStep == 3 &&
        switchSubcommandFormat == SwitchSubcommandFormat::Native) {
      switchSubcommandFormat = SwitchSubcommandFormat::Wrapped;
      switchInitRetries = 0;
      Serial.println("Retrying report mode with wrapped USB command format");
    } else if (++switchInitRetries >= 3) {
      switchInitFailed = true;
      Serial.println("Switch Pro initialization stopped after 3 OUT failures");
    }
  }
  nextSwitchCommandAt = millis() + 30;
}

bool submitXboxPlayerLed() {
  if (outputTransfer == nullptr || outputEndpoint == 0 || outputMps < 3) {
    Serial.println("Xbox 360 interrupt OUT endpoint unavailable for LED command");
    return false;
  }
  // Linux xpad sends this 3-byte command on interrupt OUT, not EP0.
  outputTransfer->data_buffer[0] = 0x01;
  outputTransfer->data_buffer[1] = 0x03;
  outputTransfer->data_buffer[2] = 0x06;  // Player LED 1 on
  outputTransfer->device_handle = deviceHandle;
  outputTransfer->bEndpointAddress = outputEndpoint;
  outputTransfer->num_bytes = 3;
  outputTransfer->callback = outputTransferCallback;
  outputTransfer->context = nullptr;
  const esp_err_t err = usb_host_transfer_submit(outputTransfer);
  if (err != ESP_OK) {
    Serial.printf("Cannot submit Xbox 360 interrupt OUT LED command: %s\r\n",
                  esp_err_to_name(err));
    return false;
  }
  outputInFlight = true;
  outputSubmittedAt = millis();
  Serial.printf("Xbox 360: player LED command 01 03 06 via OUT 0x%02X\r\n",
                outputEndpoint);
  return true;
}

void fillSwitchNeutralRumble(uint8_t *command) {
  static const uint8_t neutralRumble[8] = {
      0x00, 0x01, 0x40, 0x40, 0x00, 0x01, 0x40, 0x40};
  command[0] = 0x01;
  command[1] = switchOutputSequence++ & 0x0F;
  memcpy(&command[2], neutralRumble, sizeof(neutralRumble));
}

bool submitSwitchSetIdle() {
  if (controlTransfer == nullptr) return false;
  auto *setup = reinterpret_cast<usb_setup_packet_t *>(
      controlTransfer->data_buffer);
  setup->bmRequestType = USB_BM_REQUEST_TYPE_DIR_OUT |
                         USB_BM_REQUEST_TYPE_TYPE_CLASS |
                         USB_BM_REQUEST_TYPE_RECIP_INTERFACE;
  setup->bRequest = HID_SET_IDLE;
  setup->wValue = 0;
  setup->wIndex = claimedInterface;
  setup->wLength = 0;
  controlTransfer->device_handle = deviceHandle;
  controlTransfer->bEndpointAddress = 0;
  controlTransfer->num_bytes = USB_SETUP_PACKET_SIZE;
  controlTransfer->callback = controlTransferCallback;
  controlTransfer->context = nullptr;
  controlPurpose = ControlPurpose::InitCommand;
  switchSubmittedStep = 0;
  const esp_err_t err = usb_host_transfer_submit_control(clientHandle,
                                                          controlTransfer);
  if (err != ESP_OK) {
    Serial.printf("Cannot submit HID SET_IDLE: %s\r\n", esp_err_to_name(err));
    return false;
  }
  controlInFlight = true;
  return true;
}

bool submitSwitchSetReport(const uint8_t *payload, size_t payloadLength) {
  if (controlTransfer == nullptr || payloadLength + USB_SETUP_PACKET_SIZE >
                                        controlTransfer->data_buffer_size) {
    return false;
  }

  auto *setup = reinterpret_cast<usb_setup_packet_t *>(
      controlTransfer->data_buffer);
  setup->bmRequestType = USB_BM_REQUEST_TYPE_DIR_OUT |
                         USB_BM_REQUEST_TYPE_TYPE_CLASS |
                         USB_BM_REQUEST_TYPE_RECIP_INTERFACE;
  setup->bRequest = HID_SET_REPORT;
  setup->wValue = (HID_OUTPUT_REPORT << 8) | payload[0];
  setup->wIndex = claimedInterface;
  setup->wLength = payloadLength;
  memcpy(controlTransfer->data_buffer + USB_SETUP_PACKET_SIZE,
         payload, payloadLength);

  controlTransfer->device_handle = deviceHandle;
  controlTransfer->bEndpointAddress = 0;
  controlTransfer->num_bytes = USB_SETUP_PACKET_SIZE + payloadLength;
  controlTransfer->callback = controlTransferCallback;
  controlTransfer->context = nullptr;
  controlPurpose = ControlPurpose::InitCommand;

  const esp_err_t err = usb_host_transfer_submit_control(clientHandle,
                                                          controlTransfer);
  if (err != ESP_OK) {
    Serial.printf("Cannot submit Switch Pro control report: %s\r\n",
                  esp_err_to_name(err));
    return false;
  }
  controlInFlight = true;
  return true;
}

void requestSwitchReportDescriptor() {
  switchDescriptorRequested = true;
  if (controlTransfer == nullptr || switchReportDescriptorLength == 0) {
    Serial.println("Switch Pro HID report descriptor length is unavailable");
    return;
  }
  const uint16_t length = min(switchReportDescriptorLength,
                              static_cast<uint16_t>(256));
  auto *setup = reinterpret_cast<usb_setup_packet_t *>(
      controlTransfer->data_buffer);
  setup->bmRequestType = USB_BM_REQUEST_TYPE_DIR_IN |
                         USB_BM_REQUEST_TYPE_TYPE_STANDARD |
                         USB_BM_REQUEST_TYPE_RECIP_INTERFACE;
  setup->bRequest = USB_B_REQUEST_GET_DESCRIPTOR;
  setup->wValue = HID_REPORT_DESCRIPTOR_TYPE << 8;
  setup->wIndex = claimedInterface;
  setup->wLength = length;
  controlTransfer->device_handle = deviceHandle;
  controlTransfer->bEndpointAddress = 0;
  controlTransfer->num_bytes = USB_SETUP_PACKET_SIZE + length;
  controlTransfer->callback = controlTransferCallback;
  controlTransfer->context = nullptr;
  controlPurpose = ControlPurpose::ReportDescriptor;
  const esp_err_t err = usb_host_transfer_submit_control(clientHandle,
                                                          controlTransfer);
  if (err == ESP_OK) {
    controlInFlight = true;
    Serial.printf("Reading %u-byte HID report descriptor for diagnosis...\r\n",
                  length);
  } else {
    controlPurpose = ControlPurpose::InitCommand;
    Serial.printf("Cannot read HID report descriptor: %s\r\n",
                  esp_err_to_name(err));
  }
}

bool submitSwitchInterruptOut(const uint8_t *payload, size_t payloadLength) {
  if (outputTransfer == nullptr || payloadLength > outputMps ||
      payloadLength > outputTransfer->data_buffer_size) {
    Serial.println("Switch Pro OUT packet is larger than endpoint MPS");
    return false;
  }
  memcpy(outputTransfer->data_buffer, payload, payloadLength);
  outputTransfer->device_handle = deviceHandle;
  outputTransfer->bEndpointAddress = outputEndpoint;
  outputTransfer->num_bytes = payloadLength;
  outputTransfer->callback = outputTransferCallback;
  outputTransfer->context = nullptr;
  const esp_err_t err = usb_host_transfer_submit(outputTransfer);
  if (err != ESP_OK) {
    Serial.printf("Cannot submit Switch Pro interrupt OUT: %s\r\n",
                  esp_err_to_name(err));
    return false;
  }
  outputInFlight = true;
  outputSubmittedAt = millis();
  return true;
}

bool submitNextSwitchCommand() {
  if (switchInitStep == 0) {
    Serial.println("Switch Pro init: sending HID SET_IDLE...");
    return submitSwitchSetIdle();
  }

  uint8_t payload[32] = {};
  size_t payloadLength = 0;

  if (switchInitStep == 1) {
    payload[0] = 0x80;
    payload[1] = 0x02;  // PROCON_USB_HANDSHAKE
    payloadLength = 2;
  } else if (switchInitStep == 2) {
    payload[0] = 0x80;
    payload[1] = 0x04;  // Disable the controller's USB timeout
    payloadLength = 2;
  } else {
    // SwitchProUSB wraps output report 0x01 in the 8-byte USB command header.
    payload[0] = 0x80;
    payload[1] = 0x92;
    payload[2] = 0x00;
    payload[3] = 0x31;
    uint8_t *command = &payload[8];
    fillSwitchNeutralRumble(command);

    if (switchInitStep == 3) {
      command[10] = 0x03;  // Set input report mode
      command[11] = 0x30;  // Standard full report
      payloadLength = 8 + 12;
    } else {
      return false;
    }
  }

  switchSubmittedStep = switchInitStep;
  Serial.printf("Switch Pro init: sending %s via %s...\r\n",
                switchCommandName(switchSubmittedStep),
                switchOutputTransport == SwitchOutputTransport::Control
                    ? "HID SET_REPORT" : "interrupt OUT");
  if (switchOutputTransport == SwitchOutputTransport::Control) {
    // USB Host Shield's control SET_REPORT transport uses the 80 92 header.
    return submitSwitchSetReport(payload, payloadLength);
  }
  // Interrupt OUT carries native HID reports: 80 xx USB commands and
  // 01 xx rumble/subcommand reports, as in Linux hid-nintendo.
  const bool nativeSubcommand = switchInitStep == 3 &&
      switchSubcommandFormat == SwitchSubcommandFormat::Native;
  const uint8_t *outPayload = nativeSubcommand ? payload + 8 : payload;
  const size_t outLength = nativeSubcommand
                               ? payloadLength - 8 : payloadLength;
  return submitSwitchInterruptOut(outPayload, outLength);
}

void inputTransferCallback(usb_transfer_t *transfer) {
  transferInFlight = false;

  if (transfer->status == USB_TRANSFER_STATUS_COMPLETED) {
    if (transfer->actual_num_bytes > 0) {
      ++inputPacketCount;
      lastInputPacketAt = millis();
    }
    if (transfer->actual_num_bytes > 0) {
      constexpr bool logInputReports = false;
      const bool changed = reportChanged(transfer->data_buffer, transfer->actual_num_bytes) && logInputReports;
      // Publish every valid report; comparison only suppresses serial logging.
      if (changed) {
      Serial.printf("\r\n%s IN (%d bytes): ", protocolName(),
                    transfer->actual_num_bytes);
      printHex(transfer->data_buffer, transfer->actual_num_bytes);
      }
      if (activeProtocol == GamepadProtocol::SwitchPro) {
        printSwitchProReport(transfer->data_buffer, transfer->actual_num_bytes, changed);
      } else {
        printXboxReport(transfer->data_buffer, transfer->actual_num_bytes, changed);
      }
    }

    if (!deviceGone && deviceHandle != nullptr) {
      const esp_err_t err = usb_host_transfer_submit(transfer);
      if (err == ESP_OK) {
        transferInFlight = true;
      } else {
        armGamepadDisconnected();
        Serial.printf("Cannot resubmit %s IN transfer: %s\r\n",
                      protocolName(), esp_err_to_name(err));
        transferNeedsRestart = true;
      }
    }
    return;
  }

  armGamepadDisconnected();
  Serial.printf("%s IN transfer stopped: %s\r\n", protocolName(),
                transferStatusName(transfer->status));
  if (!deviceGone && transfer->status != USB_TRANSFER_STATUS_NO_DEVICE &&
      transfer->status != USB_TRANSFER_STATUS_CANCELED) {
    transferNeedsRestart = true;
  }
}

void clientEventCallback(const usb_host_client_event_msg_t *event, void *) {
  if (event->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
    pendingDeviceAddress = event->new_dev.address;
  } else if (event->event == USB_HOST_CLIENT_EVENT_DEV_GONE &&
             event->dev_gone.dev_hdl == deviceHandle) {
    deviceGone = true;
    armGamepadDisconnected();
  }
}

void printAndFindGamepadInterface(const usb_config_desc_t *config,
                                  bool knownXbox,
                                  bool knownSwitchPro,
                                  GamepadProtocol &selectedProtocol,
                                  uint8_t &selectedInterface,
                                  uint8_t &selectedAlt,
                                  uint8_t &selectedEndpoint,
                                  uint16_t &selectedMps,
                                  uint8_t &selectedOutEndpoint,
                                  uint16_t &selectedOutMps) {
  Serial.printf("Configuration: value=%u interfaces=%u totalLength=%u "
                "attributes=0x%02X maxPower=%u mA\r\n",
                config->bConfigurationValue, config->bNumInterfaces,
                config->wTotalLength, config->bmAttributes,
                config->bMaxPower * 2U);
  Serial.print("Raw configuration descriptor: ");
  printHex(reinterpret_cast<const uint8_t *>(config), config->wTotalLength);

  const uint8_t *raw = reinterpret_cast<const uint8_t *>(config);
  uint16_t offset = 0;
  const usb_intf_desc_t *currentInterface = nullptr;
  bool selectedIsExactXboxInterface = false;

  while (offset + 2 <= config->wTotalLength) {
    const uint8_t descriptorLength = raw[offset];
    const uint8_t descriptorType = raw[offset + 1];
    if (descriptorLength < 2 || offset + descriptorLength > config->wTotalLength) {
      Serial.printf("Malformed descriptor at offset %u; stop parsing\r\n", offset);
      break;
    }

    if (descriptorType == USB_B_DESCRIPTOR_TYPE_INTERFACE &&
        descriptorLength >= USB_INTF_DESC_SIZE) {
      currentInterface = reinterpret_cast<const usb_intf_desc_t *>(&raw[offset]);
      Serial.printf("Interface %u alt=%u endpoints=%u class=%02X "
                    "subclass=%02X protocol=%02X\r\n",
                    currentInterface->bInterfaceNumber,
                    currentInterface->bAlternateSetting,
                    currentInterface->bNumEndpoints,
                    currentInterface->bInterfaceClass,
                    currentInterface->bInterfaceSubClass,
                    currentInterface->bInterfaceProtocol);
    } else if (descriptorType == 0x21 && descriptorLength >= 9 &&
               currentInterface != nullptr && knownSwitchPro &&
               currentInterface->bInterfaceClass == USB_CLASS_HID &&
               raw[offset + 6] == HID_REPORT_DESCRIPTOR_TYPE) {
      switchReportDescriptorLength = raw[offset + 7] |
          (static_cast<uint16_t>(raw[offset + 8]) << 8);
      Serial.printf("  HID report descriptor length=%u bytes\r\n",
                    switchReportDescriptorLength);
    } else if (descriptorType == USB_B_DESCRIPTOR_TYPE_ENDPOINT &&
               descriptorLength >= USB_EP_DESC_SIZE && currentInterface != nullptr) {
      const auto *endpoint = reinterpret_cast<const usb_ep_desc_t *>(&raw[offset]);
      const bool isIn = (endpoint->bEndpointAddress &
                         USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK) != 0;
      const bool isInterrupt =
          (endpoint->bmAttributes & USB_BM_ATTRIBUTES_XFERTYPE_MASK) ==
          USB_BM_ATTRIBUTES_XFER_INT;
      const uint16_t mps = USB_EP_DESC_GET_MPS(endpoint);
      Serial.printf("  Endpoint 0x%02X direction=%s type=%s "
                    "maxPacket=%u interval=%u\r\n",
                    endpoint->bEndpointAddress, isIn ? "IN" : "OUT",
                    transferTypeName(endpoint->bmAttributes), mps,
                    endpoint->bInterval);

      const bool exactXboxInterface =
          currentInterface->bInterfaceClass == XBOX_INTERFACE_CLASS &&
          currentInterface->bInterfaceSubClass == XBOX_INTERFACE_SUBCLASS &&
          currentInterface->bInterfaceProtocol == XBOX_INTERFACE_PROTOCOL;
      const bool plausibleKnownDeviceInterface =
          knownXbox &&
          currentInterface->bInterfaceClass == XBOX_INTERFACE_CLASS;
      const bool switchProHidInterface =
          knownSwitchPro &&
          currentInterface->bInterfaceClass == USB_CLASS_HID;

      // An exact FF/5D/01 match has priority over the VID/PID fallback.
      if (isIn && isInterrupt && exactXboxInterface &&
          !selectedIsExactXboxInterface) {
        selectedProtocol = GamepadProtocol::Xbox360;
        selectedInterface = currentInterface->bInterfaceNumber;
        selectedAlt = currentInterface->bAlternateSetting;
        selectedEndpoint = endpoint->bEndpointAddress;
        selectedMps = mps;
        selectedIsExactXboxInterface = true;
      } else if (selectedEndpoint == 0 && isIn && isInterrupt &&
                 plausibleKnownDeviceInterface) {
        selectedProtocol = GamepadProtocol::Xbox360;
        selectedInterface = currentInterface->bInterfaceNumber;
        selectedAlt = currentInterface->bAlternateSetting;
        selectedEndpoint = endpoint->bEndpointAddress;
        selectedMps = mps;
      } else if (selectedEndpoint == 0 && isIn && isInterrupt &&
                 switchProHidInterface) {
        selectedProtocol = GamepadProtocol::SwitchPro;
        selectedInterface = currentInterface->bInterfaceNumber;
        selectedAlt = currentInterface->bAlternateSetting;
        selectedEndpoint = endpoint->bEndpointAddress;
        selectedMps = mps;
      }

      if (!isIn && isInterrupt &&
          (switchProHidInterface || exactXboxInterface ||
           plausibleKnownDeviceInterface) &&
          selectedOutEndpoint == 0) {
        selectedOutEndpoint = endpoint->bEndpointAddress;
        selectedOutMps = mps;
      }
    }

    offset += descriptorLength;
  }
}

void closeCurrentDevice() {
  if (transferInFlight || controlInFlight || outputInFlight) return;

  if (inputTransfer != nullptr) {
    usb_host_transfer_free(inputTransfer);
    inputTransfer = nullptr;
  }
  if (controlTransfer != nullptr) {
    usb_host_transfer_free(controlTransfer);
    controlTransfer = nullptr;
  }
  if (outputTransfer != nullptr) {
    usb_host_transfer_free(outputTransfer);
    outputTransfer = nullptr;
  }
  if (interfaceClaimed && deviceHandle != nullptr) {
    const esp_err_t err = usb_host_interface_release(
        clientHandle, deviceHandle, claimedInterface);
    if (err != ESP_OK) {
      Serial.printf("Interface release: %s\r\n", esp_err_to_name(err));
    }
    interfaceClaimed = false;
  }
  if (deviceHandle != nullptr) {
    const esp_err_t err = usb_host_device_close(clientHandle, deviceHandle);
    if (err != ESP_OK) {
      Serial.printf("Device close: %s\r\n", esp_err_to_name(err));
    }
    deviceHandle = nullptr;
  }

  inputEndpoint = 0;
  outputEndpoint = 0;
  outputMps = 0;
  transferNeedsRestart = false;
  activeProtocol = GamepadProtocol::None;
  switchOutputTransport = SwitchOutputTransport::Control;
  switchSubcommandFormat = SwitchSubcommandFormat::Native;
  switchInitFailed = false;
  outputWatchdogFired = false;
  outputEndpointNeedsClear = false;
  outputSubmittedAt = 0;
  reportModeSentAt = 0;
  switchReportDescriptorLength = 0;
  switchDescriptorRequested = false;
  controlPurpose = ControlPurpose::InitCommand;
  xboxMagicRequested = false;
  xboxLedRequested = false;
  switchInitStep = 0;
  switchInitRetries = 0;
  switchOutputSequence = 0;
  inputPacketCount = 0;
  lastInputPacketAt = 0;
  lastStatusAt = 0;
  lastReportLength = -1;
  deviceGone = false;
  Serial.println("USB gamepad disconnected. Waiting for a device...");
}

void openNewDevice(uint8_t address) {
  if (deviceHandle != nullptr) {
    Serial.println("A USB device is already open; ignoring the new device");
    return;
  }

  Serial.printf("\r\nUSB device attached at address %u\r\n", address);
  esp_err_t err = usb_host_device_open(clientHandle, address, &deviceHandle);
  if (err != ESP_OK) {
    Serial.printf("usb_host_device_open failed: %s\r\n", esp_err_to_name(err));
    deviceHandle = nullptr;
    return;
  }

  usb_device_info_t deviceInfo = {};
  const usb_device_desc_t *deviceDescriptor = nullptr;
  const usb_config_desc_t *configDescriptor = nullptr;
  err = usb_host_device_info(deviceHandle, &deviceInfo);
  if (err != ESP_OK ||
      usb_host_get_device_descriptor(deviceHandle, &deviceDescriptor) != ESP_OK ||
      usb_host_get_active_config_descriptor(deviceHandle, &configDescriptor) != ESP_OK) {
    Serial.printf("Cannot read USB descriptors: %s\r\n", esp_err_to_name(err));
    usb_host_device_close(clientHandle, deviceHandle);
    deviceHandle = nullptr;
    return;
  }

  Serial.printf("Speed=%s address=%u EP0_MPS=%u configuration=%u\r\n",
                deviceInfo.speed == USB_SPEED_LOW ? "low" : "full",
                deviceInfo.dev_addr, deviceInfo.bMaxPacketSize0,
                deviceInfo.bConfigurationValue);
  Serial.printf("VID:PID=%04X:%04X bcdDevice=%04X\r\n",
                deviceDescriptor->idVendor, deviceDescriptor->idProduct,
                deviceDescriptor->bcdDevice);
  Serial.printf("Device class/subclass/protocol=%02X/%02X/%02X "
                "configurations=%u\r\n",
                deviceDescriptor->bDeviceClass,
                deviceDescriptor->bDeviceSubClass,
                deviceDescriptor->bDeviceProtocol,
                deviceDescriptor->bNumConfigurations);

  const bool knownXbox = deviceDescriptor->idVendor == XBOX_360_VID &&
                         deviceDescriptor->idProduct == XBOX_360_PID;
  const bool knownSwitchPro = deviceDescriptor->idVendor == SWITCH_PRO_VID &&
                              deviceDescriptor->idProduct == SWITCH_PRO_PID;
  uint8_t selectedAlt = 0;
  uint16_t selectedMps = 0;
  printAndFindGamepadInterface(configDescriptor, knownXbox, knownSwitchPro,
                               activeProtocol, claimedInterface, selectedAlt,
                               inputEndpoint, selectedMps, outputEndpoint,
                               outputMps);

  if (activeProtocol == GamepadProtocol::None || inputEndpoint == 0 ||
      selectedMps == 0) {
    Serial.println("No supported Xbox 360 or Switch Pro interrupt-IN endpoint found");
    usb_host_device_close(clientHandle, deviceHandle);
    deviceHandle = nullptr;
    return;
  }

  err = usb_host_interface_claim(clientHandle, deviceHandle, claimedInterface,
                                 selectedAlt);
  if (err != ESP_OK) {
    Serial.printf("Cannot claim gamepad interface %u: %s\r\n",
                  claimedInterface, esp_err_to_name(err));
    usb_host_device_close(clientHandle, deviceHandle);
    deviceHandle = nullptr;
    return;
  }
  interfaceClaimed = true;

  err = usb_host_transfer_alloc(USB_SETUP_PACKET_SIZE + 256, 0,
                                &controlTransfer);
  if (err != ESP_OK) {
    Serial.printf("Cannot allocate gamepad control transfer: %s\r\n",
                  esp_err_to_name(err));
    closeCurrentDevice();
    return;
  }

  if (outputEndpoint != 0 && outputMps != 0) {
    err = usb_host_transfer_alloc(outputMps, 0, &outputTransfer);
    if (err != ESP_OK) {
      Serial.printf("Cannot allocate gamepad OUT transfer: %s\r\n",
                    esp_err_to_name(err));
      closeCurrentDevice();
      return;
    }
  }

  if (activeProtocol == GamepadProtocol::SwitchPro) {
    switchInitStep = 0;
    switchInitRetries = 0;
    switchOutputSequence = 0;
    switchInitFailed = false;
    switchOutputTransport = SwitchOutputTransport::Control;
    switchSubcommandFormat = SwitchSubcommandFormat::Native;
    outputWatchdogFired = false;
    outputEndpointNeedsClear = false;
    outputSubmittedAt = 0;
    reportModeSentAt = 0;
    switchDescriptorRequested = false;
    controlPurpose = ControlPurpose::InitCommand;
    nextSwitchCommandAt = millis() + 30;
  }

  err = usb_host_transfer_alloc(selectedMps, 0, &inputTransfer);
  if (err != ESP_OK) {
    Serial.printf("Cannot allocate input transfer: %s\r\n", esp_err_to_name(err));
    closeCurrentDevice();
    return;
  }

  inputTransfer->device_handle = deviceHandle;
  inputTransfer->bEndpointAddress = inputEndpoint;
  inputTransfer->num_bytes = selectedMps;
  inputTransfer->callback = inputTransferCallback;
  inputTransfer->context = nullptr;

  err = usb_host_transfer_submit(inputTransfer);
  if (err != ESP_OK) {
    Serial.printf("Cannot start %s input transfer: %s\r\n",
                  protocolName(), esp_err_to_name(err));
    closeCurrentDevice();
    return;
  }
  transferInFlight = true;

  Serial.printf("%s input ready: interface=%u alt=%u endpoint=0x%02X MPS=%u\r\n",
                protocolName(), claimedInterface, selectedAlt, inputEndpoint,
                selectedMps);
  if (activeProtocol == GamepadProtocol::Xbox360) {
    Serial.println("Xbox 360/XInput mode detected (vendor-specific USB, not HID).");
  }
  Serial.println("Move a stick or press a button...");
}

void usbLibraryTask(void *) {
  while (true) {
    uint32_t eventFlags = 0;
    const esp_err_t err = usb_host_lib_handle_events(portMAX_DELAY, &eventFlags);
    if (err != ESP_OK) {
      Serial.printf("USB library event error: %s\r\n", esp_err_to_name(err));
    }
  }
}

void usbClientTask(void *) {
  usb_host_client_config_t clientConfig = {};
  clientConfig.is_synchronous = false;
  clientConfig.max_num_event_msg = 5;
  clientConfig.async.client_event_callback = clientEventCallback;
  clientConfig.async.callback_arg = nullptr;

  esp_err_t err = usb_host_client_register(&clientConfig, &clientHandle);
  if (err != ESP_OK) {
    Serial.printf("USB client registration failed: %s\r\n", esp_err_to_name(err));
    vTaskDelete(nullptr);
    return;
  }
  Serial.println("USB Host ready. Connect the Xbox/Switch Pro gamepad now.");

  // Also find a controller that was already connected during ESP32 startup.
  uint8_t existingAddresses[4] = {};
  int existingDeviceCount = 0;
  if (usb_host_device_addr_list_fill(4, existingAddresses,
                                     &existingDeviceCount) == ESP_OK &&
      existingDeviceCount > 0) {
    pendingDeviceAddress = existingAddresses[0];
  }

  while (true) {
    err = usb_host_client_handle_events(clientHandle, pdMS_TO_TICKS(20));
    if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
      Serial.printf("USB client event error: %s\r\n", esp_err_to_name(err));
    }

    if (deviceGone && !transferInFlight && !controlInFlight &&
        !outputInFlight) {
      closeCurrentDevice();
    }

    const uint8_t address = pendingDeviceAddress;
    if (address != 0) {
      pendingDeviceAddress = 0;
      openNewDevice(address);
    }

    if (transferNeedsRestart && !deviceGone && !transferInFlight &&
        inputTransfer != nullptr) {
      transferNeedsRestart = false;
      if (inputTransfer->status == USB_TRANSFER_STATUS_STALL ||
          inputTransfer->status == USB_TRANSFER_STATUS_ERROR ||
          inputTransfer->status == USB_TRANSFER_STATUS_OVERFLOW) {
        usb_host_endpoint_clear(deviceHandle, inputEndpoint);
      }
      err = usb_host_transfer_submit(inputTransfer);
      if (err == ESP_OK) {
        transferInFlight = true;
      } else {
        Serial.printf("%s input restart failed: %s\r\n",
                      protocolName(), esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(100));
        transferNeedsRestart = true;
      }
    }

    if (activeProtocol == GamepadProtocol::Xbox360 && !xboxMagicRequested &&
        !controlInFlight && !deviceGone) {
      xboxMagicRequested = true;
      submitXboxVendorInit();
    }

    if (activeProtocol == GamepadProtocol::Xbox360 && xboxMagicRequested &&
        !xboxLedRequested && !controlInFlight && !deviceGone) {
      xboxLedRequested = true;
      submitXboxPlayerLed();
    }

    if (activeProtocol == GamepadProtocol::Xbox360 && outputInFlight &&
        !outputWatchdogFired && !deviceGone &&
        millis() - outputSubmittedAt > 1000) {
      outputWatchdogFired = true;
      Serial.println("Xbox 360 OUT LED command timed out; canceling transfer");
      const esp_err_t haltErr =
          usb_host_endpoint_halt(deviceHandle, outputEndpoint);
      const esp_err_t flushErr = haltErr == ESP_OK
          ? usb_host_endpoint_flush(deviceHandle, outputEndpoint) : haltErr;
      if (haltErr == ESP_OK && flushErr == ESP_OK) {
        outputEndpointNeedsClear = true;
      } else {
        Serial.printf("Cannot cancel Xbox OUT transfer: halt=%s flush=%s\r\n",
                      esp_err_to_name(haltErr), esp_err_to_name(flushErr));
      }
    }

    if (activeProtocol == GamepadProtocol::SwitchPro && outputInFlight &&
        !outputWatchdogFired && !deviceGone &&
        millis() - outputSubmittedAt > 1000) {
      outputWatchdogFired = true;
      Serial.printf("Switch Pro OUT command %s timed out; canceling transfer\r\n",
                    switchCommandName(switchSubmittedStep));
      const esp_err_t haltErr =
          usb_host_endpoint_halt(deviceHandle, outputEndpoint);
      const esp_err_t flushErr = haltErr == ESP_OK
          ? usb_host_endpoint_flush(deviceHandle, outputEndpoint) : haltErr;
      if (haltErr == ESP_OK && flushErr == ESP_OK) {
        outputEndpointNeedsClear = true;
      } else {
        switchInitFailed = true;
        Serial.printf("Cannot cancel OUT transfer: halt=%s flush=%s\r\n",
                      esp_err_to_name(haltErr), esp_err_to_name(flushErr));
      }
    }

    if (activeProtocol == GamepadProtocol::SwitchPro &&
        switchInitStep < 4 && !switchInitFailed && !controlInFlight &&
        !outputInFlight && !deviceGone &&
        static_cast<int32_t>(millis() - nextSwitchCommandAt) >= 0) {
      if (switchOutputTransport == SwitchOutputTransport::InterruptOut &&
          outputTransfer != nullptr &&
          (outputEndpointNeedsClear ||
           outputTransfer->status == USB_TRANSFER_STATUS_STALL ||
           outputTransfer->status == USB_TRANSFER_STATUS_ERROR ||
           outputTransfer->status == USB_TRANSFER_STATUS_OVERFLOW)) {
        const esp_err_t clearErr =
            usb_host_endpoint_clear(deviceHandle, outputEndpoint);
        if (clearErr != ESP_OK) {
          Serial.printf("Cannot clear Switch Pro OUT endpoint: %s\r\n",
                        esp_err_to_name(clearErr));
          switchInitFailed = true;
          continue;
        }
        outputEndpointNeedsClear = false;
      }
      if (!submitNextSwitchCommand()) {
        if (++switchInitRetries >= 3) {
          switchInitFailed = true;
          Serial.println("Switch Pro initialization stopped: cannot submit OUT report");
        }
        nextSwitchCommandAt = millis() + 100;
      }
    } else if (activeProtocol == GamepadProtocol::SwitchPro &&
               switchInitStep == 4) {
      Serial.println("Switch Pro report mode command sent; waiting for input report");
      switchInitStep = 5;
    }

    if (activeProtocol == GamepadProtocol::SwitchPro &&
        switchInitStep == 5 && inputPacketCount == 0 &&
        reportModeSentAt != 0 && millis() - reportModeSentAt > 3000) {
      if (switchOutputTransport == SwitchOutputTransport::InterruptOut &&
          switchSubcommandFormat == SwitchSubcommandFormat::Native) {
        Serial.println("No IN reports after native 0x01 command; trying wrapped 0x80 0x92");
        switchSubcommandFormat = SwitchSubcommandFormat::Wrapped;
        switchInitStep = 3;
        nextSwitchCommandAt = millis() + 30;
      } else {
        Serial.println("No IN reports after report-mode commands; controller protocol may differ");
        switchInitFailed = true;
        switchInitStep = 6;
      }
    }

    if (activeProtocol == GamepadProtocol::SwitchPro && switchInitFailed &&
        !switchDescriptorRequested && !controlInFlight && !outputInFlight &&
        !deviceGone) {
      requestSwitchReportDescriptor();
    }

    if (activeProtocol != GamepadProtocol::None &&
        millis() - lastStatusAt >= 5000) {
      lastStatusAt = millis();
      Serial.printf("%s status: IN packets=%lu, ", protocolName(),
                    static_cast<unsigned long>(inputPacketCount));
      if (lastInputPacketAt == 0) {
        Serial.print("last packet=never");
      } else {
        Serial.printf("last packet %lu ms ago",
                      static_cast<unsigned long>(millis() - lastInputPacketAt));
      }
      if (activeProtocol == GamepadProtocol::SwitchPro) {
        Serial.printf(", init step=%u%s", switchInitStep,
                      switchInitFailed ? " (failed)" : "");
      }
      Serial.println();
    }
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(1000);
  armBegin();
  Serial.println("\r\nESP32-S3 SCS225 Robot Arm + Xbox / Switch Pro USB Host");
  Serial.printf("Flash detected: %u MB | PSRAM detected: %u MB\r\n",
                ESP.getFlashChipSize() / (1024U * 1024U),
                ESP.getPsramSize() / (1024U * 1024U));
  Serial.println("Native USB: D-=GPIO19, D+=GPIO20; gamepad also needs 5 V VBUS");

  usb_host_config_t hostConfig = {};
  hostConfig.skip_phy_setup = false;
  hostConfig.intr_flags = ESP_INTR_FLAG_LEVEL1;

  const esp_err_t err = usb_host_install(&hostConfig);
  if (err != ESP_OK) {
    Serial.printf("usb_host_install failed: %s\r\n", esp_err_to_name(err));
    return;
  }

  xTaskCreatePinnedToCore(usbLibraryTask, "usb_lib", 4096, nullptr, 2, nullptr, 0);
  xTaskCreatePinnedToCore(usbClientTask, "xbox_client", 6144, nullptr, 3, nullptr, 1);
}

void loop() {
  armTick();
  delay(1);
}
