#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <climits>
#include <cmath>
#include <cstring>
#include <iostream>
#include <crc32.hpp>
#include <cstring>
#include <endian.h>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <inputtino/input.hpp>
#include <inputtino/ds5_usb.hpp>
#include <iomanip>
#include <numeric>
#include <poll.h>
#include <random>
#include <sys/ioctl.h>
#include <unistd.h>
#include <uhid/protected_types.hpp>
#include <uhid/ps5.hpp>
#include <uhid/uhid.hpp>
#include "../../../libvirtualgamepad/linux/vibeshine-ds5/vibeshine_ds5_uapi.h"

namespace inputtino {

static uint32_t sign_crc32(uint32_t seed, const unsigned char *buffer, size_t length) {
  auto crc = CRC32(buffer, length, seed);
  crc = htole32(crc); // Convert to little endian
  return crc;
}

static bool parse_ds5_output(const uhid_event &ev, uhid::dualsense_output_report_common &report) {
  const auto *data = ev.u.output.data;
  const auto size = ev.u.output.size;
  if (data == nullptr || size == 0) {
    return false;
  }

  static_assert(sizeof(report) == 47);

  if (data[0] == uhid::DS_OUTPUT_REPORT_USB) {
    if (size < 1 + sizeof(report)) {
      return false;
    }
    std::memcpy(&report, data + 1, sizeof(report));
    return true;
  }

  if (data[0] != uhid::DS_OUTPUT_REPORT_BT) {
    return false;
  }

  // hid-playstation and libScePad: 0x31, seq, tag 0x10, then the USB common
  // payload. SDL2 sets EnableHID and places common at offset 2.
  if (size >= 3 + sizeof(report) && data[2] == 0x10) {
    std::memcpy(&report, data + 3, sizeof(report));
    return true;
  }

  auto *report_bt = reinterpret_cast<const uhid::dualsense_output_report_bt *>(data);
  const unsigned offset = report_bt->EnableHID ? 2u : 3u;
  if (size < offset + sizeof(report)) {
    return false;
  }
  std::memcpy(&report, data + offset, sizeof(report));
  return true;
}

static void send_report(PS5JoypadState &state) {
  { // setup timestamp and increase seq_number
    state.current_state.seq_number++;
    if (state.current_state.seq_number >= 255) {
      state.current_state.seq_number = 0;
    }

    // Seems that the timestamp is little endian and 0.33us units
    // see:
    // https://github.com/torvalds/linux/blob/305230142ae0637213bf6e04f6d9f10bbcb74af8/drivers/hid/hid-playstation.c#L1409-L1410
    auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch())
                   .count();
    state.current_state.sensor_timestamp = htole32(now / 333);
  }

  struct uhid_event ev{};
  {
    ev.type = UHID_INPUT2;

    std::size_t header_size;
    if (state.is_bluetooth) {
      auto header = uhid::dualsense_input_report_bt_header{};
      header_size = sizeof(header);
      std::copy(reinterpret_cast<unsigned char *>(&header),
                reinterpret_cast<unsigned char *>(&header) + header_size,
                &ev.u.input2.data[0]);
    } else {
      auto header = uhid::dualsense_input_report_usb_header{};
      header_size = sizeof(header);
      std::copy(reinterpret_cast<unsigned char *>(&header),
                reinterpret_cast<unsigned char *>(&header) + header_size,
                &ev.u.input2.data[0]);
    }

    unsigned char *data = (unsigned char *)&state.current_state;
    std::copy(data, data + sizeof(state.current_state), &ev.u.input2.data[header_size]);

    ev.u.input2.size = header_size + sizeof(state.current_state);
  }

  if (state.is_bluetooth) { // CRC32 encode the data and append it to the reply
    ev.u.input2.size += uhid::PS_INPUT_REPORT_BT_OFFSET;

    auto end_of_msg = ev.u.input2.size - 4; // (Last 4 bytes contains crc32)
    auto crc = sign_crc32(uhid::PS_INPUT_CRC32, &ev.u.input2.data[0], end_of_msg);
    std::copy(reinterpret_cast<unsigned char *>(&crc),
              reinterpret_cast<unsigned char *>(&crc) + 4,
              &ev.u.input2.data[end_of_msg]);
  }

  if (state.gadget_fd >= 0) {
    unsigned char report[VIBESHINE_DS5_INPUT_SIZE] = {};
    std::size_t header_size = sizeof(uhid::dualsense_input_report_usb_header);
    auto header = uhid::dualsense_input_report_usb_header{};
    std::copy(reinterpret_cast<unsigned char *>(&header),
              reinterpret_cast<unsigned char *>(&header) + header_size, report);
    unsigned char *data = (unsigned char *)&state.current_state;
    std::copy(data, data + sizeof(state.current_state), report + header_size);
    (void)!write(state.gadget_fd, report, sizeof(report));
    return;
  }
  state.dev->send(ev);
}

static void on_uhid_event(std::shared_ptr<PS5JoypadState> state, uhid_event ev, int fd) {
  switch (ev.type) {
  case UHID_GET_REPORT: {
    uhid_event answer{};
    answer.type = UHID_GET_REPORT_REPLY;
    answer.u.get_report_reply.id = ev.u.get_report.id;
    answer.u.get_report_reply.err = 0;
    ds5_usb::feature_state features;
    std::reverse_copy(std::begin(state->mac_address), std::end(state->mac_address), features.address.begin());
    if (ev.u.get_report.rtype == UHID_FEATURE_REPORT) {
      answer.u.get_report_reply.size = ds5_usb::get_feature(
          ev.u.get_report.rnum, answer.u.get_report_reply.data,
          sizeof(answer.u.get_report_reply.data), features);
    }
    if (!answer.u.get_report_reply.size) {
      answer.u.get_report_reply.err = EINVAL;
    }

    auto res = uhid::uhid_write(fd, &answer);
    // TODO: signal error somehow
    break;
  }
  case UHID_SET_REPORT: {
    uhid_event answer{};
    answer.type = UHID_SET_REPORT_REPLY;
    answer.u.set_report_reply.id = ev.u.set_report.id;
    ds5_usb::feature_state features;
    if (ev.u.set_report.rtype == UHID_FEATURE_REPORT) {
      if (!ds5_usb::set_feature(ev.u.set_report.rnum, ev.u.set_report.data,
                                ev.u.set_report.size, features)) {
        answer.u.set_report_reply.err = EINVAL;
      }
    } else if (ev.u.set_report.rtype == UHID_OUTPUT_REPORT &&
               ev.u.set_report.rnum == uhid::DS_OUTPUT_REPORT_USB &&
               ev.u.set_report.size >= 48 && ev.u.set_report.data[0] == uhid::DS_OUTPUT_REPORT_USB) {
      uhid_event output{};
      output.type = UHID_OUTPUT;
      output.u.output.size = ev.u.set_report.size;
      std::copy_n(ev.u.set_report.data, ev.u.set_report.size, output.u.output.data);
      on_uhid_event(state, output, fd);
    } else {
      answer.u.set_report_reply.err = EINVAL;
    }
    uhid::uhid_write(fd, &answer);
    break;
  }
  case UHID_OUTPUT: { // This is sent if the HID device driver wants to send raw data to the device
    // Here is where we'll get Rumble and LED events
    uhid::dualsense_output_report_common report{};
    if (!parse_ds5_output(ev, report)) {
      break;
    }

    /*
     * RUMBLE
     * The PS5 joypad seems to report values in the range 0-255,
     * we'll turn those into 0-0xFFFF
     */
    if (report.valid_flag0 & uhid::MOTOR_OR_COMPATIBLE_VIBRATION || report.valid_flag2 & uhid::COMPATIBLE_VIBRATION) {
      auto left = (report.motor_left / 255.0f) * 0xFFFF;
      auto right = (report.motor_right / 255.0f) * 0xFFFF;
      if (state->on_rumble) {
        (*state->on_rumble)(left, right);
      }
    } else if (report.valid_flag0 == 0 && report.valid_flag1 == 0 && report.valid_flag2 == 0) {
      // Seems to be a special stop rumble event, let's propagate it
      if (state->on_rumble) {
        (*state->on_rumble)(0, 0);
      }
    }

    /**
     * Trigger effects
     */
    bool right_trigger = report.valid_flag0 & uhid::RIGHT_TRIGGER_EFFECT;
    bool left_trigger = report.valid_flag0 & uhid::LEFT_TRIGGER_EFFECT;
    if ((right_trigger || left_trigger) && state->on_trigger_effect) {
      auto left_array_start = std::begin(report.left_trigger_effect);
      auto left_array_end = std::end(report.left_trigger_effect);
      auto right_array_start = std::begin(report.right_trigger_effect);
      auto right_array_end = std::end(report.right_trigger_effect);
      // We have to cache these values because these flags will be set as long as the effect is active
      uint32_t left_trigger_hash = std::accumulate(left_array_start, left_array_end, 0ul);
      uint32_t right_trigger_hash = std::accumulate(right_array_start, right_array_end, 0ul);
      if ((left_trigger && state->last_left_trigger_event != left_trigger_hash) ||
          (right_trigger && state->last_right_trigger_event != right_trigger_hash)) {
        // First, update the cache
        if (left_trigger)
          state->last_left_trigger_event = left_trigger_hash;
        if (right_trigger)
          state->last_right_trigger_event = right_trigger_hash;

        // Then, trigger the event
        uint8_t event_flags = (report.valid_flag0 & uhid::LEFT_TRIGGER_EFFECT) |
                              (report.valid_flag0 & uhid::RIGHT_TRIGGER_EFFECT);
        PS5Joypad::TriggerEffect effect = {.event_flags = event_flags,
                                           .type_left = report.left_trigger_effect_type,
                                           .type_right = report.right_trigger_effect_type};
        std::copy(left_array_start, left_array_end, std::begin(effect.left));
        std::copy(right_array_start, right_array_end, std::begin(effect.right));
        (*state->on_trigger_effect)(effect);
      }
    }

    /*
     * LED
     */
    if (report.valid_flag1 & uhid::LIGHTBAR_ENABLE) {
      if (state->on_led) {
        // TODO: should we blend brightness?
        (*state->on_led)(report.lightbar_red, report.lightbar_green, report.lightbar_blue);
      }
    }
  }
  default:
    break;
  }
}

PS5Joypad::PS5Joypad(uint16_t vendor_id, std::array<unsigned char, 6> mac_address)
    : _state(std::make_shared<PS5JoypadState>()) {
  std::copy(mac_address.begin(), mac_address.end(), this->_state->mac_address);
  this->_state->vendor_id = vendor_id;
  // Set touchpad as not pressed
  this->_state->current_state.points[0].contact = 1;
  this->_state->current_state.points[1].contact = 1;
  // Set the battery to 100% (so that if the client doesn't report it we don't trigger annoying low battery warnings)
  this->_state->current_state.battery_charge = 10;
  this->_state->current_state.battery_status = BATTERY_FULL;
}

static void apply_ds5_hid_output(const std::shared_ptr<PS5JoypadState> &state, const unsigned char *data, std::size_t size) {
  if (size < 48 || data[0] != uhid::DS_OUTPUT_REPORT_USB) {
    return;
  }
  uhid_event ev{};
  ev.type = UHID_OUTPUT;
  ev.u.output.size = static_cast<__u16>(std::min(size, sizeof(ev.u.output.data)));
  std::copy_n(data, ev.u.output.size, ev.u.output.data);
  on_uhid_event(state, ev, -1);
}

static void apply_ds5_pcm_rumble(const std::shared_ptr<PS5JoypadState> &state, const unsigned char *data, std::size_t size) {
  std::function<void(const unsigned char *, std::size_t)> haptics;
  {
    std::lock_guard<std::mutex> guard(state->haptics_mutex);
    haptics = state->on_haptics;
  }
  if (haptics) {
    if (size && size % VIBESHINE_DS5_PCM_FRAME_BYTES == 0) haptics(data, size);
    return;
  }
  if (!state->on_rumble || size < VIBESHINE_DS5_PCM_FRAME_BYTES) {
    return;
  }
  const auto *samples = reinterpret_cast<const std::int16_t *>(data);
  const std::size_t frames = size / VIBESHINE_DS5_PCM_FRAME_BYTES;
  double sum_l = 0;
  double sum_r = 0;
  for (std::size_t i = 0; i < frames; ++i) {
    const double rl = samples[i * 4 + 2] / 32768.0;
    const double rr = samples[i * 4 + 3] / 32768.0;
    sum_l += rl * rl;
    sum_r += rr * rr;
  }
  const auto to_motor = [](double mean_square) {
    const double rms = std::sqrt(mean_square);
    const int mag = static_cast<int>(std::clamp(rms * 4.0, 0.0, 1.0) * 0xFFFF);
    return mag;
  };
  (*state->on_rumble)(to_motor(sum_l / static_cast<double>(frames)),
                      to_motor(sum_r / static_cast<double>(frames)));
}

static void gadget_event_loop(std::shared_ptr<PS5JoypadState> state) {
  // Keep the descriptor alive until this thread has joined. Closing it from
  // another thread does not cancel a blocking read on the gadget driver.
  pollfd pending{state->gadget_fd, POLLIN, 0};
  while (!state->stop_repeat_thread) {
    const int ready = poll(&pending, 1, 50);
    if (state->stop_repeat_thread) {
      break;
    }
    if (ready < 0) {
      if (errno == EINTR) continue;
      break;
    }
    if (ready == 0) continue;
    if (pending.revents & (POLLERR | POLLHUP | POLLNVAL)) break;
    if (!(pending.revents & POLLIN)) continue;
    vibeshine_ds5_event ev{};
    const ssize_t n = read(state->gadget_fd, &ev, sizeof(ev));
    if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
    if (n <= 0) break;
    if (n != static_cast<ssize_t>(sizeof(ev)) || ev.size > sizeof(ev.data)) {
      continue;
    }
    if (ev.type == VIBESHINE_DS5_EVENT_OUTPUT) {
      apply_ds5_hid_output(state, ev.data, ev.size);
    } else if (ev.type == VIBESHINE_DS5_EVENT_PCM) {
      apply_ds5_pcm_rumble(state, ev.data, ev.size);
    }
  }
}

PS5Joypad::~PS5Joypad() {
  if (!this->_state) {
    return;
  }
  this->_state->stop_repeat_thread = true;
  if (this->_state->gadget_thread.joinable()) {
    this->_state->gadget_thread.join();
  }
  if (this->_send_input_thread.joinable()) {
    this->_send_input_thread.join();
  }
  // Both workers must stop before destroying the slot or reusing its fd.
  if (this->_state->gadget_fd >= 0) {
    ioctl(this->_state->gadget_fd, VIBESHINE_DS5_DESTROY);
    close(this->_state->gadget_fd);
    this->_state->gadget_fd = -1;
  }
  if (this->_state->dev) {
    this->_state->dev->stop_thread();
    this->_state->dev.reset();
  }
}

Result<PS5Joypad> PS5Joypad::create(const DeviceDefinition &device) {
  constexpr bool use_bluetooth = false; // Native games require the USB initialization contract.

  auto def = uhid::DeviceDefinition{
      .name = device.name,
      .phys = device.device_phys,
      .uniq = device.device_uniq,
      .bus = BUS_USB,
      .vendor = static_cast<uint32_t>(device.vendor_id),
      .product = static_cast<uint32_t>(device.product_id),
      .version = static_cast<uint32_t>(device.version),
      .country = 0,
      .report_description = {std::begin(ds5_usb::report_descriptor), std::end(ds5_usb::report_descriptor)}};

  std::array<unsigned char, 6> mac_address = {};
  if (def.uniq.empty()) {
    mac_address = generate_mac_address();
  } else {
    // Assuming we have in input a MAC address in the format of xx:xx:xx:xx:xx:xx
    std::stringstream ss(def.uniq);
    for (int i = 0; i < 6; ++i) {
      unsigned int value;
      ss >> std::hex >> value;
      mac_address[i] = static_cast<unsigned char>(value);
      if (i < 5)
        ss.ignore(1, ':');
    }
  }
  auto joypad = PS5Joypad(device.vendor_id, mac_address);

  if (def.phys.empty()) {
    def.phys = "INPUTTINO_USB_LINK";
  }
  if (def.uniq.empty()) {
    def.uniq = joypad.get_mac_address();
  }

  joypad._state->is_bluetooth = use_bluetooth;

  const int gadget_fd = open("/dev/vibeshine-ds5", O_RDWR | O_CLOEXEC | O_NONBLOCK);
  if (gadget_fd < 0) {
    std::cerr << "DualSense USB gadget open(/dev/vibeshine-ds5) failed: " << strerror(errno) << '\n';
  } else {
    vibeshine_ds5_create create{};
    std::copy(mac_address.begin(), mac_address.end(), create.mac);
    // The MAC only picks the preferred slot: random addresses collide, and a
    // busy slot says nothing about the others.
    int created = -1;
    for (unsigned i = 0; i < VIBESHINE_DS5_SLOTS; ++i) {
      create.slot = (mac_address[5] + i) % VIBESHINE_DS5_SLOTS;
      created = ioctl(gadget_fd, VIBESHINE_DS5_CREATE, &create);
      if (created == 0 || errno != EBUSY) break;
    }
    if (created != 0) {
      std::cerr << "DualSense USB gadget CREATE failed: " << strerror(errno) << '\n';
      close(gadget_fd);
    } else {
      joypad._state->gadget_fd = gadget_fd;
      joypad._state->gadget_slot = static_cast<int>(create.slot);
      joypad._state->gadget_thread = std::thread([state = joypad._state]() { gadget_event_loop(state); });
      joypad._send_input_thread = std::thread([state = joypad._state]() {
        while (!state->stop_repeat_thread) {
          send_report(*state);
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
      });
      return joypad;
    }
  }

  auto dev =
      uhid::Device::create(def, [state = joypad._state](uhid_event ev, int fd) { on_uhid_event(state, ev, fd); });
  if (dev) {
    joypad._state->is_bluetooth = use_bluetooth;
    joypad._state->dev = std::make_shared<uhid::Device>(std::move(*dev));

    // Readers will expect frequent events event if the state hasn't changed
    joypad._send_input_thread = std::thread([state = joypad._state]() {
      while (!state->stop_repeat_thread) {
        send_report(*state);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    });


    return joypad;
  }
  return Error(dev.getErrorMessage());
}

static int scale_value(int input, int input_start, int input_end, int output_start, int output_end) {
  auto slope = 1.0 * (output_end - output_start) / (input_end - input_start);
  return output_start + std::round(slope * (input - input_start));
}

template <typename T> std::string to_hex(T i) {
  std::stringstream stream;
  stream << std::hex << std::uppercase << i;
  return stream.str();
}

std::string PS5Joypad::get_mac_address() const {
  std::stringstream stream;
  stream << std::hex << std::setfill('0') << std::setw(2) << (unsigned int)_state->mac_address[0] << ":" << std::setw(2)
         << (unsigned int)_state->mac_address[1] << ":" << std::setw(2) << (unsigned int)_state->mac_address[2] << ":"
         << std::setw(2) << (unsigned int)_state->mac_address[3] << ":" << std::setw(2)
         << (unsigned int)_state->mac_address[4] << ":" << std::setw(2) << (unsigned int)_state->mac_address[5];
  return stream.str();
}

/**
 * Match the input devices by the MAC address set for this controller.
 *
 * @returns a list of paths to the created input devices ex:
 * /sys/devices/virtual/misc/uhid/0003:054C:0CE6.000D/input/input58/
 */
std::vector<std::string> PS5Joypad::get_sys_nodes() const {
  std::vector<std::string> nodes;
  const auto target_mac = get_mac_address();
  if (_state && _state->gadget_fd >= 0) {
    namespace fs = std::filesystem;
    std::error_code ec;
    for (const auto &entry : fs::directory_iterator{"/sys/bus/hid/devices", ec}) {
      if (entry.path().filename().string().rfind("0003:054C:0CE6.", 0) != 0) {
        continue;
      }

      // Resolve the HID link to check its USB interface parent. A UHID device
      // can also advertise BUS_USB.
      const auto hid = fs::canonical(entry.path(), ec);
      if (ec || !fs::exists(hid.parent_path() / "bInterfaceNumber", ec)) {
        continue;
      }

      // hid-playstation exposes the pairing MAC as uniq on each input device.
      for (const auto &input : fs::directory_iterator{hid / "input", ec}) {
        if (!input.is_directory(ec)) {
          continue;
        }
        std::ifstream uniq{input.path() / "uniq"};
        std::string mac;
        if (std::getline(uniq, mac) && mac == target_mac) {
          nodes.push_back(input.path().string());
        }
      }
    }
    return nodes;
  }
  auto base_path = "/sys/devices/virtual/misc/uhid/";
  if (std::filesystem::exists(base_path)) {
    auto uhid_entries = std::filesystem::directory_iterator{base_path};
    for (auto uhid_entry : uhid_entries) {
      // Here we are looking for a directory that has a name like {BUS_ID}:{VENDOR_ID}:{PRODUCT_ID}.xxxx
      // (ex: 0003:054C:0CE6.000D)
      auto uhid_candidate_path = uhid_entry.path().filename().string();
      auto target_id = to_hex(this->_state->vendor_id);
      if (uhid_entry.is_directory() && uhid_candidate_path.find(target_id) != std::string::npos) {
        // Found a match! Let's scan the input devices in that directory
        if (std::filesystem::exists(uhid_entry.path() / "input")) {
          // ex: /sys/devices/virtual/misc/uhid/0003:054C:0CE6.000D/input/
          auto dev_entries = std::filesystem::directory_iterator{uhid_entry.path() / "input"};
          for (auto dev_entry : dev_entries) {
            // Here we only have a match if the "uniq" file inside contains the same MAC address that we've set
            if (dev_entry.is_directory()) {
              // ex: /sys/devices/virtual/misc/uhid/0003:054C:0CE6.000D/input/input58/uniq
              auto dev_uniq_path = dev_entry.path() / "uniq";
              if (std::filesystem::exists(dev_uniq_path)) {
                std::ifstream dev_uniq_file{dev_uniq_path};
                std::string line;
                std::getline(dev_uniq_file, line);
                if (line == target_mac) {
                  nodes.push_back(dev_entry.path().string());
                }
              } else {
                fprintf(stderr, "Unable to get joypad nodes, path %s does not exist\n", dev_uniq_path.string().c_str());
              }
            }
          }
        } else {
          fprintf(stderr, "Unable to get joypad nodes, path %s does not exist\n", uhid_entry.path().string().c_str());
        }
      }
    }
  } else {
    fprintf(stderr, "Unable to get joypad nodes, path %s does not exist\n", base_path);
  }
  return nodes;
}

std::vector<std::string> PS5Joypad::get_nodes() const {
  std::vector<std::string> nodes;

  auto sys_nodes = get_sys_nodes();
  for (const auto dev_entry : sys_nodes) {
    auto dev_nodes = std::filesystem::directory_iterator{dev_entry};
    for (auto dev_node : dev_nodes) {
      if (dev_node.is_directory() && (dev_node.path().filename().string().rfind("event", 0) == 0 ||
                                      dev_node.path().filename().string().rfind("js", 0) == 0)) {
        nodes.push_back(("/dev/input/" / dev_node.path().filename()).string());
      }
    }
  }

  return nodes;
}

void PS5Joypad::set_pressed_buttons(unsigned int pressed) {
  { // First reset everything to non-pressed
    this->_state->current_state.buttons[0] = 0;
    // Don't reset L2 and R2, these are handled in set_triggers
    this->_state->current_state.buttons[1] &= (uhid::L2 | uhid::R2);
    this->_state->current_state.buttons[2] = 0;
    this->_state->current_state.buttons[3] = 0;
  }
  {
    if (DPAD_UP & pressed) {     // Pressed UP
      if (DPAD_LEFT & pressed) { // NW
        this->_state->current_state.buttons[0] |= uhid::HAT_NW;
      } else if (DPAD_RIGHT & pressed) { // NE
        this->_state->current_state.buttons[0] |= uhid::HAT_NE;
      } else { // N
        this->_state->current_state.buttons[0] |= uhid::HAT_N;
      }
    }

    if (DPAD_DOWN & pressed) {   // Pressed DOWN
      if (DPAD_LEFT & pressed) { // SW
        this->_state->current_state.buttons[0] |= uhid::HAT_SW;
      } else if (DPAD_RIGHT & pressed) { // SE
        this->_state->current_state.buttons[0] |= uhid::HAT_SE;
      } else { // S
        this->_state->current_state.buttons[0] |= uhid::HAT_S;
      }
    }

    if (DPAD_LEFT & pressed) {                              // Pressed LEFT
      if (!(DPAD_UP & pressed) && !(DPAD_DOWN & pressed)) { // Pressed only LEFT
        this->_state->current_state.buttons[0] |= uhid::HAT_W;
      }
    }

    if (DPAD_RIGHT & pressed) {                             // Pressed RIGHT
      if (!(DPAD_UP & pressed) && !(DPAD_DOWN & pressed)) { // Pressed only RIGHT
        this->_state->current_state.buttons[0] |= uhid::HAT_E;
      }
    }

    if (!(DPAD_UP & pressed) && !(DPAD_DOWN & pressed) && !(DPAD_LEFT & pressed) && !(DPAD_RIGHT & pressed)) {
      this->_state->current_state.buttons[0] |= uhid::HAT_NEUTRAL;
    }

    // TODO: L2/R2 ??

    if (X & pressed)
      this->_state->current_state.buttons[0] |= uhid::SQUARE;
    if (Y & pressed)
      this->_state->current_state.buttons[0] |= uhid::TRIANGLE;
    if (A & pressed)
      this->_state->current_state.buttons[0] |= uhid::CROSS;
    if (B & pressed)
      this->_state->current_state.buttons[0] |= uhid::CIRCLE;
    if (LEFT_BUTTON & pressed)
      this->_state->current_state.buttons[1] |= uhid::L1;
    if (RIGHT_BUTTON & pressed)
      this->_state->current_state.buttons[1] |= uhid::R1;
    if (LEFT_STICK & pressed)
      this->_state->current_state.buttons[1] |= uhid::L3;
    if (RIGHT_STICK & pressed)
      this->_state->current_state.buttons[1] |= uhid::R3;
    if (START & pressed)
      this->_state->current_state.buttons[1] |= uhid::OPTIONS;
    if (BACK & pressed)
      this->_state->current_state.buttons[1] |= uhid::CREATE;
    if (TOUCHPAD_FLAG & pressed)
      this->_state->current_state.buttons[2] |= uhid::TOUCHPAD;
    if (HOME & pressed)
      this->_state->current_state.buttons[2] |= uhid::PS_HOME;
    if (MISC_FLAG & pressed)
      this->_state->current_state.buttons[2] |= uhid::MIC_MUTE;
  }
  send_report(*this->_state);
}
void PS5Joypad::set_triggers(int16_t left, int16_t right) {
  this->_state->current_state.z = scale_value(left, 0, 255, uhid::PS5_AXIS_MIN, uhid::PS5_AXIS_MAX);
  this->_state->current_state.rz = scale_value(right, 0, 255, uhid::PS5_AXIS_MIN, uhid::PS5_AXIS_MAX);

  if (left == 0)
    this->_state->current_state.buttons[1] &= ~uhid::L2;
  else
    this->_state->current_state.buttons[1] |= uhid::L2;

  if (right == 0)
    this->_state->current_state.buttons[1] &= ~uhid::R2;
  else
    this->_state->current_state.buttons[1] |= uhid::R2;

  send_report(*this->_state);
}
void PS5Joypad::set_stick(Joypad::STICK_POSITION stick_type, short x, short y) {
  switch (stick_type) {
  case RS: {
    this->_state->current_state.rx = scale_value(x, -32768, 32767, uhid::PS5_AXIS_MIN, uhid::PS5_AXIS_MAX);
    this->_state->current_state.ry = scale_value(-y, -32768, 32767, uhid::PS5_AXIS_MIN, uhid::PS5_AXIS_MAX);
    send_report(*this->_state);
    break;
  }
  case LS: {
    this->_state->current_state.x = scale_value(x, -32768, 32767, uhid::PS5_AXIS_MIN, uhid::PS5_AXIS_MAX);
    this->_state->current_state.y = scale_value(-y, -32768, 32767, uhid::PS5_AXIS_MIN, uhid::PS5_AXIS_MAX);
    send_report(*this->_state);
    break;
  }
  }
}
void PS5Joypad::set_on_rumble(const std::function<void(int, int)> &callback) {
  this->_state->on_rumble = callback;
}

void PS5Joypad::set_on_haptics(const std::function<void(const unsigned char *, std::size_t)> &callback) {
  std::lock_guard<std::mutex> guard(_state->haptics_mutex);
  _state->on_haptics = callback;
}

/**
 * For a rationale behind this, see: https://github.com/LizardByte/Sunshine/issues/3247#issuecomment-2428065349
 */
static __le16 to_le_signed(float original, float value) {
  if (!std::isfinite(value)) value = 0;
  value = std::clamp(value, static_cast<float>(SHRT_MIN), static_cast<float>(SHRT_MAX));
  return htole16(static_cast<int16_t>(std::lround(value)));
}

void PS5Joypad::set_motion(PS5Joypad::MOTION_TYPE type, float x, float y, float z) {
  switch (type) {
  case ACCELERATION: {
    this->_state->current_state.accel[0] = to_le_signed(x, (x / uhid::SDL_STANDARD_GRAVITY_CONST * 8192));
    this->_state->current_state.accel[1] = to_le_signed(y, (y / uhid::SDL_STANDARD_GRAVITY_CONST * 8192));
    this->_state->current_state.accel[2] = to_le_signed(z, (z / uhid::SDL_STANDARD_GRAVITY_CONST * 8192));

    send_report(*this->_state);
    break;
  }
  case GYROSCOPE: {
    this->_state->current_state.gyro[0] = to_le_signed(x, x * (16.0f * 180.0f / 3.14159265358979323846f));
    this->_state->current_state.gyro[1] = to_le_signed(y, y * (16.0f * 180.0f / 3.14159265358979323846f));
    this->_state->current_state.gyro[2] = to_le_signed(z, z * (16.0f * 180.0f / 3.14159265358979323846f));

    send_report(*this->_state);
    break;
  }
  }
}

void PS5Joypad::set_battery(PS5Joypad::BATTERY_STATE state, int percentage) {
  /*
   * Each unit of battery data corresponds to 10%
   * 0 = 0-9%, 1 = 10-19%, .. and 10 = 100%
   */
  this->_state->current_state.battery_charge = std::lround((percentage / 10));
  this->_state->current_state.battery_status = state;
  send_report(*this->_state);
}

void PS5Joypad::set_on_led(const std::function<void(int, int, int)> &callback) {
  this->_state->on_led = callback;
}

void PS5Joypad::set_on_trigger_effect(const std::function<void(const TriggerEffect &)> &callback) {
  this->_state->on_trigger_effect = callback;
}

void PS5Joypad::place_finger(int finger_nr, uint16_t x, uint16_t y) {
  if (finger_nr <= 1) {
    // If this finger was previously unpressed, we should increase the touch id
    if (this->_state->current_state.points[finger_nr].contact == 1) {
      this->_state->current_state.points[finger_nr].id = ++this->_state->last_touch_id;
    }
    this->_state->current_state.points[finger_nr].contact = 0;

    this->_state->current_state.points[finger_nr].x_lo = static_cast<uint8_t>(x & 0x00FF);
    this->_state->current_state.points[finger_nr].x_hi = static_cast<uint8_t>((x & 0x0F00) >> 8);

    this->_state->current_state.points[finger_nr].y_lo = static_cast<uint8_t>(y & 0x000F);
    this->_state->current_state.points[finger_nr].y_hi = static_cast<uint8_t>((y & 0x0FF0) >> 4);

    send_report(*this->_state);
  }
}

void PS5Joypad::release_finger(int finger_nr) {
  if (finger_nr <= 1) {
    // if it goes above 0x7F we should reset it to 0
    if (this->_state->last_touch_id >= 0x7E) {
      this->_state->last_touch_id = 0;
    }
    this->_state->current_state.points[finger_nr].contact = 1;
    send_report(*this->_state);
  }
}

} // namespace inputtino
