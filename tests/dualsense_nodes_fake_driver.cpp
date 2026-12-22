#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdarg>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <poll.h>
#include <sstream>
#include <inputtino/input.h>
#include <inputtino/input.hpp>
#include "vibeshine_ds5_uapi.h"

static std::array<bool, VIBESHINE_DS5_SLOTS> busy_slots{};
static std::vector<unsigned> create_attempts;
static std::string last_gadget_mac;
static bool force_enodev = false;
static unsigned uhid_opens = 0;

// Seed the real MAC generator deterministically without using host entropy.
extern "C" void __wrap__ZNSt13random_device7_M_initERKNSt7__cxx1112basic_stringIcSt11char_traitsIcESaIcEEE(
    std::random_device *, const std::string &) {}

extern "C" void __wrap__ZNSt13random_device7_M_finiEv(std::random_device *) {}

extern "C" unsigned __wrap__ZNSt13random_device9_M_getvalEv(std::random_device *) {
  static unsigned seed = 12345;
  return seed++;
}

extern "C" int __real_open(const char *, int, ...);

extern "C" int __wrap_open(const char *path, int flags, ...) {
  if (std::strcmp(path, "/dev/uhid") == 0) {
    ++uhid_opens;
  } else if (std::strcmp(path, "/dev/vibeshine-ds5") != 0) {
    errno = ENOENT;
    return -1;
  }
  return __real_open("/dev/null", flags);
}

extern "C" int __wrap_ioctl(int, unsigned long command, ...) {
  if (command == VIBESHINE_DS5_DESTROY) {
    return 0;
  }
  if (command != VIBESHINE_DS5_CREATE) {
    errno = EINVAL;
    return -1;
  }
  va_list args;
  va_start(args, command);
  const auto *request = va_arg(args, vibeshine_ds5_create *);
  va_end(args);

  std::ostringstream mac;
  mac << std::hex << std::setfill('0');
  for (std::size_t i = 0; i < sizeof(request->mac); ++i) {
    if (i != 0) {
      mac << ':';
    }
    mac << std::setw(2) << static_cast<unsigned>(request->mac[i]);
  }
  last_gadget_mac = mac.str();

  const auto slot = request->slot;
  create_attempts.push_back(slot);
  if (force_enodev) {
    errno = ENODEV;
    return -1;
  }
  if (busy_slots.at(slot)) {
    errno = EBUSY;
    return -1;
  }
  busy_slots.at(slot) = true;
  return 0;
}

extern "C" int __wrap_poll(pollfd *fd, nfds_t, int) {
  fd->revents = POLLHUP;
  return 1;
}

static inputtino::Result<inputtino::PS5Joypad> create_pad(const char *mac) {
  return inputtino::PS5Joypad::create({"DualSense", 0x054c, 0x0ce6, 0x8111, "", mac});
}

static void print_nodes(std::vector<std::string> nodes) {
  std::sort(nodes.begin(), nodes.end());
  for (const auto &node : nodes) {
    std::cout << node << ' ';
  }
  std::cout << '\n';
}

static void print_c_nodes(InputtinoPS5Joypad *pad) {
  int count = 0;
  auto raw_nodes = inputtino_joypad_ps5_get_nodes(pad, &count);
  std::vector<std::string> nodes;
  for (int i = 0; i < count; ++i) {
    nodes.emplace_back(raw_nodes[i]);
    delete[] raw_nodes[i];
  }
  delete[] raw_nodes;
  print_nodes(std::move(nodes));
}

static void publish_mac(const std::filesystem::path &hid) {
  for (const auto &input : std::filesystem::directory_iterator{hid / "input"}) {
    std::ofstream{input.path() / "uniq"} << last_gadget_mac << '\n';
  }
}

static int run_c_api(const char *explicit_mac) {
  const InputtinoDeviceDefinition device{"DualSense", 0x054c, 0x0ce6, 0x8111, nullptr, explicit_mac};
  const InputtinoErrorHandler error_handler{[](const char *message, void *) { std::cerr << message << '\n'; }, nullptr};
  const auto create = [&] {
    return std::unique_ptr<InputtinoPS5Joypad, decltype(&inputtino_joypad_ps5_destroy)>{
        inputtino_joypad_ps5_create(&device, &error_handler), inputtino_joypad_ps5_destroy};
  };
  const auto first = create();
  if (!first) {
    return 1;
  }
  if (explicit_mac) {
    std::cout << last_gadget_mac << '\n';
    return 0;
  }

  namespace fs = std::filesystem;
  const fs::path hid_bus{"sys/bus/hid/devices"};
  const fs::path pending{"second-pad"};
  publish_mac(fs::directory_iterator{hid_bus}->path());
  const auto second = create();
  if (!second) {
    return 1;
  }

  print_c_nodes(second.get());
  publish_mac(pending);
  fs::rename(pending, hid_bus / fs::read_symlink(pending).filename());
  print_c_nodes(first.get());
  print_c_nodes(second.get());
  return 0;
}

int main(int argc, char **argv) {
  if (argc >= 2 && std::strcmp(argv[1], "c-api") == 0) {
    return run_c_api(argc == 3 ? argv[2] : nullptr);
  }
  force_enodev = argc == 2 && std::strcmp(argv[1], "enodev") == 0;
  std::optional<inputtino::PS5Joypad> first;
  if (!force_enodev) {
    auto pad = create_pad("02:00:00:00:00:ff");
    if (!pad) {
      return 1;
    }
    first.emplace(std::move(*pad));
  }
  auto second = create_pad("02:00:00:00:00:fb");
  if (!second) {
    return 1;
  }
  for (auto slot : create_attempts) {
    std::cout << slot << ' ';
  }
  std::cout << '\n' << uhid_opens << '\n';
  if (first) {
    print_nodes(first->get_nodes());
  }
  print_nodes((*second).get_nodes());
}
