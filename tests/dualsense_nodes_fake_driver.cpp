#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdarg>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <optional>
#include <poll.h>
#include <inputtino/input.hpp>
#include "vibeshine_ds5_uapi.h"

static std::array<bool, VIBESHINE_DS5_SLOTS> busy_slots{};
static std::vector<unsigned> create_attempts;
static bool force_enodev = false;
static unsigned uhid_opens = 0;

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

static void print_nodes(const inputtino::PS5Joypad &pad) {
  auto nodes = pad.get_nodes();
  std::sort(nodes.begin(), nodes.end());
  for (const auto &node : nodes) {
    std::cout << node << ' ';
  }
  std::cout << '\n';
}

int main(int argc, char **argv) {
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
    print_nodes(*first);
  }
  print_nodes(*second);
}
