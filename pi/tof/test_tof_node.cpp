// Host test of the sensor's device node that can come and go (pi/tof/tof_node.hpp, rover-bot#143 option C). A plain file stands in for the
// i2c-dev node and a symlink for udev's /dev/i2c-tof, so every transfer fails (a file is no I2C bus): what is checked is what the transport
// does about the node, not the bytes:
//   * a name that is not there: said so, absent, nothing left open, and found once it is there;
//   * a failed transfer while the node is there is the transfer's own error, and the node stays open;
//   * a node that goes away: ENODEV, and no descriptor of it left open (the kernel waits for the last one before the adapter can come back);
//     when the name is back, on another node, that one is opened and locked;
//   * the lock taken through the symlink is the device's: a second reader is refused by either name;
//   * same_bus: a name, a symlink to it, another node, a name that is not there.
#include <dirent.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "tof_node.hpp"

namespace {

using namespace rover::tof;

int failures = 0;
void check(bool ok, const char* what, long long got = 0, long long want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, got, want);
    ++failures;
  }
}

void make_file(const std::string& path) {
  std::FILE* f = std::fopen(path.c_str(), "w");
  if (f == nullptr) {
    std::perror(path.c_str());
    std::exit(1);
  }
  std::fclose(f);
}

void link_to(const std::string& target, const std::string& link) {
  ::unlink(link.c_str());
  if (::symlink(target.c_str(), link.c_str()) != 0) {
    std::perror(link.c_str());
    std::exit(1);
  }
}

// How many of this process's descriptors are open on `path`, deleted or not.
int open_on(const std::string& path) {
  int n = 0;
  DIR* d = ::opendir("/proc/self/fd");
  if (d == nullptr) return -1;
  while (const dirent* e = ::readdir(d)) {
    char to[512];
    const ssize_t k = ::readlink((std::string("/proc/self/fd/") + e->d_name).c_str(), to, sizeof to - 1);
    if (k <= 0) continue;
    const std::string t(to, static_cast<std::size_t>(k));
    if (t == path || t == path + " (deleted)") ++n;
  }
  ::closedir(d);
  return n;
}

}  // namespace

int main() {
  const char* base = std::getenv("TMPDIR");
  std::string dir = std::string(base != nullptr && *base != '\0' ? base : "/tmp") + "/test_tof_node.XXXXXX";
  if (::mkdtemp(dir.data()) == nullptr) {
    std::perror("mkdtemp");
    return 1;
  }
  char real[4096];
  if (::realpath(dir.c_str(), real) == nullptr) return 1;
  dir = real;
  const std::string a = dir + "/i2c-22", b = dir + "/i2c-23", imu = dir + "/i2c-3", name = dir + "/i2c-tof";
  std::uint8_t byte = 0;
  std::string why;
  {
    NodeTransport bus(name, 0x29, 128);
    check(!bus.ready(&why) && bus.absent() && !bus.is_open(), "no such name: not ready, absent");
    check(why.find(name + " is not there") != std::string::npos && why.find("USB adapter is not plugged in") != std::string::npos, "and says so");
    check(bus.read(0, &byte, 1) == ENODEV, "a transfer on it is ENODEV");

    make_file(a);
    link_to("i2c-22", name);
    check(bus.ready(&why) && !bus.absent() && bus.is_open(), "the name is there: open");
    check(open_on(a) == 2, "two descriptors: the bus's and the lock's", open_on(a), 2);
    const int e = bus.read(0, &byte, 1);
    check(e != 0 && e != ENODEV, "a transfer that fails with the node there keeps its own error", e);
    check(bus.is_open() && bus.times_gone() == 0, "and the node stays open");

    NodeTransport second(a, 0x29, 128);
    check(!second.ready(&why) && !second.absent() && why.find("in use by another program") != std::string::npos,
          "a second reader is refused by the node's own name while the symlink's holder has it");
    check(!second.is_open(), "and holds nothing");

    // unplugged: the node and its name go
    ::unlink(name.c_str());
    ::unlink(a.c_str());
    check(bus.write(0, &byte, 1) == ENODEV, "the node went away: ENODEV");
    check(!bus.is_open() && bus.times_gone() == 1 && open_on(a) == 0, "and no descriptor of it is left open", open_on(a), 0);
    check(bus.write(0, &byte, 1) == ENODEV && bus.absent() && bus.times_gone() == 1, "still away: ENODEV again, counted once");

    // back, under another number
    make_file(b);
    link_to("i2c-23", name);
    const int e2 = bus.write(0, &byte, 1);
    check(e2 != 0 && e2 != ENODEV && bus.is_open() && open_on(b) == 2, "back on another node: opened and locked by the next transfer", e2);

    // the name moved to another node while this one is still there
    make_file(a);
    link_to("i2c-22", name);
    check(bus.read(0, &byte, 1) == ENODEV && open_on(b) == 0, "the name leads elsewhere: the old node is let go");
    check(bus.ready(&why) && open_on(a) == 2, "and the new one taken");

    // held by another program when it comes back
    ::unlink(name.c_str());
    check(bus.read(0, &byte, 1) == ENODEV, "the name alone gone: away too");
    rover::slam::DeviceLock other;
    check(other.acquire(a, 0x29, &why), "another program takes the device");
    link_to("i2c-22", name);
    check(bus.read(0, &byte, 1) == EBUSY && !bus.absent() && !bus.is_open(), "back but held: EBUSY, not absent, nothing open");
    other.release();
    check(bus.ready(&why), "and taken once it is free");
  }
  check(open_on(a) == 0, "nothing open after the transport is gone");

  make_file(imu);
  check(same_bus(imu, imu) && same_bus("/dev/no-such", "/dev/no-such"), "same_bus: one name");
  check(same_bus(name, a) && same_bus(a, name), "same_bus: a symlink and its node");
  check(!same_bus(name, imu), "same_bus: two nodes");
  ::unlink(name.c_str());
  check(!same_bus(name, imu), "same_bus: a name that is not there is not the IMU's bus");
  link_to("i2c-3", name);
  check(same_bus(name, imu), "same_bus: the name made to lead to the IMU's bus");
  // character devices compare by number: the same one, and two of them
  check(same_bus("/dev/null", "/dev/null") && !same_bus("/dev/null", "/dev/zero"), "same_bus: character devices");

  for (const std::string& p : {a, b, imu, name}) ::unlink(p.c_str());
  ::rmdir(dir.c_str());
  if (failures != 0) {
    std::fprintf(stderr, "test_tof_node: %d failed\n", failures);
    return 1;
  }
  std::puts("test_tof_node: ok");
  return 0;
}
