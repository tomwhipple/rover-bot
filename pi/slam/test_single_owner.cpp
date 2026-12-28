// Host test of the one-program-per-device lock (pi/slam/single_owner.hpp): the first to take a device holds it, a second is refused with
// a reason that names who may be in the way and the way out, the lock is the device's and not the bus's (two devices on one bus are held
// side by side), it is the open's own (a second lock in the same process is refused as well, which is what two roverslam threads would
// be), it is released with the object, and it is dropped when the holder dies without releasing it.
//
// With `--dumps IMU_DUMP TOF_DUMP` (pi/test_dump_lock.sh, rover-bot#240 gap 11) it also runs the two bench tools against a held device:
// each is refused with exit 1 and the reason while its device is held, and passes the lock (to fail at the bus, a plain file not being an
// I2C device: imu_dump cannot open it, tof_dump's sensor never starts) while only the other device on its bus is held.
#include <sys/wait.h>
#include <unistd.h>

#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "single_owner.hpp"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s\n", what);
    ++failures;
  }
}

// Runs `argv` with stdout and stderr into one string; its exit status in *rc (-1: it did not exit).
std::string run(const char* const* argv, int* rc) {
  int out[2];
  if (pipe(out) != 0) {
    *rc = -1;
    return "";
  }
  const pid_t child = fork();
  if (child == 0) {
    dup2(out[1], 1);
    dup2(out[1], 2);
    close(out[0]);
    close(out[1]);
    execv(argv[0], const_cast<char* const*>(argv));
    _exit(127);
  }
  close(out[1]);
  std::string text;
  char buf[512];
  for (;;) {
    const ssize_t n = read(out[0], buf, sizeof buf);
    if (n <= 0) break;
    text.append(buf, static_cast<std::size_t>(n));
  }
  close(out[0]);
  int status = 0;
  waitpid(child, &status, 0);
  *rc = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
  return text;
}

void dumps_test(const char* path, const char* imu_dump, const char* tof_dump) {
  using rover::slam::DeviceLock;
  std::string err;
  int rc = 0;
  const char* imu_args[] = {imu_dump, "--dev", path, "--seconds", "1", nullptr};
  const char* tof_args[] = {tof_dump, "--dev", path, "--seconds", "1", "--give-up", "1", "--quiet", nullptr};
  {
    DeviceLock imu;  // roverslam's hold on the IMU (0x4B)
    check(imu.acquire(path, 0x4B, &err), "dumps: the IMU's device is taken");
    std::string out = run(imu_args, &rc);
    check(rc == 1, "dumps: imu_dump is refused (exit 1) while the IMU is held");
    check(out.find("in use by another program") != std::string::npos && out.find("0x4B") != std::string::npos,
          "dumps: and says the IMU's device is in use");
    out = run(tof_args, &rc);
    check(out.find("in use") == std::string::npos && rc != 1, "dumps: tof_dump passes the lock while only the IMU is held (another device on the bus)");
    check(rc == 3, "dumps: and its sensor never starts (a plain file is no I2C device: exit 3)");
  }
  {
    DeviceLock tof;  // roverslam's hold on the time-of-flight sensor (0x29)
    check(tof.acquire(path, 0x29, &err), "dumps: the time-of-flight sensor's device is taken");
    std::string out = run(tof_args, &rc);
    check(rc == 1, "dumps: tof_dump is refused (exit 1) while the sensor is held");
    check(out.find("in use by another program") != std::string::npos && out.find("0x29") != std::string::npos,
          "dumps: and says the sensor's device is in use");
    out = run(imu_args, &rc);
    check(out.find("in use") == std::string::npos && rc == 1 && out.find("cannot open") != std::string::npos,
          "dumps: imu_dump passes the lock while only the sensor is held");
  }
  {  // tof_dump --dev /dev/i2c-tof: a symlink, held by its node's name; and a name that is not there (no USB adapter)
    const std::string link = std::string(path) + ".link";
    const char* link_args[] = {tof_dump, "--dev", link.c_str(), "--seconds", "1", "--give-up", "1", "--quiet", nullptr};
    std::string out = run(link_args, &rc);
    check(rc == 1 && out.find(link + " is not there") != std::string::npos, "dumps: tof_dump on a name that is not there says so and ends (exit 1)");
    check(symlink(path, link.c_str()) == 0, "dumps: the symlink is made");
    DeviceLock tof;
    check(tof.acquire(path, 0x29, &err), "dumps: the sensor is taken by its node's name");
    out = run(link_args, &rc);
    check(rc == 1 && out.find("in use by another program") != std::string::npos, "dumps: tof_dump through the symlink is refused");
    tof.release();
    out = run(link_args, &rc);
    check(rc == 3, "dumps: and passes the lock once it is free (exit 3: no I2C device)");
    unlink(link.c_str());
  }
  // Nothing held: both pass the lock.
  std::string out = run(imu_args, &rc);
  check(out.find("in use") == std::string::npos, "dumps: imu_dump passes the lock when nothing holds it");
  out = run(tof_args, &rc);
  check(out.find("in use") == std::string::npos, "dumps: tof_dump passes the lock when nothing holds it");
}

}  // namespace

int main(int argc, char** argv) {
  using rover::slam::DeviceLock;
  const bool dumps = argc == 4 && std::strcmp(argv[1], "--dumps") == 0;
  if (argc != 1 && !dumps) {
    std::fputs("usage: test_single_owner [--dumps IMU_DUMP TOF_DUMP]\n", stderr);
    return 2;
  }
  // a file stands in for the device node (the lock does not care), under $TMPDIR (pi-test gives each test its own) or /tmp
  const char* base = std::getenv("TMPDIR");
  std::string tmpl = std::string(base != nullptr && *base != '\0' ? base : "/tmp") + "/test_single_owner.XXXXXX";
  char* path = tmpl.data();
  const int fd = mkstemp(path);
  if (fd < 0) {
    std::perror("mkstemp");
    return 1;
  }
  close(fd);

  std::string err;
  {
    DeviceLock a, b;
    check(a.acquire(path, 0x4B, &err), "the first lock is taken");
    check(a.held(), "and held");
    check(!b.acquire(path, 0x4B, &err), "a second lock on the same device is refused");
    check(!b.held(), "and not held");
    check(err.find("in use by another program") != std::string::npos, "the refusal says the device is in use");
    check(err.find("systemctl stop roverslam") != std::string::npos && err.find("imu_dump") != std::string::npos &&
              err.find("tof_dump") != std::string::npos,
          "and who may be in the way, and how to get the service out of the way");
    check(err.find("0x4B") != std::string::npos, "and which device");
    DeviceLock c;
    check(c.acquire(path, 0x29, &err), "another device on the same bus is taken beside it");
    a.release();
    check(b.acquire(path, 0x4B, &err), "the lock can be taken once it is released");
  }
  {
    DeviceLock c;
    check(c.acquire(path, 0x4B, &err), "the lock is free after the objects holding it are gone");
  }

  {  // a symlink to the node (udev's /dev/i2c-tof, rover-bot#143): the lock is the node's, by whichever name it was taken
    const std::string link = std::string(path) + ".link";
    if (symlink(path, link.c_str()) != 0) {
      std::perror("symlink");
      return 1;
    }
    DeviceLock by_link, by_node;
    check(by_link.acquire(link, 0x29, &err), "a device is taken through a symlink to its node");
    check(!by_node.acquire(path, 0x29, &err) && err.find("in use by another program") != std::string::npos, "and refused by the node's own name");
    check(by_node.acquire(path, 0x4B, &err), "the bus's other device is not");
    by_link.release();
    check(by_node.acquire(path, 0x29, &err) && !by_link.acquire(link, 0x29, &err) && err.find(link) != std::string::npos,
          "and the other way round, the refusal naming the symlink that was asked for");
    unlink(link.c_str());
  }

  DeviceLock d;
  check(!d.acquire((std::string(path) + ".no-such-device").c_str(), 0x4B, &err) && err.find("cannot open") != std::string::npos,
        "a device that cannot be opened is reported as that, not as in use");
  check(!d.acquire(path, 0x80, &err) && err.find("not a 7-bit") != std::string::npos, "an address past 7 bits is refused");

  // another process holds it and dies without releasing: the kernel drops the lock
  int ready[2];
  if (pipe(ready) != 0) return 1;
  const pid_t child = fork();
  if (child == 0) {
    DeviceLock held;
    const bool got = held.acquire(path, 0x4B, &err);
    const char c = got ? 'y' : 'n';
    (void)!write(ready[1], &c, 1);
    pause();  // until killed
    _exit(0);
  }
  char c = 0;
  (void)!read(ready[0], &c, 1);
  check(c == 'y', "a child process takes the lock");
  DeviceLock e;
  check(!e.acquire(path, 0x4B, &err), "the parent is refused while the child holds it");
  DeviceLock f;
  check(f.acquire(path, 0x29, &err), "but takes the bus's other device");
  f.release();
  kill(child, SIGKILL);
  int status = 0;
  waitpid(child, &status, 0);
  check(e.acquire(path, 0x4B, &err), "the lock is the parent's once the child has died, with no clean-up");
  e.release();

  if (dumps) dumps_test(path, argv[2], argv[3]);

  unlink(path);
  if (failures != 0) {
    std::fprintf(stderr, "test_single_owner: %d failure(s)\n", failures);
    return 1;
  }
  std::puts(dumps ? "test_single_owner --dumps: ok" : "test_single_owner: ok");
  return 0;
}
