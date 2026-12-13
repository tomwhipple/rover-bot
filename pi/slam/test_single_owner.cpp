// Host test of the IMU's single owner (pi/slam/single_owner.hpp): the first process to take the device
// holds it, a second is refused with a reason that names the way out, the lock is the process's own (a
// second open in the same process is refused as well, which is what two roverslam threads would be), it is
// released with the object, and it is dropped when the holder dies without releasing it.
#include <sys/wait.h>
#include <unistd.h>

#include <csignal>
#include <cstdio>
#include <cstdlib>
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

}  // namespace

int main() {
  using rover::slam::DeviceLock;
  // a file stands in for the device node (flock does not care), under $TMPDIR (pi-test gives each test its own) or /tmp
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
    check(a.acquire(path, &err), "the first lock is taken");
    check(!b.acquire(path, &err), "a second lock on the same device is refused");
    check(err.find("in use by another roverslam") != std::string::npos, "the refusal says who is in the way");
    check(err.find("systemctl stop roverslam") != std::string::npos, "and how to get out of the way");
    a.release();
    check(b.acquire(path, &err), "the lock can be taken once it is released");
  }
  {
    DeviceLock c;
    check(c.acquire(path, &err), "the lock is free after the objects holding it are gone");
  }

  DeviceLock d;
  check(!d.acquire((std::string(path) + ".no-such-device").c_str(), &err) && err.find("cannot open") != std::string::npos,
        "a device that cannot be opened is reported as that, not as in use");

  // another process holds it and dies without releasing: the kernel drops the lock
  int ready[2];
  if (pipe(ready) != 0) return 1;
  const pid_t child = fork();
  if (child == 0) {
    DeviceLock held;
    const bool got = held.acquire(path, &err);
    const char c = got ? 'y' : 'n';
    (void)!write(ready[1], &c, 1);
    pause();  // until killed
    _exit(0);
  }
  char c = 0;
  (void)!read(ready[0], &c, 1);
  check(c == 'y', "a child process takes the lock");
  DeviceLock e;
  check(!e.acquire(path, &err), "the parent is refused while the child holds it");
  kill(child, SIGKILL);
  int status = 0;
  waitpid(child, &status, 0);
  check(e.acquire(path, &err), "the lock is the parent's once the child has died, with no clean-up");

  e.release();
  unlink(path);
  if (failures != 0) {
    std::fprintf(stderr, "test_single_owner: %d failure(s)\n", failures);
    return 1;
  }
  std::puts("test_single_owner: ok");
  return 0;
}
