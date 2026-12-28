##@ On the Pi: these act on PI_HOST over ssh; the sources are copied to ~/PI_DIR first
.PHONY: sync deploy deploy-dry-run deployed pull-maps pi-remove-build-tools board-reset board-clock board-imu board-tof board-journal imu-dump tof-dump hw-check drive-check firmware firmware-deps fw-send upload

# By checksum, without the times: a file whose content changed lands newer than the last build on
# the Pi, whatever its time here, and an unchanged one keeps its time, so nothing rebuilds.
PI_RSYNC := rsync -rlpc --delete --exclude __pycache__

sync:
	$(PI_RSYNC) --exclude /pi/rover --exclude /pi/rovercam --exclude /pi/imu/imu_dump pi firmware $(PI_HOST):$(PI_DIR)/

# The Pi compiles nothing (#56): pi/deploy-send.sh builds the programs here in the cross image
# (cross.sh verify, then cross.sh build with check-binaries.sh), sends them with the manifest of the
# commits and sha256 sums they were built from, and runs pi/deploy.sh there, which installs what differs.
# The manifest says whether the sources differed from their commits: this repo's pi/, firmware/ and
# robo/, robo-control's core/ and schemas/; a dirty tree is refused unless ALLOW_DIRTY=1.
ALLOW_DIRTY ?= 0
DEPLOY_ENV = PI_HOST=$(PI_HOST) PI_DIR=$(PI_DIR) PI_PREFIX=$(PI_PREFIX) PI_CONF=$(PI_CONF) PI_OPENCV=$(PI_OPENCV) \
  ROBO_CONTROL_DIR=$(ROBO_CONTROL_DIR) ALLOW_DIRTY=$(ALLOW_DIRTY)

deploy: ## cross-build rover, rovercam, imu_dump, roverd and roverslam here (verified image, checked binaries), send them with their manifest to PI_HOST, which installs what differs and restarts what changed; nothing is compiled on the Pi (ALLOW_DIRTY=1: allow a dirty tree)
	$(DEPLOY_ENV) sh pi/deploy-send.sh

deploy-dry-run: ## print what `make deploy` would run, run nothing (no docker, no rsync, no ssh)
	DEPLOY_DRY_RUN=1 $(DEPLOY_ENV) sh pi/deploy-send.sh

pull-maps: ## copy roverslam's saved maps from PI_HOST (/var/lib/rover/maps) to ~/rover-data/maps/<map_id>/ with rsync over ssh, newest KEEP (default 20) revisions each (MAP_ID=x: one map; tools/pull_maps.sh)
	@sh tools/pull_maps.sh $(PI_HOST):/var/lib/rover/maps

deployed: ## what PI_HOST runs: each program's commit and whether the installed file matches the manifest, how /etc/rover.conf differs from the shipped settings copy, the image, the record, roverd's version and arguments, the firmware's hello, the services (roverd, rovercam, roverslam with its restarts and last journal lines), the clock, the journal kept across power cycles
	@ssh $(PI_HOST) 'PREFIX=$(PI_PREFIX) sh -s' < pi/deployed.sh || true
	@ssh $(PI_HOST) 'cat $(PI_PREFIX)/share/rover/deployed.json 2>/dev/null || echo "no deployed record"; \
	  $(PI_PREFIX)/bin/roverd --version; \
	  echo "running: $$(ps -o args= -C roverd)"; \
	  echo "running: $$(ps -o args= -C roverslam)"; \
	  echo "imu_dump: $$([ -x $(PI_PREFIX)/bin/imu_dump ] && echo installed || echo "not installed (make deploy)")"; \
	  echo "tof_dump: $$([ -x $(PI_PREFIX)/bin/tof_dump ] && echo installed || echo "not installed (make deploy)")"; \
	  echo "roverslam: $$([ -x $(PI_PREFIX)/bin/roverslam ] && $(PI_PREFIX)/bin/roverslam --version || echo "not installed (make deploy)")"; \
	  echo "firmware: $$(journalctl -u roverd --no-pager -o cat | grep "FIRMWARE_HELLO" | tail -1)"; \
	  for s in roverd rovercam roverslam; do \
	    echo "$$s: $$(systemctl is-active $$s), $$(systemctl is-enabled $$s), since $$(systemctl show -P ActiveEnterTimestamp $$s)"; \
	  done; \
	  echo "roverslam: restarted $$(systemctl show -P NRestarts roverslam) time(s) since it started; last words: $$(journalctl -u roverslam --no-pager -o cat -n 2 | tr "\n" " ")"; \
	  echo "clock: synchronised $$(timedatectl show -P NTPSynchronized), server $$(timedatectl show-timesync -P ServerName 2>/dev/null)"'
	@ssh $(PI_HOST) 'sh -s -- --check' < pi/board-reset.sh || true
	@ssh $(PI_HOST) 'sh -s -- --check' < pi/board-clock.sh || true
	@ssh $(PI_HOST) 'sh -s -- --check' < pi/board-imu.sh || true
	@ssh $(PI_HOST) 'sh -s -- --check' < pi/board-tof.sh || true
	@ssh $(PI_HOST) 'sh -s -- --check' < pi/board-journal.sh || true
	@ssh $(PI_HOST) 'if [ -r $(PI_OPENCV)/rover-build/manifest ]; then sed "s/^/opencv: /" $(PI_OPENCV)/rover-build/manifest; else echo "opencv: no Pi-built OpenCV tree (programs link OpenCV statically)"; fi'

pi-remove-build-tools: ## on PI_HOST, a DRY RUN that prints what removing this project's build dependencies (cmake, protobuf-compiler, the -dev packages, Debian's OpenCV 4.10) would do; the OS image's own toolchain stays (ARGS=--apply does it: marks what the programs need manual, simulates, refuses on anything off its allow-list or of the OS image, removes, re-checks; the Pi-built /opt/rover/opencv-5.1.0 is removed by make deploy, not here)
	ssh $(PI_HOST) 'sh -s -- $(ARGS)' < pi/remove-build-tools.sh

board-reset: ## the ATmega's reset line (GPIO18, header pin 12) on PI_HOST: hold it output high for every boot and now, and report (ARGS=--check: report only)
	ssh $(PI_HOST) sh -s -- $(ARGS) < pi/board-reset.sh

board-clock: ## the aLaMode's battery-backed clock on PI_HOST: set it up and report (ARGS=--check: report only)
	ssh $(PI_HOST) sh -s -- $(ARGS) < pi/board-clock.sh

board-imu: ## the rover's IMU (a BNO085, on its own software I2C bus 3, GPIO4 and GPIO17) on PI_HOST: set up its bus and i2c-dev for every boot and now, and report (ARGS=--check: report only)
	ssh $(PI_HOST) sh -s -- $(ARGS) < pi/board-imu.sh

board-tof: ## look for the rover's time-of-flight sensor (a VL53L8CX at 0x29 on the bus slam_tof_dev names: the IMU's bus 3 by default) on PI_HOST and report; it changes nothing, and no sensor fitted is not an error
	ssh $(PI_HOST) sh -s -- $(ARGS) < pi/board-tof.sh

board-journal: ## the Pi's journal kept on the SD card across power cycles on PI_HOST (a journald drop-in with limits that protect the card): set it up and report (ARGS=--check: report only)
	ssh $(PI_HOST) sh -s -- $(ARGS) < pi/board-journal.sh

imu-dump: ## run imu_dump on PI_HOST (ARGS: its options, e.g. ARGS="--seconds 10 --stats --quiet"; reads /dev/i2c-3 unless ARGS has --dev); it only reads the IMU; installed by make deploy
	ssh $(PI_HOST) '[ -x $(PI_PREFIX)/bin/imu_dump ] || { echo "imu-dump: $(PI_PREFIX)/bin/imu_dump is not installed on $(PI_HOST): make deploy"; exit 1; }; $(PI_PREFIX)/bin/imu_dump $(ARGS)'

tof-dump: ## run tof_dump on PI_HOST (ARGS: its options, e.g. ARGS="--seconds 60 --stats --quiet"; reads /dev/i2c-3 at 0x29); it starts the sensor (the firmware goes over the bus first: seconds) and only reads it; installed by make deploy; stop roverslam first if it holds the IMU's bus at a rate you are measuring (docs/2026-12-09-tof-pi-side.md)
	ssh $(PI_HOST) '[ -x $(PI_PREFIX)/bin/tof_dump ] || { echo "tof-dump: $(PI_PREFIX)/bin/tof_dump is not installed on $(PI_HOST): make deploy"; exit 1; }; $(PI_PREFIX)/bin/tof_dump $(ARGS)'

# Against the real rover on the default bus namespace. It moves the pan; it refuses to send motion
# unless the firmware reports LOW_PACK (the drive motors unpowered).
hw-check: ## the on-hardware command-path check; motors must be unpowered (tools/hw_check.py, ARGS: its options)
	PYTHONPATH=$(abspath $(ROBO_CONTROL_DIR)):$(abspath $(ROBO_CONTROL_DIR))/build/gen/py \
	  $(PY) tools/hw_check.py $(ARGS)

# Against the real rover on the default bus namespace. It turns the wheels: ARGS must include
# --wheels-up (the wheels off the ground, a person watching them), or it sends nothing.
drive-check: ## the powered drive check; wheels off the ground, motors powered (tools/drive_check.py, ARGS=--wheels-up ...)
	PYTHONPATH=$(abspath $(ROBO_CONTROL_DIR)):$(abspath $(ROBO_CONTROL_DIR))/build/gen/py \
	  $(PY) tools/drive_check.py $(ARGS)

firmware: sync ## compile firmware/rover on PI_HOST into ~/rover-cam/build/firmware
	ssh $(PI_HOST) 'arduino-cli compile --fqbn $(FQBN) --output-dir $(FW_BUILD) $(PI_DIR)/firmware/rover'

firmware-deps: ## install arduino-cli, the AVR core, AFMotor and Servo on PI_HOST
	ssh $(PI_HOST) 'command -v arduino-cli >/dev/null || { curl -fsSL $(CLI_URL) | tar -xz -C /tmp arduino-cli && sudo install -m 755 /tmp/arduino-cli /usr/local/bin/; }'
	ssh $(PI_HOST) 'arduino-cli core update-index && arduino-cli core install arduino:avr && arduino-cli lib install "Adafruit Motor Shield library" Servo'

# The hex compiled here, without network (FW_OFFLINE: the reviewed install on the lab server must
# never fetch anything, #24), then sent to where `firmware` would have left it on the Pi.
fw-send:
	$(FW_OFFLINE) $(MAKE) --no-print-directory sketch-compile
	ssh $(PI_HOST) mkdir -p $(FW_BUILD)
	scp -q build/firmware/rover.ino.hex $(PI_HOST):$(FW_BUILD)/rover.ino.hex

upload: $(if $(filter 1,$(FW_HERE)),fw-send,firmware) ## compile (here with FW_HERE=1, else on PI_HOST), then flash the aLaMode from PI_HOST; roverd, which shares the port, is stopped meanwhile
	ssh $(PI_HOST) 'a=$$(systemctl is-active roverd); [ "$$a" != active ] || sudo systemctl stop roverd; \
	  SERIAL=$(PI_SERIAL) sh -s $(FW_BUILD)/rover.ino.hex; st=$$?; \
	  [ "$$a" != active ] || sudo systemctl start roverd; exit $$st' < pi/flash-alamode.sh
