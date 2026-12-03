# RX200 hardware driver for Project 3 -- development tool, not a submission.
#
# Nothing here is built or installed: the driver is pure Python 3 standard
# library. These targets are just the commands you would otherwise have to
# remember.

PYTHON ?= python3
SERIAL_PORT ?=
BAUD ?= 1000000
PORT_FLAG := $(if $(SERIAL_PORT),--serial-port $(SERIAL_PORT),)

.PHONY: help scan teach dry-run drive monitor compare test check latency dist clean

# Package this folder for students. Run from rx200_driver/; the zip lands in
# the parent directory with everything under an `rx200_driver/` prefix, so it
# unzips into a folder rather than scattering files.
# Tests first, then clean, THEN zip. Order matters: running the tests creates
# __pycache__ directories, so cleaning beforehand would not help, and zip's
# wildcard -x patterns do not reliably exclude them. Cleaning immediately
# before the zip means there is simply nothing unwanted left to exclude.
dist: test
	@$(MAKE) --no-print-directory clean
	@cd .. && rm -f rx200_driver.zip && \
	 zip -r -q rx200_driver.zip rx200_driver -x 'rx200_driver/.gitignore' && \
	 echo "built $$(pwd)/rx200_driver.zip" && \
	 if unzip -l rx200_driver.zip | grep -qE '__pycache__|\.pyc'; then \
	   echo "ERROR: the zip contains Python caches" >&2; exit 1; \
	 fi && \
	 echo "$$(unzip -l rx200_driver.zip | tail -1), no caches"

help:
	@echo "RX200 driver for Project 3 (no ROS 2 required)"
	@echo
	@echo "  make scan       ping the servo bus and print what is on it (read-only)"
	@echo "  make teach      hand-guide the arm; it publishes /joint_states to your"
	@echo "                  runtime, so plain 'make run' is enough (read-only on the arm)"
	@echo "  make dry-run    connect to your runtime and the arm, command nothing"
	@echo "  make arm        run your FSM choreography on the real arm (closed loop)"
	@echo "  make drive      mirror the runtime's /joint_states onto the arm ('make demo')"
	@echo "  make monitor    print the arm's measured joint positions (read-only)"
	@echo "  make compare    measured positions next to the runtime's /joint_states"
	@echo "  make test       run the unit tests (no hardware needed)"
	@echo "  make check      tests plus a syntax/import check of every module"
	@echo "  make latency    show the FTDI latency timer and how to lower it"
	@echo
	@echo "Variables: SERIAL_PORT=/dev/ttyUSB0  BAUD=1000000  PYTHON=python3"
	@echo
	@echo "Start your Project 3 submission first, in another terminal."
	@echo "Only 'make drive' can move the arm; always 'make dry-run' before it."
	@echo "Never run 'make teach' and 'make drive' at once: both own /joint_states."

teach:
	$(PYTHON) tools/teach.py $(PORT_FLAG) --baud $(BAUD) --verbose

scan:
	$(PYTHON) tools/scan.py $(PORT_FLAG) --baud $(BAUD) --try-bauds

dry-run:
	$(PYTHON) tools/drive.py $(PORT_FLAG) --baud $(BAUD) --dry-run --verbose

# Deliberately requires --enable-torque to be typed out: this is the target
# that makes a real arm move.
drive:
	$(PYTHON) tools/drive.py $(PORT_FLAG) --baud $(BAUD) --enable-torque --verbose

# The one command for running a choreography on the real arm. Closed loop:
# setpoints come from your finite_state_machine on /joint_trajectory, and the
# measured arm goes back out on /joint_states, so the FSM waits for the real
# arm instead of for the simulation.
#
# Your runtime must NOT be running joint_state_publisher: this replaces it.
# See "Running a choreography on the arm" in README.md.
arm:
	$(PYTHON) tools/drive.py $(PORT_FLAG) --baud $(BAUD) \
	  --enable-torque --source trajectory --verbose

monitor:
	$(PYTHON) tools/monitor.py $(PORT_FLAG) --baud $(BAUD)

compare:
	$(PYTHON) tools/monitor.py $(PORT_FLAG) --baud $(BAUD) --compare

test:
	$(PYTHON) -I -m unittest discover -s tests -v

check: test
	$(PYTHON) -m compileall -q rx200_driver tools
	@echo "every module imports and compiles"

latency:
	@$(PYTHON) -c "import sys; sys.path.insert(0,'.'); \
	from rx200_driver.dxl.serial_port import find_port, latency_timer_path, read_latency_timer; \
	p = find_port($(if $(SERIAL_PORT),'$(SERIAL_PORT)',None)); \
	print('port', p, 'latency_timer', read_latency_timer(p), 'ms'); \
	print('to lower it: echo 1 | sudo tee', latency_timer_path(p))"

clean:
	find . -name '__pycache__' -type d -prune -exec rm -rf {} +
	find . -name '*.pyc' -delete
