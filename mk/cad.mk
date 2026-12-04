# Printed parts. CAD_PY needs build123d, and mujoco for the renders.
.PHONY: imu-holder
imu-holder: ## build the IMU holder into build/cad and re-render docs/img/imu-holder*.png
	$(CAD_PY) cad/imu_holder.py --render

.PHONY: slice-imu-holder
slice-imu-holder: ## slice the IMU holder into build/gcode (OrcaSlicer, and the robot checkout's cad/slice.py)
	ROBOT_DIR=$(abspath $(dir $(CAD_PY))/../..) python3 cad/slice_part.py imu_holder
