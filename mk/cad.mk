# Printed parts. CAD_PY needs build123d, and mujoco for the renders.
.PHONY: imu-holder
imu-holder: ## build the IMU holder into build/cad and re-render docs/img/imu-holder*.png
	$(CAD_PY) cad/imu_holder.py --render
