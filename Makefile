# Short commands for the container. Run them on your Mac / PC, in this folder.
#   make up      start the container, then open http://127.0.0.1:6080/
#   make build   build the ROS 2 package inside the container
#   make view    model + sliders in RViz (no robot needed)
#   make fake    model moved by a fake robot (no robot needed)
#   make robot   model follows the real Coconut   (ROBOT=http://192.168.4.1)
#   make drive   sliders move the real Coconut    (ROBOT=http://192.168.4.1)
#   make test    run all tests inside the container
#   make down    stop the container

ROBOT ?= http://192.168.4.1
RUN = docker compose exec -u ubuntu coconut /ws/src/coconut_ros2/docker/ros.sh

.PHONY: up down build view fake robot drive test shell

up:
	docker compose up -d
	@echo "Desktop: http://127.0.0.1:6080/"

down:
	docker compose down

build:
	$(RUN) colcon build --symlink-install

view: build
	$(RUN) ros2 launch coconut_ros2 view.launch.py

fake: build
	$(RUN) ros2 launch coconut_ros2 bridge.launch.py fake:=true

robot: build
	$(RUN) ros2 launch coconut_ros2 bridge.launch.py robot_url:=$(ROBOT)

drive: build
	$(RUN) ros2 launch coconut_ros2 bridge.launch.py robot_url:=$(ROBOT) drive:=true

test: build
	$(RUN) python3 -m pytest src/coconut_ros2/test -q -p no:cacheprovider

shell:
	docker compose exec -u ubuntu coconut bash
