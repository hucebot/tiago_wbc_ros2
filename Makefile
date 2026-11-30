.PHONY: tiago tiago-pro tiago-robot tiago-pro-robot sim-robot robot-deploy robot-check robot-start robot-stop robot-logs robot-status require-robot-ip dev dev-robot shell deploy down xhost build-deploy build-dev benchmark

# Optional .env with your robot settings (ROBOT_IP, ROBOT_USER, ROS_DOMAIN_ID): see .env.template.
-include .env
export

TAG ?= latest
IMAGE_NAME = tiago_wbc_ros2:$(TAG)

# Image for the dev shell: the dependency layer only (ROS + robot descriptions +
# OpenSoT from pip), with ./src bind-mounted. Build it once with `make build-dev`.
DEV_IMAGE ?= tiago_wbc_ros2:dev
ROBOT_MODEL ?= pro

# Grants Docker access to your local X11 display for RViz
xhost:
	@xhost +local:docker > /dev/null 2>&1 || true

# ---------------------------------------------------------
# BUILD (local only; nothing is pulled from or pushed to a registry)
# ---------------------------------------------------------

# Deploy image: dependencies + tiago_control_node baked in (target `dep`).
build-deploy:
	@echo "Building deploy image: $(IMAGE_NAME)"
	docker build --target dep -t $(IMAGE_NAME) -f .ci/Dockerfile .

# Dev image: dependencies only (target `ros_layer`); `make dev` mounts ./src into it.
build-dev:
	@echo "Building dev image: $(DEV_IMAGE)"
	docker build --target ros_layer -t $(DEV_IMAGE) -f .ci/Dockerfile .

# ---------------------------------------------------------
# DEVELOPMENT: dev image + live-mounted ./src, no compose.
# Inside the shell:
#   colcon build --packages-select tiago_control_node && source install/setup.bash
#   ros2 launch tiago_control_node bringup.launch.py robot_model:=$ROBOT_MODEL
# ---------------------------------------------------------
# `make dev` is local; `make dev-robot` passes ROBOT_IP so the shell talks to the robot.
DEV_ROBOT_IP ?=
dev: xhost
	@docker image inspect $(DEV_IMAGE) > /dev/null 2>&1 || { echo "$(DEV_IMAGE) not found: run 'make build-dev' first"; exit 1; }
	docker run --rm -it \
		--name opensot_dev_instance \
		--network host --ipc host --pid host --privileged \
		-e DISPLAY=$(DISPLAY) \
		-e ROBOT_IP=$(DEV_ROBOT_IP) \
		-e ROS_DOMAIN_ID=$(or $(ROS_DOMAIN_ID),2) \
		-e DDS_IFACE=$(DDS_IFACE) -e DDS_PEERS=$(DDS_PEERS) \
		-e ROBOT_MODEL=$(ROBOT_MODEL) \
		-v /tmp/.X11-unix:/tmp/.X11-unix:rw \
		-v $(CURDIR)/configs:/home/configs:ro \
		-v $(CURDIR)/src:/home/wbc_ws/src \
		$(DEV_IMAGE) bash

dev-robot: require-robot-ip
	$(MAKE) dev DEV_ROBOT_IP=$(ROBOT_IP)

# ---------------------------------------------------------
# RUN from the deploy image (no code mounts)
#   tiago-pro / tiago               local only: loopback DDS, nothing leaves this PC
#   tiago-pro-robot / tiago-robot   talk to the robot at ROBOT_IP (.env or command line)
# ---------------------------------------------------------

# TIAGo++ (the original dual-arm TIAGo)
tiago: xhost
	ROBOT_IP= ROBOT_MODEL=dual docker compose up opensot_deploy

# TIAGo Pro
tiago-pro: xhost
	ROBOT_IP= ROBOT_MODEL=pro docker compose up opensot_deploy

tiago-robot: xhost require-robot-ip
	ROBOT_MODEL=dual docker compose up opensot_deploy

tiago-pro-robot: xhost require-robot-ip
	ROBOT_MODEL=pro docker compose up opensot_deploy

# The whole chain without hardware: solver + RViz + ros_control_bridge + a fake robot
# (local only). Enable the bridge like on the robot:
#   make shell SHELL_CONTAINER=opensot_sim_instance
#   ros2 service call /ros_control_bridge/send_commands std_srvs/srv/SetBool "{data: true}"
sim-robot: xhost
	ROBOT_IP= docker compose run --rm --name opensot_sim_instance opensot_deploy \
		ros2 launch tiago_control_node sim_robot.launch.py robot_model:=$(ROBOT_MODEL)

# Local run of ROBOT_MODEL (default pro).
deploy: xhost
	ROBOT_IP= docker compose up opensot_deploy

require-robot-ip:
	@test -n "$(ROBOT_IP)" || { echo "ROBOT_IP is not set: add it to .env (see .env.template) or run 'make $(MAKECMDGOALS) ROBOT_IP=10.68.0.1'"; exit 1; }
	@echo "Robot mode: ROBOT_IP=$(ROBOT_IP) ROS_DOMAIN_ID=$(or $(ROS_DOMAIN_ID),2)"

# ---------------------------------------------------------
# ROBOT: ros_control_bridge on the robot (ssh to ROBOT_USER@ROBOT_IP, see .env.template)
#   robot-deploy  copy the bridge + scripts      robot-check  preflight on the robot
#   robot-start   start it (sending OFF)        robot-stop   stop it
#   robot-logs    follow its log                robot-status running?
# ---------------------------------------------------------
robot-deploy robot-check robot-start robot-stop robot-logs robot-status: require-robot-ip
	deploy/deploy_robot.sh $(@:robot-%=%)

# ---------------------------------------------------------
# UTILS
# ---------------------------------------------------------

# QP timing benchmark (see benchmark/README.md).
benchmark:
	benchmark/run_benchmark.sh && benchmark/analyze.sh

# Extra shell in the running container. `docker exec` skips the image entrypoint
# (so no CYCLONEDDS_URI, no sourced workspaces) -- re-run it here so the shell
# has the exact same ROS env as the launched process.
#   make shell                              -> deploy container
#   make shell SHELL_CONTAINER=opensot_dev_instance
SHELL_CONTAINER ?= opensot_deploy_instance
shell:
	docker exec -it $(SHELL_CONTAINER) /entrypoint.sh bash

# Stops and removes the deploy container and its network
down:
	docker compose down
