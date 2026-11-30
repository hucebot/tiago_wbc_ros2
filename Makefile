.PHONY: tiago tiago-pro dev shell deploy down xhost build-deploy push-deploy build-pip tiago-pro-pip tiago-pip dev-pip benchmark

# Extract variables from .env file
include .env
export

TAG ?= latest
IMAGE_NAME = tiago_wbc_ros2:$(TAG)

# Image used for the dev shell. Defaults to the prebuilt base so `make dev`
# works straight after a clone; override with `make dev DEV_IMAGE=...` to use a
# locally built image instead.
DEV_IMAGE ?= dtotsila/tiago_wbc_ros2
DDS_ENV ?= local
ROBOT_MODEL ?= pro

# Grants Docker access to your local X11 display for RViz
xhost:
	@xhost +local:docker > /dev/null 2>&1 || true

# ---------------------------------------------------------
# DEVELOPMENT: prebuilt image + live-mounted ./src, no compose, no image build.
# Inside the shell:
#   colcon build --packages-select tiago_control_node && source install/setup.bash
#   ros2 launch tiago_control_node bringup.launch.py robot_model:=$ROBOT_MODEL
# ---------------------------------------------------------
dev: xhost
	docker run --rm -it \
		--name opensot_dev_instance \
		--network host --ipc host --pid host --privileged \
		-e DISPLAY=$(DISPLAY) \
		-e ROS_DOMAIN_ID=2 \
		-e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
		-e DDS_ENV=$(DDS_ENV) \
		-e ROBOT_MODEL=$(ROBOT_MODEL) \
		-v /tmp/.X11-unix:/tmp/.X11-unix:rw \
		-v $(CURDIR)/configs:/home/configs:ro \
		-v $(CURDIR)/src:/home/forest_ws/src \
		$(DEV_IMAGE) bash

# ---------------------------------------------------------
# DEPLOYMENT (Immutable production image, no code mounts)
# ---------------------------------------------------------

# Run the demo for the original TIAGo (dual arms)
tiago: xhost
	ROBOT_MODEL=dual docker compose up opensot_deploy

# Run the demo for TIAGo Pro
tiago-pro: xhost
	ROBOT_MODEL=pro docker compose up opensot_deploy

# Same as `tiago-pro`; honours ROBOT_MODEL if you export it yourself.
deploy: xhost
	docker compose up opensot_deploy

# Builds the production image (targets 'dep' stage in Dockerfile)
build-deploy:
	@echo "Building production image: $(IMAGE_NAME)"
	docker build --target dep -t $(IMAGE_NAME) -f .ci/Dockerfile .

# ---------------------------------------------------------
# PIP VARIANT: OpenSoT from PyPI (pip install pyopensot) instead of the
# source-built base image. Same ./src, same launch. See .ci/Dockerfile.pip.
# ---------------------------------------------------------
PIP_IMAGE = tiago_wbc_ros2:pip

build-pip:
	@echo "Building pip-OpenSoT image: $(PIP_IMAGE)"
	docker build --target dep -t $(PIP_IMAGE) -f .ci/Dockerfile.pip .

tiago-pro-pip: xhost
	TAG=pip ROBOT_MODEL=pro docker compose up opensot_deploy

tiago-pip: xhost
	TAG=pip ROBOT_MODEL=dual docker compose up opensot_deploy

dev-pip:
	$(MAKE) dev DEV_IMAGE=$(PIP_IMAGE)

# Source-built vs pip OpenSoT QP benchmark (needs both images built).
benchmark:
	benchmark/run_benchmark.sh && benchmark/analyze.sh

# Pushes the production image to the registry
push-deploy:
	@echo "Pushing production image: $(IMAGE_NAME)"
	docker push $(IMAGE_NAME)

# ---------------------------------------------------------
# UTILS
# ---------------------------------------------------------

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
