# Notes for coding agents

## Docker: never leave root-owned files on the host

Containers run as root by default. Anything a root container writes to a host
bind mount ends up owned by root on the host: `__pycache__`, `.pytest_cache`,
colcon `build/` `install/` `log/`, logs, output dirs. A non-root user then
can't delete the worktree or scratch dir.

Use `.ci/docker/run.sh` for anything that mounts a source tree. It runs the
command as the owner of the tree (any UID), with passwordless sudo for
apt/rosdep, and `SRC=<dir>` points it at another tree such as a PR worktree.
See the header of `.ci/docker/run.sh` for usage.

If you run a container any other way:

- Never give a root container a writable bind mount. Mount `:ro` and work in
  dirs that exist only inside the container, or pass
  `--user "$(id -u):$(id -g)" -e HOME=/tmp`. The `ros:*` images have no
  matching user, so with `--user` apt/rosdep won't work.
- `docker exec` runs as the container's start user: root by default, and
  root for `run.sh` containers. Pass `-u "$(id -u):$(id -g)"`.
- `sudo` inside the container writes as root. Don't use it on mounted paths.
- Prefer one-shot `docker run --rm`. If you start a long-lived container,
  `docker rm -f` it when you're done.

Already stuck? Hand the files back without sudo:

```bash
docker run --rm -v "<dir>":/d alpine find /d -xdev -user 0 -exec chown -h "$(id -u):$(id -g)" {} +
```

## Testing

CI (`.github/workflows/tests.yaml`) mirrors the buildfarm devel job
(`Hdev__ros_amr_interop__ubuntu_jammy_amd64`): in `ros:humble-ros-base` it
builds every package and runs `colcon test`, which covers ament lint
(clang_format, flake8, pep257, copyright), the vda5050_connector pytest suite
and its C++ adapter gtests. Any failure fails the job. To run the same thing,
from the repo root:

```bash
.ci/docker/run.sh bash -c '
  sudo apt-get update -qq && rosdep update --rosdistro humble
  rosdep install -iy --rosdistro humble --from-paths src/ros_amr_interop \
    --skip-keys "rmf_fleet_adapter_python rmf_task_msgs rmf_traffic_ros2 rmf_visualization rmf_task_ros2"
  colcon build && source install/setup.bash
  colcon test; colcon test-result --verbose'
```

- rmf_inorbit_fleet_adapter has no tests and needs the RMF stack only at
  runtime, hence the skipped keys.
- Lint passes on `humble-devel`. A lint failure fails CI and makes the
  buildfarm devel job UNSTABLE.
- Fix C++ formatting with `ament_clang_format --reformat --config
  vda5050_connector/.clang-format <files>` inside `.ci/docker/run.sh`, so the
  clang-format version matches Humble's. A host clang-format of another
  version can disagree.
- Quick loop on the connector's Python: after building, `python3 -m pytest -q
  src/ros_amr_interop/vda5050_connector/test` takes seconds.
- The other CI gate is pre-commit: `pre-commit run --files <changed files>`.

## Pull requests

- CI doesn't run on PRs from forks until a maintainer approves the workflow
  run. No checks doesn't mean the checks passed.

## Releasing

- Releases go through bloom into `inorbit-ai/ros_amr_interop-release`.
  `rmf_inorbit_fleet_adapter` is not released for humble (`humble.ignored` on
  the release repo's `master`).
- `bloom-release` prompts need a real TTY. A human runs it in their own
  terminal, so the GitHub token never passes through the agent.
