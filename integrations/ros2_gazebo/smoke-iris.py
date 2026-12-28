#!/usr/bin/env python3
"""Launch a headless Iris session and run the Mission Planner integration test."""

import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

DIRECTORY = Path(__file__).resolve().parent
REPOSITORY = DIRECTORY.parents[1]
TEST_COMMAND = ["cargo", "test", "--locked", "-p", "missionplanner", "--test", "gazebo_iris"]


def stop(process):
    """Give ROS launch time to stop its children, then clean up the owned group."""
    if process.poll() is None:
        try:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=15)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            pass

    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    process.wait()


def main():
    launcher = DIRECTORY / "launch-iris.sh"
    if subprocess.run([launcher, "--headless", "--check"]).returncode != 0:
        return 1

    # Compile before starting the simulator so a build cannot delay the live test.
    build = subprocess.run([*TEST_COMMAND, "--no-run"], cwd=REPOSITORY)
    if build.returncode:
        return build.returncode

    session = Path(tempfile.mkdtemp(prefix="missionplanner-iris-smoke."))
    log_path = session / "launch.log"
    print(f"Simulation log: {log_path}", flush=True)
    env = {**os.environ, "TMPDIR": str(session)}
    env.setdefault("ROS_LOCALHOST_ONLY", "1")

    with log_path.open("w") as log:
        launch = subprocess.Popen(
            [launcher, "--headless"], env=env, stdout=log, stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL, start_new_session=True,
        )
        try:
            test = subprocess.Popen(
                [*TEST_COMMAND, "--", "--ignored", "--nocapture"],
                cwd=REPOSITORY, env=env, start_new_session=True,
            )
            try:
                while test.poll() is None:
                    if launch.poll() is not None:
                        print(f"Simulation exited with status {launch.returncode}. See {log_path}.")
                        return 1
                    time.sleep(0.1)
                if launch.poll() is not None:
                    print(f"Simulation exited with status {launch.returncode}. See {log_path}.")
                    return 1
                return test.returncode
            finally:
                stop(test)
        finally:
            stop(launch)


if __name__ == "__main__":
    raise SystemExit(main())
