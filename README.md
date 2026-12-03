# Teknic Motor Controller

ROS 2 migration of the original ROS1 Trash Bot project. The package is a
child of the ROS2 Cookiecutter; the immutable parent revision is recorded
in docs/cookiecutter_input.json.

## Build and test

Source ROS 2 Jazzy and install the dependencies declared in the package
manifest. From the workspace root:

```bash
make colcon-build
make test
source install/setup.bash
ros2 launch teknic_motor_controller trash_bot_motor_controller.launch.py
```

The migrated node declares the original motor and vehicle parameters and logs
received Twist messages on its private cmd_vel topic. It does not open motor
ports or send motor commands. The original ROS1 node also only logged commands.
Do not use this as a hardware safety controller.

The original configuration files are preserved under the package config
directory. The ROS2 launch uses the combined controller.yaml file, with
the same values in ROS2 parameter format. Change that file when running ROS2.

## Legacy source

Original ROS1 build files, launch files and node are retained in docs/legacy.
The Teknic SDK, examples, experimental differential drive implementation and
documentation remain available. SDK examples are build targets only; CI never
executes them or connects to hardware. The experimental drive implementation
was not built by the original controller and remains outside the active target.

The project's original first-party controller code is licensed under
[GPL-3.0-or-later](LICENSE.md). Bundled vendor SDK source, manuals, examples,
third-party libraries and historical contributions are excluded from this
new license grant; their existing terms remain applicable. See
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). No hardware operation or
physical safety validation is claimed.

The legacy Linux SDK required two null-pointer comparison corrections for C++17 and bounded error-message resource path construction. Only lnkAccessLinux.cpp differs from the original vendor source. All vendor copyright notices are unchanged. Hardware use has not been validated.
