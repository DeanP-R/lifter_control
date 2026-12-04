# Lead screw operator client

Start the bridge explicitly with `ros2 launch lifter_control lead_screw.launch.py port:=DEVICE`.

Use `ros2 run lifter_control lifterctl home` and independently verify the upper-stop reference and backoff. Only then issue `ros2 run lifter_control lifterctl confirm SEQUENCE`. The service continues to maintain the firmware link lease between these invocations. Use `lifterctl stop` to cancel an operation. Use the `lifter/events` and `lifter/telemetry` topics to observe ongoing tracking. A successful `track` command means firmware accepted the start, and convergence is evaluated by firmware during operation.

The production gate settings permit supervised HOME and prevent ordinary moves and tracking. The virtual test's tracking profile is built by the firmware tooling into an isolated host executable with a temporary configuration. It cannot flash a Nano. To reproduce from the firmware checkout at `298e683`:

```bash
bash test/build-virtual-lifter.sh /tmp/plant-default default
bash test/build-virtual-lifter.sh /tmp/plant-tracking tracking
```

With ROS Humble and the standalone overlay sourced:

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=188 python3 src/lifter_control/test/pty_ros.py /tmp/plant-default /tmp/plant-tracking
```
