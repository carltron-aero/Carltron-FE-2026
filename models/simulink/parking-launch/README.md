# Parking launch from rest

We fitted a motor duty threshold from native odometry and completed PWM writes, then used separate Optical Motion Tracking observations to check when the robot first moved 5 mm. The [paired launch study](launch/) shows the physical comparison. The [deployment check](launch-deployment/) reconstructs the first applied PWM update on each of 12 later driven approaches.

In a later campaign the baseline slew rate changed during a start. The [transfer study](launch-transfer/) and [editable duty-ramp model](launch-simulink/) show when the earlier threshold prediction still applied. A [motion-gate replay](launch-gate/) explains a case where the car entered speed regulation earlier than the threshold model expected. The [optical sensitivity check](launch-sensitivity/) tests the motion criterion and reference timing on the five matched pairs.

[Run the studies](../REPRODUCE.md) · [Continue to the lane controller](../parking-control/)
