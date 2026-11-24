# Sensitivity of the measured parking launch

We rechecked the two same-geometry v59 pairs and the first start in each of the three later paired slots. These are the same five physical pairs reported in the two launch studies. The question was whether the earlier motion with preload depended on taking the first frame at exactly 5 mm.

For each pair, MATLAB projected the same archived optical positions along the lane and evaluated 3, 5, 8 and 10 mm of forward displacement. It scored the first crossing with one detection and with two consecutive detections no more than 100 ms apart. Each campaign kept its original stationary reference window. The original 5 mm times reproduced. We then shifted each arm’s selected timestamp independently by -35, 0 and +35 ms. The shifts test how the result changes under those timing assumptions.

Preload reached the optical threshold sooner in all **360 comparisons** of the five pairs and settings. The smallest saving without shifts was **299 ms**, or **229 ms** with the shifts. The cases share images and runs, so this is a robustness check, with five measured pairs as the experimental denominator. The comparison covers the start transient. In the later campaign, five of eight total attempts completed the full parking-and-return cycle. The two later baseline repeats remain in the [transfer study](../launch-transfer/README.md).

## Reproduction

From the model directory, run `runRecordedStudies("parking-launch")` in MATLAB R2026b. The results include the exact pair IDs, both nominal launch times and all optical criteria.

[Numerical results](sensitivity.json) · [MATLAB source](src/runParkingLaunchSensitivity.m) · [v59 optical fixture](../launch/data/launch-fixture.json) · [Later optical fixture](../launch-transfer/data/transfer-fixture.json)
