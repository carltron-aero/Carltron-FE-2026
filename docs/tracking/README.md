# 5. Optical Motion Tracking

[Engineering journal · Contents](../../README.md#journal-contents)

When the car runs wide, the first question is whether it steered away from the planned route or misjudged where it was. The onboard map cannot answer that on its own. The steering controller and the line on the map both use the same estimate. We built Optical Motion Tracking to measure the car from outside, using two cameras and reference markers fixed to the field. This lets us compare the path we planned, the path the robot estimated and the path the cameras observed, all in field coordinates.

We compare all three at the midpoint of the rear axle, the reference used by the planner. The marker is mounted farther back so it is easy to remove and can be seen from above the car. On a turn its centre follows a different curve from the axle. We need the marker's heading as well as its position to carry the measurement forward to the right point on the car.

## Camera setup

To cover the field at useful resolution within the available mounting height, we used two oblique views from our Logitech PTZ Pro 2 cameras. Each covered roughly half the mat with an overlap wide enough to see shared reference tags. We captured uncropped 1920 × 1080 images at a nominal 30 frames/s. Later we widened one view to cover the full mat and registered that view separately.

The cameras sit at different heights and angles. By fitting one image-to-field map for each camera, we can use the same coordinates without building two identical mounts. We fix the zoom and focus for a measurement and use short, manually set exposure to keep the moving marker edges sharp. Reopening the cameras can disturb their settings. We keep both streams open between measurements. The recordings preserve the original images, frame identities and timestamps so we can rerun the analysis without another drive.

| Stand-mounted camera | Boom-mounted camera |
| --- | --- |
| ![Logitech PTZ Pro 2 tilted downward from a vertical stand](images/ptz-stand.jpg) | ![Logitech PTZ Pro 2 fitted to an angled boom with its cables routed along the support](images/ptz-boom.jpg) |

*Two mounts used to place cameras above the mat. Each view is registered using the fixed field markers visible from that mount.*

## Marker detection

An ArUco marker is a black-and-white square whose pattern identifies the marker and its orientation. OpenCV's detector locates the corners to subpixel precision. The fixed markers give us correspondences between pixels and known points on the mat. The moving marker, ID9, supplies the four corners we need to locate and orient the car. The two frames below show decoded markers at different moments of the first drive.

![Camera 1 with all decoded markers outlined and the robot marker centre displayed](images/camera-1-detections.jpg)

*Camera 1 at 12.02 s of the first drive. Green marks fixed reference tags, cyan the car marker and amber the shared tags. The arrows indicate the coded directions in the image.*

![Camera 2 with decoded field references and the moving robot marker outlined](images/camera-2-detections.jpg)

*Camera 2 at 6.00 s. The marker-centre position uses the field mapping and the approximate correction for marker height.*

## Field geometry and markers

A printed mat gives us convenient features to find, but its installed dimensions matter to the comparison. Our mat consists of three joined strips, and several longitudinal spans measured 2990–2994 mm against a nominal 3000 mm. We measured the reference positions on the installed mat, including the offsets of the inner tags, so discrepancies in the field itself did not enter the comparison as apparent driving errors.

IDs 0–7 are the measured references for fitting. The field origin is the near-left reference on the inside of the wall used to align tag 0. In the original view, X increases to the right and Y towards the far end. We kept tags 27 and 28 out of both fits to check the two maps at shared positions. The robot carries ID9 from the same OpenCV `DICT_4X4_50` tag set. Its 85 mm black square sits on a rigid 100 mm plate with a 7.5 mm white border on each side. In the first-run installation its centre was 100.72 mm behind the axle midpoint, on the car's centreline. The measured plate edges sat about 4.5–5.3 mm above the mat.

## Camera calibration

Two equal lengths on the mat occupy different numbers of pixels when one is farther from an oblique camera. A *homography* is the perspective transformation that maps image points on the mat back to the field plane. We fitted it with a radial lens correction because a perspective transformation alone cannot account for how the lens bends straight lines near the image edges. To check whether the extra terms helped away from the points used for fitting, we withheld complete fixed tags and compared their estimated positions with the measured references. A change in framing requires a fresh field registration. If zoom or focus also changes, we check the lens correction on withheld points again. Neither the moving marker nor the onboard trajectory contributes to the spatial fit.

We map all four marker corners to the field, correct for the small height above the plane, and find the centre at the intersection of the diagonals. A simple average of the image corners can move the centre under perspective. The four corrected corners also give the marker's orientation. To get the rear-axle midpoint, we advance along the estimated car heading by the measured offset, 100.72 mm in the first-run installation. That offset rotates with the car. A 1° heading error would move the estimated axle by about 1.8 mm even if the marker centre were exact.

![Plan view of the marker-to-axle offset and side view of the raised-marker parallax correction](images/tracking-reference-geometry.svg)

*Left, the marker-to-axle offset follows the vehicle heading. Right, the floor mapping gives the intersection of the camera ray with the mat. The height correction pulls it back along the ray to the marker plane. The side view exaggerates marker height.*

The first-run parallax model uses a nominal marker-centre height of 4.825 mm and the estimated camera mount positions. [Calibration and reference geometry](USAGE.md#recorded-geometry-and-reference-points)

## Clock synchronisation

Even with an accurate map from pixels to the mat, we can get an apparent position error if we compare the camera image with the robot's estimate from a different instant. At 1 m/s, an offset of 30 ms puts two observations 30 mm apart along the direction of travel. For the first drive we used a common event that both systems could see. We flashed the robot's LEDs, then matched the visible transitions to their times in the robot log. Camera 2 gave 14 matched transitions across 10 pulses. The edge times still scattered by tens of milliseconds. The PC's frame-arrival time includes delivery and is not a direct measurement of exposure time.

We translated the robot's centred coordinates by (1500, 1500) mm into the field-corner frame, using the coordinate definitions. We kept spatial registration and the initial clock alignment independent of trajectory agreement. Later runs also log PC–Pi clock exchanges and camera frame timestamps. The exchanges tell us how far the PC and Pi clocks differ. The camera introduces a separate delay between the exposure and the moment its image reaches the PC. Some later studies use a stated pipeline allowance and recompute the result at shifted reference times. In the four-lap fusion study, moving the optical reference by −20 or +20 ms changed the 95th-percentile position disagreement from 35.8 mm to 31.4 or 57.3 mm. That sensitivity is why we state the time basis alongside a moving comparison. [Clock checks and sensitivity](../testing/measurement-system.md#clock-synchronisation)

## First measurements

Before using the cameras to judge a steering change, we needed to know how much disagreement the measuring system could introduce. A stationary marker lets us check the field mapping. Comparing the two cameras shows how much the result changes with the view. On a moving car we also vary the reference time, because even a small timing shift changes where we place the axle along the route.

| Check | What we compare | How we use it |
| --- | --- | --- |
| Static field registration | Withheld fixed tags and a separately placed stationary marker against their measured locations | Tests the image-to-field mapping without motion or clock alignment. |
| Camera-to-camera agreement | Separate camera estimates of the same position, with the camera identity retained | Shows how much the reference can change across views. Both cameras use the same field coordinates. |
| Timing sensitivity while moving | The same comparison after shifting the camera time by a known interval | Shows how far a speed or pose comparison can change when the measurements come from different instants. |

We first placed the marker centre at a measured (1550, 650) mm, at its operating height. This point was withheld from both the fit and the choice of calibration. With the marker stationary, clock alignment does not affect the comparison.

| Stationary result | Camera 1 | Camera 2 |
| --- | ---: | ---: |
| Frames with a detected marker | 242 of 242 | 241 of 241 |
| Centre error in X and Y | +1.77 mm, −0.08 mm | +0.79 mm, −0.46 mm |
| Frame-to-frame radial spread, 95th percentile of floor projection | 0.37 mm | 0.34 mm |

The centre estimates were 1.06 mm apart, comparable with the 1.5 mm placement uncertainty. The spread describes repeatability at that point. A displacement shared by both registrations would leave their agreement unchanged.

On the first drive we compared displacement between the stationary start and finish, using the rear axle in all three traces. We excluded an earlier start window that spanned position initialisation and used the settled interval before the first drive command. The fused OTOS and LiDAR displacement differed from the cameras by 6.4 mm, while OTOS alone differed by 145.9 mm. Different cameras saw the two endpoints, so the displacement includes cross-camera registration error. While the car was moving, the median camera-to-fused disagreement rose to about 66–90 mm across the two views. The larger along-track component is consistent with clock sensitivity. The sideways component also captures spatial disagreement. [First-run measurements and reference placement](../../tools/tracking/examples/first-run/)

## Live coverage and field use

Once we could recover a pose from a saved frame, we used the same geometry during supervised tests. The live service returns the camera identity, calibration identity and frame age with the pose. It checks the fixed references for a shifted view. If the primary camera loses the marker, the service can use the second camera where its calibration and fixed references still support a position measurement. If neither returns a usable measurement, the test has to tolerate the gap or stop.

During the west-side camera handoff, Camera 2 supplied 267 usable responses and Camera 1 supplied 58. The switch left 0.58 s between two valid responses, and the longest gap during that transfer was 0.90 s. At the stationary west endpoint, Camera 1 supplied all 30 requests from distinct frames. The two live registrations for the session gave root-mean-square errors of 15.9 mm for Camera 1 and 6.0 mm for Camera 2 on whole fixed tags withheld in turn. Those checks and the gaps explain why we keep the contributing camera's identity with each comparison. The car navigated the transfer with LiDAR and floor odometry. [West-side camera handoff and calibration records](validation/west-transfer.json)

| Use in a test | What the cameras establish |
| --- | --- |
| Settle and compare endpoints | In integrated run `2225a`, the two settled axle estimates were about 23 mm apart. Both estimated poses placed the body inside the opening of the virtual bay. |
| Check sustained speed and distance | On 18 matched straight legs per height, optical endpoint measurements showed that raising the OTOS window from 10 to 20 mm reduced median along-track disagreement from 85 to 9 mm. The circle tests then compared travel at the same measured speed. |
| Test a change to the onboard estimate | Over four recorded missions, a replay using the LiDAR sweep midpoint gave median disagreement of 7.5–11.0 mm with Camera 2, compared with 20.4–23.3 mm with the old timing. Both estimates used the same accepted scans and were scored on the same qualified optical frames. The midpoint still improved each comparison when we shifted the optical reference by ±10 ms. |

Some supervised tests use the cameras to qualify a stationary start or stop a measurement. Their moving pose is still separate from the onboard estimator. In `2225a` the start pose came from the car and the cameras could veto motion. The west-bay timing pair also started from an onboard pose and ran without the tracking connection. The recorded corner rehearsals used onboard poses to estimate clearance. [Parking endpoints](../testing/international-integration.md#three-passes-and-a-first-attempt-park) · [Circle checks](../testing/localisation-development.md#how-much-travel-does-the-sensor-retain-in-a-turn) · [Matched timing study](../../models/simulink/localization-timing/) · [Corner rehearsals](../driving-strategy.md#checking-a-corner-on-the-moving-car)

## Software and setup

The offline replay helps us trace a disagreement back to its observation. It shows the fused and OTOS-only estimates alongside each camera's rear-axle trace, with the marker centre shown separately.

Each image panel identifies the actual source frame and its time difference from the selected cursor. If a camera loses the marker, its trace has a gap. The ten published keyframes are a sparse sample of the recording, so the displayed still can be seconds away from the selected time.

![Offline replay with onboard and optical position traces beside the original camera frames](images/run-replay.jpg)

*Camera 2 sees the car marker in the displayed frame. Camera 1 has no detection at its own frame time and its position cell is empty.*

The setup guide covers the replay, camera registration and the detection overlay. It also distinguishes the nominal tag layout used for printing from the measured field geometry used in calculations. The marker PDFs supply the physical targets. The small replay includes the analysed observations and the original sample frames. [Replay and setup](USAGE.md) · [Robot marker](markers/Carltron-Robot-Marker-ID9-100mm-A4.pdf) · [Field markers](markers/Carltron-Side-View-Tracking-Pack-A4-v3.pdf)

[Continue in the journal · 6. Open and Obstacle validation](../../README.md#6-open-and-obstacle-validation)
