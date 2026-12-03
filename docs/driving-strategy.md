# 4. Route planning and steering

[Engineering journal · Contents](../README.md#journal-contents)

The route through a corner depends on where the car is coming from and where it needs to be next. An outside pass at the end of one straight can leave too little room to reach an inside pass just after the turn. Our earlier planner could make a valid choice for each straight on its own and still give the car a poor line between them. We moved those decisions into a field map so the planner could look at both straights together and reuse what the car learned on the first lap.

The Open Challenge uses the walls to establish a clear route. The Obstacle Challenge also has to fit that route around signs with a prescribed passing side. In both cases the planner supplies a path for the midpoint of the rear axle. The steering controller then has to make the real car follow it at a speed that leaves room to turn, slow down or stop.

## Open Challenge corridor

The inner barrier can move into a straight and narrow the corridor. Before driving, the startup classifier fits the field walls across several stationary LiDAR sweeps. The walls establish the starting position and heading. Which side of the car the outer wall lies on determines clockwise or counterclockwise travel, and the bay panels distinguish an Obstacle start from an Open start. The inner wall alongside the car can also give the planner its first corridor width. [Startup geometry and tests](testing/international-integration.md#qualifying-the-pose-at-startup)

The film follows how the car gets a view of all four sides. The inner face beside the starting zone is visible immediately. Where returns continue beyond the corner of the nominal one-metre-square barrier, the face extends into the next corridor. At the other end, returns from the far outer wall come through the space a barrier extension would occupy, providing positive evidence that the standard corridor is clear. The opposite extension becomes visible once the car advances past the first bend. The overlays use recorded scans to show that sequence. [Open film and wall observations](../video/#open-film-and-wall-evidence)

The adaptive planner uses two lines for each straight. The outside line runs closer to the fixed outer wall, leaving room for the inner barrier while the width is unknown or confirmed narrow. When the LiDAR confirms a wide corridor, the planner can use the shorter inside line. Two lines give us a small set of straight and corner combinations to tune at race pace.

To measure width, we add the LiDAR distances to the two side walls. This cancels the effect of the car being off-centre when it is approximately parallel to the walls. The field pose assigns each reading to a straight. For each side, the estimator takes the median range in a 6° sector and requires at least four usable returns. It rejects measurements near corners, during quick turns or when the heading is too far from parallel. Widths of at least 0.80 m vote for a wide straight. Classification requires at least three votes and 70% agreement. A valid stationary measurement at the start counts as three votes.

In the recorded adaptive tests the outside rear-axle target sits 0.40 m in from the outer wall, and the inside target sits 0.80 m in. The planner applies a lane change from the preceding corner so the car leaves the bend already lined up for the next straight. A known starting width can shape the return corner on lap one. The classifier locks the width estimates as that lap ends, and any straight still unclassified keeps the outside line.

In two recorded Open runs with identical launch arguments, the mixed layout measured 0.95–0.96 m on three straights and the axle moved 0.30–0.40 m inwards on those straights between laps one and two. The narrow straight stayed in the outer lane. In the all-narrow layout all four sections retained the outer route. [Recorded Open trajectories](testing/open-layout-matching.md#recorded-route-changes)

The controller counts laps at a gate in the starting straight using the car's field position. On the final return it requests braking and confirms the finish when the car is settled with its full footprint inside the starting section. We checked the full body outline along a fixed reference route so that we could compare steering and braking changes on the same line. [Finish logic](../src/competition/src/prod/robot_core/perception.py#L2615-L2636) · [Fixed-route geometry and field checks](testing/international-integration.md#checking-the-open-route-against-the-body-outline)

## Finding and confirming pillars

We start from the fixed markings on the mat. Each eligible traffic-sign position is a *slot*. Once the car has a field pose, it can look for a compact group of LiDAR returns near those positions. A new view of the same sign can then support the same entry in the map. That arrangement gives the camera a direction and a time to inspect, instead of asking it to identify and locate every coloured object in view.

### What a sweep can establish

The same sign spans more beam angles as it gets closer, so we expect more returns at short range. The threshold is nine at 0.35 m, five at 0.60 m and at least four farther away. We check how tightly the returns are grouped, then rank competing candidates by confidence, the points in excess of the threshold and how far they spread. The section filter keeps the strongest candidate and can retain a second when it lies at the opposite end of the straight. This preserves both ends of a two-sign layout while limiting competing hypotheses around the same part of the section. [Candidate selection in the field build](../src/competition/src/prod/robot_core/perception.py#L11882-L11994)

A sign can disappear when it passes behind the inner barrier or the rear cable support. Treating every empty view as evidence of absence would clear the very information we want to keep for the next lap. Three supporting sweeps out of the last five establish occupancy. Clearing the slot instead requires six misses in eight eligible observations under the default settings, plus a low-speed wait. The software only counts a miss if the slot should have been visible. The car can already slow on an initial detection, creating time to settle the passing side. [Occupancy and visibility checks](../src/competition/src/prod/robot_core/perception.py#L5921-L6007)

### From bearing to passing side

The LiDAR gives us range and bearing, and the fisheye image gives us colour. We use their alignment to turn the bearing into a narrow sector on the image ring and choose the buffered exposure closest to the observation. Turning moves the sign around that ring, so a stale image can place a similarly coloured background in the patch. The colour check uses pixel quality and hue as well as red–green separation. A moving query can provide early evidence. When the evidence is still weak, the car can slow or hold to obtain a fresh, distinct observation. The confirmation routine can adjust camera gain and wait for it to settle before querying again.

In one recorded clockwise run, the LiDAR first marked the slot occupied at 2.13 s. At 0.976 m the sign's estimated angular width was 2.27°. The transformed bearing put the query at 58.49° on the camera ring, selecting just 79 pixels. Ten met the brightness and saturation conditions. The classifier required 20 usable pixels for that query, so it waited for a better view instead of assigning a passing side from those ten.

![Camera-ring geometry and enlarged 79-pixel selection for the first query on the red pillar](figures/june-camera-sector.svg)

*Blue marks the 79 pixels selected by the query. The plotted locations come from the logged geometry. The log records the pixel counts without retaining the individual intensities.*

The first query accepted as red came at 3.34 s, when 18 of 26 usable pixels voted red. A stationary observation during the parking exit made that red label persistent at 4.33 s. At 15.44 s the recorded steering plan was already targeting the inside lane, which is the right-hand pass in clockwise driving. The car locked the choice at 16.71 s. The steering request at the lock changed too little to queue a new servo write. The decision had already changed where the car was aiming. [Recorded queries and servo trace](testing/obstacle-decision.md#from-steering-request-to-servo-pwm)

![Camera queries, rear-axle trajectory and steering command during the recorded red-pillar pass](figures/obstacle-decision-june.svg)

*Colour evidence, the onset of the inside approach and the later gate lock. The field trace uses the onboard rear-axle pose, and the steering trace shows the requested angle.*

## Building a route

The planner needs to decide where the car should cross each sign position and whether it can reach the next one from there. The course gives us a finite set of sign positions. We use those positions to define where the planner makes lane choices, then join the chosen points with a path the car can steer through.

### Gates, slots and lanes

The allowed sign positions give us three useful cross-sections on each straight. We call these *gates*. One crosses the centre of the straight and the other two are 0.50 m before and after it. A gate can contain a sign *slot* at either 0.40 or 0.60 m from the outer wall. On the parking straight, the rule excludes the three slots nearest the outer wall, so our map uses only the 0.60 m row there. Gate labels stay fixed in field coordinates. Driving direction decides the order in which the car reaches them. [Slot geometry](../src/competition/src/prod/robot_core/perception.py#L11786-L11804) · [International parking-straight clarification](https://wro-association.org/competition/questions-answers/)

A *lane* is the distance from the outer wall to the axle target at a gate. It can differ from the sign's slot. There are five target offsets, spanning 0.20 to 0.80 m. To pass outside a sign at 0.40 m we use the 0.20 m lane. For an outside pass of a sign at 0.60 m the 0.40 m lane suffices. Both leave 0.20 m between the sign centre and the axle target at that gate. The clearance of the nose and wheels depends on the shape of the approach as well. [Lane selection](../src/competition/src/prod/robot_core/navigation_global.py#L1993-L2017)

| Sign | Pass relative to travel | Clockwise | Counterclockwise |
| --- | --- | --- | --- |
| Red | Right | Inside | Outside |
| Green | Left | Outside | Inside |

| Lane target from the outer wall | 0.20 m | 0.40 m | 0.50 m | 0.60 m | 0.80 m |
| --- | --- | --- | --- | --- | --- |
| Planner name | Outer tight | Outer pass | Centre | Inner pass | Inner tight |

An empty gate can still influence the approach. A gate before a known sign can inherit its lane so the car starts lining up early. An empty middle gate usually contributes no waypoint in Obstacle mode. Its neighbours can then be joined in one smooth transition, as in panel A. If the middle gate has a sign and the final gate is empty, that final gate carries the passing lane towards the next corner. Panel B shows how the exit lane of one straight and the entry lane of the next supply the two ends of a turn. [Gate-to-waypoint rules](../src/competition/src/prod/robot_core/navigation_global.py#L2020-L2148)

![Two plan views from the release geometry showing the five lanes, three gates and an adjoining corner with headed waypoints](figures/route-gates-and-corner.svg)

*Counterclockwise examples sampled with the release planner. A, a red sign at the first gate calls for an outside pass and a green sign at the last gate calls for an inside pass. The connector runs through the empty middle gate without a waypoint there. B, an outer-pass to inner-pass transition from the right straight into the top straight. The blue paths represent the rear axle.*

**Code · Use the sign row to select the lane.** [Release source](../src/competition/src/prod/robot_core/navigation_global.py#L2013-L2017)

```python
# row is the sign centre's distance from the outer wall, in metres.
if outer_pass:
    return ("outer_tight" if row <= 0.5 else "outer_pass"), reason
if inner_pass:
    return ("inner_pass" if row <= 0.5 else "inner_tight"), reason
return "center", reason
```

### Two signs on one straight

In the six-sign clockwise rehearsal, the left straight in the planner's field coordinates had a red sign at its first gate and a green one at its last. The red centre was 0.40 m from the outer wall, so the clockwise inside pass uses a 0.60 m axle target. The green centre was already 0.60 m from the wall, so the outside pass uses a 0.40 m target. The two gates are a metre apart. The free middle gate leaves room to move the axle 0.20 m towards the outer wall between them. The axle targets define the passing sides. The body clearance depends on how the path joins them and on the steering response.

The figure places two signs from the six-sign course on the planner’s gate and lane geometry. The run records show how the car steers through that section and returns to the physical parking bay. The red-sign example above traces an onboard observation through to a passing decision. [Course layout and timing](testing/field-recipes/)

![Plan view showing the red sign at the first gate, the green sign at the last and the two axle targets](figures/two-signs-on-one-straight.svg)

*The sign positions and axle targets are to scale. The connecting curve illustrates the lane change.*

### Corner templates and the editor

The lane pair gives the endpoints of a turn. It leaves us to choose where to begin steering and which way the car should point as it reaches the next straight. With five lanes at each end there are 25 possible pairs per direction. We store the configured turns around one reference corner. The same two coordinates, measured along the incoming and outgoing directions, locate a waypoint at any corner. Its heading rotates with the incoming straight. The planner can generate a turn when a pair has no saved template. The illustrated transition is the counterclockwise `outer_pass_to_inner_pass`. [Waypoint transformation](../src/competition/src/prod/robot_core/navigation_global.py#L2589-L2592)

We built the browser-based corner waypoint editor to adjust entry, blend and exit positions directly on the field drawing. Moving a point changes where the path goes. Rotating its handle changes the heading through the point, which lets us start a turn earlier or arrive at the same point aligned with the next lane. The editor shows both lanes, can mirror a transition and saves positions and headings to the JSON file read by the planner. The editor and planner use different tangent weights, so we check the route sampled by the planner before driving. [Editor workflow](testing/REPRODUCING.md#editing-a-corner-transition)

![Corner editor showing the counterclockwise outer-pass to inner-pass template and its three adjustable headings](figures/corner-waypoint-editor.png)

*The archived transition in the corner waypoint editor. The handles control position and heading independently. The purple line is the editor's preview.*

The planner joins the waypoints with cubic Hermite curves. For each segment we give it two points and the direction the car should face at each one. The curve passes through both points with those directions, so adjoining segments meet without an abrupt change in heading. The planner checks sampled points against field boundaries, obstacle distances and passing-side constraints. When the car is too far off the reference, it can try a connector from its actual pose. An unchanged waypoint pair can reuse its sampled curve while progress and clearance checks still use current inputs. Editing the corner file or changing a gate lock can invalidate the waypoint list. [Runtime path and connector checks](../src/competition/src/prod/robot_core/navigation_global.py#L3988-L4051)

### Committing a gate choice

On the first lap a newly found sign may have a position and an uncertain colour. The planner can provisionally choose the side with the larger gap while the car is still gathering evidence. When the estimated axle crosses the gate, it locks a settled lane so following laps can approach consistently. The planner ignores sudden jumps in estimated progress when deciding which gate the car has crossed. Otherwise, a position correction could make the software count several crossings that the car never drove through. If the colour is unknown at passage, the field code stores the choice provisionally. Later matching evidence can confirm it, and the implementation can also commit the recorded provisional lane after the section is complete. We therefore check which evidence supported a pass separately from whether the route stayed locked. [Gate lock and pending-choice handling](../src/competition/src/prod/robot_core/navigation_global.py#L2274-L2409)

![Screenshot of the robot's live map with a purple planned path, an orange driven path and red and green pillar positions](figures/obstacle-live-map.png)

*Obstacle Challenge live map. Purple marks the planned route ahead and orange shows the axle path logged by the robot.*

### Leaving room for the front of the car

A gate is crossed when the rear axle reaches it, by which time the nose is already farther along the straight. We exposed the difference in a closed-loop model by withholding a green sign until it came within 0.32 m. The first controller drove three laps and parked, yet passed 48.3 mm on the wrong side at the axle on its first attempt and its body touched the sign in the model. Once we measured the required side and checked the rotated body throughout each approach, a parked finish could no longer conceal the bad pass. The first recovery controller could stop and reverse to rebuild the approach. That fixed the passing side on lap one, but the front corner still touched on the two later laps because the preceding gate kept it in the old lane too long.

The later simulation candidate keeps the original crossing gate and inserts an axle waypoint on the required passing lane 150 mm earlier when a confirmed middle-gate sign calls for a lane change greater than 40 mm. It also uses a specific retreat from rest when a sign is ahead of the bumper and the car can clear the walls and other signs in reverse. The near clearance check requires at least 10 mm to the circle enclosing the sign. If the retreat cannot restore enough room, the car stays braked. All four tested start offsets made three correct passes and parked, with minimum modelled sign gaps of 18.8–20.0 mm. In four reconstructed validation drives the early-entry option preserved the previous planner's route decisions at all 5,798 updates. The simulation exercised the late-sign trigger. The replays checked that ordinary route decisions stayed consistent. [Late-sign results and reproduction](testing/REPRODUCING.md#checking-the-late-sign-and-bay-start-comparisons)

![Three simulated revisions of the late green pass, scored at the axle crossing and at the closest approach of the body](figures/late-green-passage.png)

*The retreat alone corrected all three axle crossings. Earlier lane entry gave the modelled body 19.3 mm clearance at its closest approach on lap two. The right panel shows each controller at its own closest pose.*

### Checking a corner on the moving car

During the clockwise route rehearsals, we moved three corner waypoints another 50 mm west to gain room at a virtual sign on laps two and three. The preceding waypoint still pointed east, so the path briefly doubled back before continuing around the turn. The recorded axle at the sign's north–south coordinate instead ran 49 mm farther east on lap two and 35 mm on lap three. Projecting the body outline from the steering pose changed the estimated sign gaps from +20/+11 mm to −24/−17 mm. The negative gaps mean the modelled outline would overlap the virtual sign. The two traces also show a difference in slowdown timing.

We then laid out a tangent entry from the top straight and rotated the associated waypoint headings with the turn. A follow-up drive gave estimated sign gaps of **110 mm on both fast laps**. The closest estimated body gap to the inner barrier near the turn was about 58 mm on both, so the change gained space at the sign by spending it on the other side. The estimates use the onboard pose. The signs and parking dividers were virtual in these rehearsals. [Run comparison and measurement method](testing/data/corner-rehearsal-2026-11-24.json)

![Planned and driven rear-axle lines before and after the waypoint shift, with a reconstructed tangent route](figures/corner-rehearsal-sign-e.png)

*Top-right corner in field coordinates. Solid lines show planned geometry and dashed lines show the logged axle on lap two of the first two drives. The green line is the tangent revision's plan. The grey area is the inner barrier and E is the virtual sign.*

## Following the route

We wanted the same steering controller to follow a straight, a corner and a lane change around a traffic sign. Holding a fixed distance from a wall works on a straight, while a lane change deliberately varies that distance. Correcting only towards the closest point on the route would also leave the next bend out of the steering decision. We chose Pure Pursuit because it uses the shape of the planned route ahead and gives the front-steered car a curvature we can convert directly to a wheel angle.

The controller projects the rear axle onto the nearby part of the route, then advances along the route by the chosen lookahead distance. It uses the first sample beyond that point or the endpoint if the route ends sooner. The steering arc is the circle tangent to the car's heading that goes through that target. The straight chord from axle to target determines how sharply to turn. If the pose lies too far from the route, the fast steering update declines the projection. If the target coincides with the axle, it requests zero curvature to avoid dividing by a vanishing chord length.

In that calculation, `d` is the straight-line distance from the rear axle midpoint to the target. `y` is how far left or right the target lies when measured across the car. With left taken as positive, the curvature is `κ = 2y/d²`. A target 0.30 m away and 0.06 m left gives 1.33 m⁻¹, or a radius of 0.75 m. We turn that into an equivalent front-wheel angle with `atan(Lκ)`, using the 104 mm wheelbase. The steering sign, angle limit and smoothing are applied before DriveBase converts the request to a servo target. Changes below 0.004 on its normalised −1 to +1 scale can leave the previous servo target in place until a larger change or periodic refresh. Centre trim and the write sequence are applied in DriveBase. The logged request, queued target and applied pulse therefore tell us about three different steps in the steering chain. [Pure Pursuit reference](https://publications.ri.cmu.edu/implementation-of-the-pure-pursuit-path-tracking-algorithm) · [Recorded steering output](testing/obstacle-decision.md#from-steering-request-to-servo-pwm)

**Code · Select by path distance and steer using the chord.** [Release source](../src/competition/src/prod/robot_core/navigation_steering.py#L77-L87)

```python
lookahead = self.lookahead_m
if self.speed_schedule is not None:
    lookahead, _, _ = speed_lookahead(pose, *self.speed_schedule)
# Select by accumulated distance along the path.
index = min(len(self.points)-1, bisect_left(self.distances, progress+lookahead))
x, y = self.points[index]
dx, dy = x-pose.x, y-pose.y
norm_sq = dx*dx+dy*dy
if norm_sq <= 1e-6:
    return 0.0
heading = math.radians(pose.h)
# Project the chord onto the car's left axis and divide by chord length squared.
return 2.0*(-math.sin(heading)*dx+math.cos(heading)*dy)/norm_sq
```

![Pure Pursuit geometry showing the planned route, straight chord to the target and tangent steering arc](figures/pure-pursuit-geometry.svg)

*Illustrative corner entry. The blue route supplies the target and the dashed arc shows the instantaneous steering solution.*

A short lookahead reacts strongly to sideways error. Increasing it with speed can reduce abrupt corrections on a straight, but a target deep into the next bend can also turn the car in early. We therefore set corner speed separately. Open uses a fixed lookahead of 0.38 m. In Obstacle driving the default grows from 0.16 m at rest to 0.44 m at 1.0 m/s, and stays there above that speed. The recorded red-sign pass gives one worked example. At 0.70 m/s the planner used a 0.356 m lookahead, requested −2.48° steering and sent a speed setpoint of 0.72 m/s. [Recorded gate passage](testing/obstacle-decision.md#gate-choice-and-steering)

We also compared predicting the car's pose 40 ms and 100 ms ahead before applying the same steering calculation. Predicting ahead compensates for steering response time. A longer prediction also gives a brief heading error more influence. The 40 ms setting reduced steering and yaw variation on all six matched straights. At a 1.6 m/s request, steering-step RMS fell by 38% and yaw residual RMS by 28%, while both laps had a 95th-percentile path deviation of about 48 mm. We carried the shorter prediction into the next controller tests to calm the steering on straights. [Steering prediction experiment](testing/localisation-development.md#steering-prediction-on-straights)

## Speed, recovery and parking

By looking ahead at the lane sequence, the planner can lower its speed target before steering reaches the tightest part of the turn. In two recorded passes through the same locked corner, the planned inside-to-outside transition lowered the ceiling from 1.10 to 0.72 m/s before the largest steering request. The command ramps towards the lower target. In the current field build, the motor's forward Drive/Brake calibration and onboard speed feedback translate that target into duty. [Recorded corner speed limit](testing/obstacle-decision.md#speed-limit-at-the-next-corner)

Each protective hold has a reason and a condition for driving again. If the colour is still uncertain, the planner can slow to collect more evidence or hold before the sign. It takes up the passing route when it has a qualified colour and enough room for the body to make the change. If the pose becomes unusable, the car brakes and waits for the estimator to qualify its position again. If the command expires, the motor writer brakes and needs fresh authorisation before applying another command. [Timing limits and recorded recovery](architecture.md#time-limits-and-recovery)

In the live-sign campaign the car finished with a perpendicular reverse entry. For the parallel finish we work backwards from the desired parked pose to find the starting pose of the reverse turn. The lane stop establishes where that sequence begins. If it runs long, the last arc may be geometrically valid and still unreachable from the stopped pose. We check the stop before releasing the next move and use the recorded approach and settle data to diagnose misses. [Lane stop and parking handoff](testing/parallel-parking.md#a-missed-lane-stop)

## Measuring the height of a sign

The International Final's optional Surprise Rule changes one sign's height and reverses its visible colour while keeping the base and position. For the modified sign, we have to pass on the side prescribed by its original colour. We can still use the camera for visible colour. The additional decision is whether the object is the normal 100 mm high or a modified 50 or 150 mm sign. A single horizontal LiDAR scan cannot measure that height, and a 50 mm sign can sit below the beam. [WRO Surprise Rule, §§2 and 4](https://wro-association.org/wp-content/uploads/WRO-2026-Future-Engineers-Extra-Task.pdf#page=2)

A height decision needs a foreground return associated with the sign, a floor reference and enough time to change the route. We compared depth sensors on fit at the front of the car, the data they deliver to the Pi and how early they can see a sign. The software has a rule helper that inverts colour for a qualified modified height and leaves ambiguous height unresolved. This conversion is independent of how well the car can measure height on the move. [Height and colour conversion](../src/competition/src/prod/robot_core/international_rules.py#L45-L65)

| Approach | What it offered | What determined the choice |
| --- | --- | --- |
| [DFRobot SEN0581](https://www.dfrobot.com/product-2741.html) | 100 × 100 range samples, 70° × 60° nominal field of view, 0.15–1.5 m specified range, direct USB | Its small housing fits the nose and we could record and verify its packets on the Pi. Small signs still cover few pixels, so we tested it mounted. |
| [Synexens CS20 Dual](https://support.tofsensors.com/product/CS20/spec/CS20_Product_Manual_V1.3-EN.pdf) | Higher-resolution USB depth and infrared in 320 × 240 and 640 × 480 modes | The tested unit's reference download failed its checksum at both resolutions. Moving edges left displaced depth returns, and consecutive infrared frames often had identical payloads. |
| [DEPZ VL53L9CX USB](https://depz.ai/product/tof-sensor-module-vl53l9cx-usb) | Compact time-of-flight array with a higher advertised update rate | The supplier quoted about two months' lead time. We had no verified frame rate or format on the host. |
| Second forward colour camera | Clearer silhouette of a sign facing the robot | Inferring height from the image still requires calibrated rays and a range or other geometric reference. We considered it as a complement to depth. |

The classes are 50 mm apart, so a 25 mm error can reach the decision boundary. A 1° pitch error shifts the inferred height by about 26 mm at 1.5 m. That makes sensor pitch, the floor reference and the range scale as important as resolution. The live detector estimates the floor in the depth image and registers successive foreground observations against the car's timestamped pose. The planner receives a height only after the detector has associated the sign with a slot and qualified its visible colour. A short sign can qualify from repeated depth evidence and colour at the same slot even when the horizontal scan passes over it. [Onboard detector](../src/competition/sign-detector/) · [Recorded passing-side results](testing/international-integration.md#live-height-and-colour-during-driving)

We pointed the two housings outwards to cover both sides of the nose. The right receiving lens sits 174.1 mm ahead and 22.75 mm right of the rear axle midpoint, with its housing angled about 29° outwards. With a mirrored left unit and the nominal 70° horizontal field of view, the 58° difference in pointing gives 12° of angular overlap. The spacing of the lenses puts the start of that overlap about 216 mm ahead of them on the vehicle centreline. These coverage values are calculated from the housing geometry and the nominal field of view.

![Orthographic plan and front elevation with the vehicle centreline, depth camera housings and floor odometry boards](figures/competition-nose-layout.svg)

*Views from the complete vehicle STEP. Dashed grey lines show the shell. Solid lines mark the depth housings and the two floor-odometry board positions. The west-bay timing pair used one OTOS in the earlier calibration position.*

### Depth measurements on the bench and car

On the bench we placed three objects 1.87 m from the SEN0581, beyond its specified 1.5 m range. Across 76 frames the returns formed three vertical groups above the projected floor. Their upper edges shifted with the return-frequency threshold because only some frames contained usable points near the tops. Distinguishing groups of returns was possible in this setup. Measuring their physical height needs a calibrated pose and range scale.

![Depth frame and fraction of 76 frames containing a return above the floor at a measured distance of 1.87 m](figures/depth-sign-bench.png)

*One depth frame and the fraction of frames with a return at each pixel. The dashed line marks the projected floor. Each short mark requires a return in at least half the frames and support in the next row.*

In another stationary recording, fixed exposure raised the median share of upper-band pixels within the sensor's code limits from 14.5% to 30.5%. Less than 0.2% of that band reported a distance of roughly 0.8–1.5 m. The code-range count includes background returns. The Pi timestamps each complete frame on arrival.

With the car stationary, the right mounted sensor delivered about 17.5 frames/s over USB at 100 × 100, versus about 8.5 frames/s with its LCD also active. The 90-second preview accepted 1,561 checksum-valid frames, with a maximum USB gap of 60.5 ms. About 68% of pixels in one saved parking-area frame had endpoint codes and were excluded as range measurements. The right module ran alongside the colour camera, LiDAR and primary OTOS. The left module was mounted and disconnected for this check. [Mounted sensor results](testing/data/stationary-sensors-2026-11-23.json)

In the filmed run, the first pause follows the turn out of the bay. Three further pauses give the sensors a view into the next straights. In the last view, the LiDAR scan crosses the standard sign and passes over the short sign. The selected right-hand depth frame contains both returns. At about 865 mm range the short sign spans five rows, or about 50 mm of apparent height. Both signs appear red in the colour image. Under the Surprise Rule, the short red sign calls for the same passing side as a standard green sign. [Film observations and calculation](../video/#obstacle-film-and-sensor-evidence)

![Recorded depth frame from the final observation hold. Two outlined clusters correspond to the 100 mm and 50 mm red signs. The nearer sign spans 33 rows and the farther sign spans five.](figures/obstacle-film-short-sign-depth.png)

*Colours in the depth view show range. The outlines mark the pixels selected for the film analysis. Both signs are red in the separate colour image.*

We also isolated what earlier range information could do for the route. In a native Simulink trial we delayed the LiDAR sighting and supplied depth as an additional range observation. The speed cap started 100 ms earlier, with about 101 mm minimum clearance in both usable-sensor cases. When all depth pixels were invalid the trajectory matched the LiDAR-only case. The processor-load trial supplied recorded depth inputs. The observation-hold recording established that the right camera can deliver live range packets around a planned stop. [Bench ledger and range simulation](../models/simulink/full-mission/field-test/DEPTH-RESERVE.md) · [Onboard rehearsal recording](hardware.md#recording-the-sensors-on-the-moving-car)

[Continue in the journal · 5. Optical Motion Tracking](../README.md#5-optical-motion-tracking)
