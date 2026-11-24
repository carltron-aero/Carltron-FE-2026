# Mechanical models

We used CAD to check how the steering knuckles and tie rod move below the sensor tower. The [mobility chapter](../docs/mobility.md#front-steering) shows the linkage in CAD and on the assembled front axle.

## Complete competition vehicle

The complete vehicle is available as a STEP AP242 export (82.9 MB). It gives the relative positions of the bodywork, drivetrain and electronics. The orthographic views use the same source model. The nose plan and front elevation show the depth housings ahead of the floor-odometry boards, and the side elevation shows the LiDAR and camera centreline. The drawings give scale and nominal packaging geometry. The individual model files below give the geometry for making replacement parts. [Vehicle STEP](competition-vehicle/carltron-vehicle.step) · [Nose drawing](../docs/figures/competition-nose-layout.svg) · [Nose assembly cutaway](../docs/figures/competition-nose-cad.png) · [LiDAR and camera drawing](../docs/figures/competition-sensor-stack.svg) · [Vehicle photographs](../v-photos/)

<a id="june-chassis"></a>

## Main chassis

The [main chassis STL](june-chassis/chassis.stl) is Part 1 from Assembly 3 in the versioned `De_Final` Onshape model. We specified PLA for this chassis plate. The mesh measures **128.00 × 181.55 × 24.00 mm** across its STL axes. These are dimensions of the chassis alone. The assembled footprint also depends on the wheels and bodywork.

![Dimensioned top view of the main chassis and a separate close view of the steering knuckles and tie rod in the stored CAD pose](../docs/figures/june-chassis-cad.png)

*Main chassis and front linkage at different scales. The open circles on the right mark the kingpin centres. Their 92 mm spacing comes from the two pivot joints in the assembly.*

Import the chassis STL in millimetres. The source mesh was in metres and contained a coincident pair of triangles with opposite winding. We removed the pair and rescaled the remaining vertices without changing the chassis envelope. The converted mesh has one connected closed surface. The [export record](june-chassis/mesh.json) identifies the original CAD file, the removed facets and the converted mesh.

The knuckles mount at the outer pivots on the front of the chassis. The printed transverse link connects their steering arms. An adjustable ball-joint link connects the installed servo horn to one knuckle. That link is visible in the [assembly guide](../docs/operations/chassis-assembly.md#front-axle). The CAD subassembly uses a servo model named `KST CM509MG`, while the installed servo in the parts list and photograph is the `KST MR320 V2.0`. Use the photograph and the installed servo centre check for that connection.

## Battery and mainboard carrier

We mounted the two LP-E6-format packs below the mainboard. The printed carrier guides each pack toward the contacts at the centre and holds the board above the bays. The packs can be removed without removing the board or disconnecting a separate battery lead. The [power drawing](../schemes/#power-rails) shows where the two packs connect in series.

The [carrier STL](chassis-fittings/battery-mainboard-carrier.stl) measures **125.00 × 79.27 × 26.00 mm** in its model axes. The tabs, guide rails and centre divider correspond to the carrier shown in the battery-carrier underside photograph. We selected the archived STL by comparing its surface with the later Onshape assembly export. The largest sampled difference across both directions was about 0.0011 mm. That check identifies the CAD variant. Fitted clearance is checked with the actual board, contacts and packs.

![Dimensioned underside and oblique CAD views of the two-bay battery and mainboard carrier](../docs/figures/battery-carrier-cad.png)

*The two bays face downward in the assembled chassis. The [installed underside view](../docs/operations/chassis-assembly.md#electronics-and-sensors) shows the contact pins at the centre divider and the converter beside the bays. The [orthographic vehicle drawing](../docs/figures/competition-battery-carrier.svg) gives the underside and rear elevation at the same scale.*

<a id="june-sensor-tower"></a>

## Sensor tower

The scanner needs a low, rigid seat with clearance around the rotating head. Its support fixes the scanner relative to the front axle. The lower tower surround leaves the scanner opening clear and carries the shark fin toward the electronics. The separate upper cover fits around the upward-facing lens. The ribbon crosses the scan plane once inside the shark fin, behind the scanner.

| Part | Bounding size in the model axes | Source |
| --- | ---: | --- |
| [Scanner support](june-sensor-tower/scanner-support.stl) | 55.60 × 55.60 × 21.70 mm | `De_Final`, Assembly 3, Part 3 |
| [Lower tower surround](june-sensor-tower/lower-tower-surround.stl) | 66.90 × 150.52 × 47.10 mm | `De_Final`, Assembly 3, Part 8 |
| [Camera cover](june-sensor-tower/camera-cover.3mf) | 56.10 × 117.47 × 19.68 mm | Camera-housing print project |
| [Lens centre shield](june-sensor-tower/lens-centre-shield.stl) | 11.20 × 11.61 × 2.79 mm | Lens-cap print project |

![CAD views of the scanner support, lower tower surround and camera cover, each with a 20 mm scale bar](../docs/figures/june-sensor-tower.png)

*Views of the supplied tower parts at different scales. The [assembly photographs](../docs/operations/chassis-assembly.md#electronics-and-sensors) show the separate camera board and scanner between the printed pieces.*

Import the STLs in millimetres. The two lower parts retain the assembly coordinates. The cover uses the print project's local coordinates and retains its indexed mesh with seven closed surfaces. Its 3MF contains geometry only. The [export record](june-sensor-tower/meshes.json) gives the source hashes, edge checks and the comparison to the source STLs.

### Camera carrier and PCB frame

The carrier spans the top of the scanner. The U-shaped frame locates the camera board above the carrier without closing the space under its centre. The [parts photograph](../docs/operations/chassis-assembly.md) shows both the slotted plate and U-shaped frame before fitment. The [installed camera view](../docs/operations/chassis-assembly.md#electronics-and-sensors) shows the board centred above the scanner.

| Part | Bounding size | Four mounting bores |
| --- | ---: | ---: |
| [Carrier plate](june-sensor-tower/camera-carrier-plate.stl) | 52.90 × 71.84 × 6.80 mm | 1.28 mm diameter in CAD |
| [PCB frame](june-sensor-tower/camera-pcb-frame.stl) | 29.20 × 20.00 × 2.75 mm | 2.00 mm diameter in CAD |

![Plan views of the slotted carrier plate and the camera PCB frame, with the 21 by 13.5 mm rectangular hole spacing marked](../docs/figures/camera-mount-pattern.png)

*Plan views at different scales. Both parts use the same four hole centres. The plate and frame meet at Z = 67.30 mm in the archived STL coordinates.*

We identified both STL variants by matching their faces to the indexed print-project meshes after removing the slicer's translation. Printed hole sizes and assembled clearance depend on the print and fasteners. The separate holder below seats the lens on the PCB. [Mesh provenance and mating dimensions](june-sensor-tower/camera-mount-meshes.json)

### Short M12 lens holder

The four PCB mounts locate the camera over the LiDAR. A separate threaded holder sets the lens position relative to the image sensor. The LN010 needs to sit close to the IMX219 to focus, so we shortened the holder from **12 to 9 mm**, keeping the two 1.8 mm mounting bores **20 mm apart**. Arducam specifies a 2 mm back focal length for this lens. Use the camera image to set the final focus after assembly. [Arducam lens datasheet](https://core-electronics.com.au/attachments/localcontent/m12_lens_kit_259691b408e.pdf)

![Three views of the archived short lens holder, showing 9 mm height and 20 mm between the mounting bores](../docs/figures/short-m12-lens-holder.png)

*Archived short design in its CAD coordinates. The two holder screws attach to the camera board. The carrier and frame use a separate four-hole pattern.*

The [millimetre STL](june-sensor-tower/short-m12-lens-holder.stl) preserves the archived 23.8 × 16.0 × 9.0 mm export, including its threaded bore. Bambu Studio imported the file. We retained several short exports, and the assembly photograph shows the holder in place without identifying its exact thread variant. Treat the download as the short design reference and check the printed fit before using it on the camera. With the camera unpowered, verify that the lens clears the sensor as it threads in. Check the image and the [camera-to-LiDAR alignment](../docs/operations/calibration-and-test-suites.md#camera-and-lidar-alignment) with the cover fitted. [Mesh dimensions and source hashes](june-sensor-tower/short-m12-lens-holder.json)

<a id="june-steering-parts"></a>

## Front steering parts

These three meshes come from Assembly 3 in the `De_Final` version of our Onshape document. Side A has the lower X-coordinate in the assembly. Side B has the higher X-coordinate.

| Part | Onshape part | Overall size in the STL axes |
| --- | --- | --- |
| [Side A knuckle](june-steering/knuckle-side-a.stl) | Part 224 | 12.18 × 22.83 × 22.00 mm |
| [Transverse steering link](june-steering/tie-rod.stl) | Part 227 | 96.53 × 17.35 × 7.00 mm |
| [Side B knuckle](june-steering/knuckle-side-b.stl) | Part 230 | 12.18 × 22.83 × 22.00 mm |

Import the STLs in millimetres. The Onshape export was in metres, so we rescaled the coordinates by 1,000 while preserving the surface triangles. The sizes above are external bounding dimensions. The [mesh record](june-steering/meshes.json) identifies the source export and each converted file. The [vehicle bill of materials](../docs/components.md#chassis-steering-and-drivetrain) covers the other front axle parts, including the servo, hubs, bearings and fasteners.

## Wheel rims

Our printed rims seat the 43.2 × 14 mm LEGO tyres and adapt them to the front hubs and rear axle. The rim models have a nominal 30.4 mm outer diameter. The two front rims and rear rim B span 14.0 mm along the axle. Rear rim A spans 15.5 mm. Side A is the lower X side in the archived chassis, as for the steering parts above. Use the axle and side designations when fitting the rims.

| Side | Front axle | Rear axle |
| --- | --- | --- |
| A | [Front rim A](chassis-fittings/front-rim-a.stl) | [Rear rim A](chassis-fittings/rear-rim-a.stl) |
| B | [Front rim B](chassis-fittings/front-rim-b.stl) | [Rear rim B](chassis-fittings/rear-rim-b.stl) |

Import the files in millimetres. The [carrier and rim export record](chassis-fittings/meshes.json) identifies the original meshes and comparisons against the corresponding assembly parts. The [printed-parts photograph](../docs/operations/chassis-assembly.md) shows the separate front and rear rim profiles.

<a id="june-drivetrain-gears"></a>

## Drivetrain gears

These are the two STL exports used in the original drivetrain print project. Each matches the corresponding print-project mesh after a translation to the slicer's local origin. The STL files retain their original positions and millimetre units.

| Part | Axial length | Outer diameter |
| --- | ---: | ---: |
| [60-tooth differential gear](june-drivetrain/differential-gear-60t.stl) | 6.00 mm | 29.76 mm |
| [21-tooth motor pinion](june-drivetrain/motor-pinion-21t.stl) | 9.50 mm | 11.04 mm |

The two axes are parallel in the exports and their centres are 19.45 mm apart in the plane across the shafts. The centre gear has a ring of seats for the steel balls. The [rear axle assembly](../docs/operations/chassis-assembly.md#rear-axle) shows the drive plates, balls and central gear installed on the split axle.

![Section through the printed centre gear showing twelve ball seats on a 22.2 mm pitch circle](../docs/figures/differential-ball-seats.svg)

*Section through the 60-tooth print mesh, 0.10 mm from its axial midpoint. The twelve seat openings are about 3.46 mm wide in this section. The dashed circle passes through their centres.*

![Radial sections of the differential gear and pinion, with tooth phase measured along both gear faces](../docs/figures/june-gear-geometry.svg)

*Cross-sections of the archived meshes. The left-hand outlines share a scale and are spaced apart for clarity. The right-hand curves use the tooth position at the middle sampled section as their reference. Their slopes change sign where the teeth change helix direction.*

We verified 60 and 21 teeth from the periodic outer profiles in 23 cross-sections of each mesh. Both exports contain one connected surface with two oppositely oriented faces at each edge. The [export record](june-drivetrain/meshes.json) gives the original filenames, checksums and section measurements. The dimensions describe the meshes. Check backlash and free rotation after fitting the printed parts.

## Rear mounts and cooling

The motor cradle locates the motor and supports the rear bearing on the gear side. A separate bearing support locates the opposite end of the axle. The two curved surrounds clear the rear wheels, and the fan carrier seats two 25 mm fans under the rear of the chassis. The [rear axle photographs](../docs/operations/chassis-assembly.md#rear-axle) show the gear mesh and wheel position.

| Model | External size in model axes |
| --- | ---: |
| [Motor and bearing cradle](rear-fittings/motor-and-bearing-cradle.stl) | 53.05 × 51.20 × 26.10 mm |
| [Axle bearing support B](rear-fittings/axle-bearing-support-b.stl) | 9.00 × 26.68 × 21.00 mm |
| [Wheel surround A](rear-fittings/wheel-surround-a.stl) and [B](rear-fittings/wheel-surround-b.stl) | 21.80 × 48.64 × 38.49 mm each |
| [Rear fan carrier](rear-fittings/rear-fan-carrier.stl) | 76.75 × 39.46 × 6.00 mm |

These models correspond to the assembly export identified in the mesh record. The cradle is a direct export of that model's triangles. The other four are original print meshes matched against their corresponding CAD surfaces. Import them in millimetres. Earlier cradles share the same external dimensions and differ around local mounting features. Check the fitted motor and bearing against the [export references](rear-fittings/meshes.json) before using that part on another configuration.

<a id="june-short-shell"></a>

## Short shell for perpendicular parking

The [short-shell 3MF](june-bodywork/short-shell.3mf) comes from the perpendicular-parking slicer project. The mesh is **192.31 mm long, 128.12 mm wide and 48.80 mm high** in its installed axes. In a 200 mm bay, a perpendicular finish leaves only about 7.7 mm of total depth beyond the nominal shell length. The whole-vehicle fit also depends on the installed parts and final heading.

![Dimensioned plan and side projections of the short-shell mesh](../docs/figures/june-short-shell.png)

*Outer extents of the shell mesh. The plan shows the opening around the chassis and the side shows the wheel clearances.*

The 3MF preserves the short-shell print project's vertices and face indices in millimetres. Every indexed edge joins two faces with opposite orientation along the shared edge. Set material, colours, support and print orientation in the slicer. The [mesh record](june-bodywork/mesh.json) identifies the source project and the two nearby STL variants. The [gallery](../v-photos/#international-bodywork) shows the international bodywork.

## Linkage geometry

The table gives parameters from the later chassis CAD export used in the steering geometry study. It includes the 104 mm wheelbase used in the [competition source](../src/previous-version/src/prod/robot_core/navigation_global.py#L33). The remaining dimensions describe the CAD model.

| Dimension | Value | Reference |
| --- | ---: | --- |
| Wheelbase | 104 mm | Front and rear axle centre lines |
| Front track | 111 mm | Nominal distance between the wheel centres |
| Kingpin spacing | 92 mm | Separation of the steering pivot axes |
| Tie-rod span in neutral | 88.13 mm | Modelled distance between the two tie-rod anchors |

Each tie-rod anchor rotates about its respective kingpin. For a given wheel A angle, the wheel B anchor must remain on its steering-arm circle and stay one tie-rod length from the moved wheel A anchor. We take the circle intersection on the branch that passes through the neutral pose.

![CAD wheel-angle difference against wheel A angle, with a plan view of the tie rod at neutral and at a 30-degree wheel A input](../docs/figures/steering-linkage-response.svg)

*Planar steering calculation from the stored steering geometry. The dots in the plan view are the tie-rod anchors, and the open circles are the kingpins.*

Setting wheel A to 30° gives 32.9° on wheel B. At −30°, wheel B is at −27.6°, with the larger steering magnitude now on the other side. The calculation describes the angles of the rigid linkage. The servo horn, end stops and tyre compliance affect the angles and turning radius obtained on the car. The [steering calibration](../docs/operations/calibration-and-test-suites.md#steering-centre-calibration) connects the installed linkage to the software command.

To reproduce the calculation from the [CAD pivot and anchor coordinates](steering-geometry.json), run this from the repository root with Python 3.10 or later.

```bash
python models/solve_steering.py 30
```
