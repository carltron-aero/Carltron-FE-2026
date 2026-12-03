# International Final edition 1.4

[Engineering journal](README.md#journal-contents) · [PDF](docs/Carltron-Engineering-Journal-2026.pdf) · [Check the results and repeat a drive](REPRODUCE.md)

Candidate 55 is our current Obstacle build. It starts from the physical button, identifies the challenge and direction from its own sensors, and builds its route as it drives. It adds a check for competing positions of a short sign. Candidate 53 is the separately downloadable application used for the fixed-build qualification campaign. [Download Candidate 55](docs/testing/b53/candidate-55.tgz) · [Download Candidate 53](docs/testing/b53/candidate-53.tgz) · [Start the car](docs/testing/b53/#repeat-a-field-start)

## Verify the download

Extract the journal ZIP or clone the repository. Open a terminal in the folder that contains `README.md` and `release-manifest.json`, then run this with Python 3.12. This check uses only the standard library.

```sh
python -B tools/check_release.py
```

The checker prints the edition name, the verified file count and the SHA-256 fingerprint of the manifest. The [file manifest](release-manifest.json) covers the journal, PDF, field packages, measurements and Layout 08 model kit and clips. A missing or changed file is reported by path. Once it passes, use the [desktop evidence checks](REPRODUCE.md#check-the-published-results-on-a-desktop) to recompute the results or the [rebuild guide](docs/operations/rebuild-and-acceptance.md) to prepare the car.

## Field results and checks

| Field evidence | Result |
| --- | --- |
| Candidate 55 short-sign repeats | The logged axle paths show **42 of 42** crossings on the required side. We checked the passing sides in the field footage. The car parked with the dividers in place in **34.99 s** on Layout 03 clockwise and **38.67 s** on Layout 11 counterclockwise. [Field review and per-crossing evidence](docs/testing/field-evidence/#candidate-55-video-review) |
| Repeated live-sign validation | **103 of 105 runs** completed three laps and a perpendicular park. [Run results](docs/testing/german-final.md#validation-runs) |
| International Final Surprise Rule campaign | **32 three-lap finishes with parking in 42 powered sessions** across 11 layouts and multiple development builds. [Campaign ledger](docs/testing/b53/#full-obstacle-field-campaign) |
| Candidate 53 qualification | **19 of 22 powered sessions** ended in a three-lap finish with parking, across 10 layouts. In the planned eight-layout block, **15 of 16 scheduled starts** parked and we stopped one during an observation hold. All **89 of 89 checked gate decisions** matched the required passing side, including **15 of 15 at modified signs**. [Candidate 53 results and package check](docs/testing/b53/#candidate-53-qualification) |
| Planned Surprise Rule layout block | **288 of 288** reconstructed sign crossings matched the layout cards across all 16 completed drives. The tally includes the Candidate 55 retry of the held Candidate 53 start. [Start matrix, pose samples and checker](docs/testing/planned-obstacle/) |
| Open placement campaign | All **64 planned placements** finished. The Candidate 53 archive names the Open base package used for the final six placements, which finished in 15.49–15.98 s. [Open field records](docs/testing/international-integration.md#open-field-qualification) |

On Layout 07, the same short red sign called for a left-side pass in both directions. Candidate 53 locked the lane 40 cm from the outer wall clockwise and 80 cm counterclockwise, then parked after three laps in **31.57 s** and **38.05 s**. On a separate eight-sign course, Optical Motion Tracking confirmed all **24 physical crossings** on the required side. [Layout 07 records](docs/testing/b53/#modified-sign-decisions) · [Optical passing and clearance check](docs/testing/field-evidence/#physical-passing-sides)

The desktop checks match the downloadable archives and their calibration to the field records. The nine common controller checks cover modified signs, observation holds, recovery and command expiry. Two additional checks run the Candidate 55 resolver with substituted sensor observations to confirm that it selects a supported seat and holds the conflict when observations disagree or expire. [Run the checks](REPRODUCE.md#check-the-competition-application-on-a-desktop)

## Build and verification

| What you want to do | Which files to use |
| --- | --- |
| Build and set up the car | The [rebuild and acceptance guide](docs/operations/rebuild-and-acceptance.md) links the parts, assembly order, CAD, wiring, empty-SD-card setup and sensor checks. The fitter uses [recorded calibration inputs](docs/operations/rebuild-and-acceptance.md#check-the-fitter-on-recorded-inputs). |
| Start the competition application | Follow the [setup and recorded launch steps for either candidate](docs/testing/b53/#repeat-a-field-start). |
| Check the Surprise Rule | Use the [driven sign results](docs/testing/international-integration.md#live-height-and-colour-during-driving) and the [Candidate 53 gate table](docs/testing/b53/occupied-gates.csv). |
| Repeat the west-bay timing drive | Use the [west-bay reference procedure](docs/setup.md#repeating-the-unloaded-west-bay-trial). The reference drive completes three laps and parallel-parks in 46.24 s. |
| Trace the 103 finishes from 105 physical live-sign drives | Use the [validation records](docs/testing/german-final.md) and [recorded launch settings](docs/testing/REPRODUCING.md#matching-the-validation-settings). This profile uses the original motor and perpendicular parking. |
| Check parking repeatability and the third-lap handoff | Use the [119 standalone parking trials](docs/testing/parallel-parking.md#recorded-bay-test-outcomes) and the [full-run parking examples](docs/testing/international-integration.md#full-run-validation). |
| Follow the Open film | Use the [wall-observation walkthrough](video/#open-film-and-wall-evidence) and the [measured lane changes](docs/testing/open-layout-matching.md#recorded-route-changes). |
| Check the six-sign drive and parking results | Use the [film observations](video/#obstacle-film-and-sensor-evidence) and [field timings](docs/testing/international-integration.md#physical-signs-and-bay-dividers). |
| Check the Layout 08 Matrix study | Extract the [Layout 08 reader kit](models/simulink/layout-08/Layout-08-reader-kit.zip). Its README shows how to recalculate the nine controlled crossings in MATLAB and rebuild the saved first-approach prediction in Simulink. [Study and results](README.md#changing-the-route-through-an-empty-gate) |
| Rerun the whole-course MathWorks studies | Extract the [MATLAB project](models/simulink/Carltron-Matrix-MATLAB-Project.zip). Run the six paired missions and six visibility cases in Simulink, then audit the five saved moving drives. [Full native verification](models/simulink/REPRODUCE.md#regenerate-the-result-in-matlab) · [One matched mission](models/simulink/REPRODUCE.md#rerun-the-headline-pair-in-simulink) |
