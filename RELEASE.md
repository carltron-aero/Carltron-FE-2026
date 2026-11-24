# International Final edition 1.2

[Engineering journal](README.md#journal-contents) · [PDF](docs/Carltron-Engineering-Journal-2026.pdf) · [Check the results and repeat a drive](REPRODUCE.md)

Edition 1.2 brings together the challenge videos, the moving Matrix audit and the Raspberry Pi installation and commissioning procedures. The desktop check recounts the campaign results, verifies the filmed runs' timings and reruns a recorded passing decision with the packaged planner. The release manifest identifies the journal, models, wiring, software and evidence as one set of files.

## Choose the configuration

| What you want to do | Which files to use |
| --- | --- |
| Build and set up the car | Use the [fitted parts list](docs/components.md), [assembly sequence](docs/operations/chassis-assembly.md), [CAD](models/) and [mainboard files](schemes/). The [Pi setup](config/pi5/) covers drivers and connections. |
| Start with the onboard sensors | Use the [Open or Obstacle commissioning procedure](docs/setup.md#commissioning-on-a-live-field) with the [packaged planner and controller](src/competition/). The Pi detects the mode and receives the start signal locally. |
| Repeat the west-bay timing drive | Use the [west-bay reference procedure](docs/setup.md#repeating-the-unloaded-west-bay-trial). The reference drive completes three laps and parallel-parks in 46.24 s. |
| Trace the 103 finishes from 105 physical live-sign drives | Use the [validation records](docs/testing/german-final.md) and [recorded launch settings](docs/testing/REPRODUCING.md#matching-the-validation-settings). This profile uses the original motor and perpendicular parking. |
| Check parking repeatability and the third-lap handoff | Use the [119 standalone parking trials](docs/testing/parallel-parking.md#recorded-bay-test-outcomes) and the [full-run parking examples](docs/testing/international-integration.md#full-run-validation). |
| Follow the Open film | Use the [wall-observation walkthrough](video/#open-film-and-wall-evidence) and the [measured lane changes](docs/testing/open-layout-matching.md#recorded-route-changes). |
| Check the six-sign drive and parking results | Use the [film observations](video/#obstacle-film-and-sensor-evidence) and [field timings](docs/testing/international-integration.md#physical-signs-and-bay-dividers). |
| Run the MathWorks evidence checks | Extract the [MATLAB project](models/simulink/Carltron-Matrix-MATLAB-Project.zip). Verify the simulated missions or recompute the physical virtual-sign passages from the recorded inputs. [Award guide](models/simulink/REPRODUCE.md) |

## Identify this edition

Download or clone this repository. From its top-level folder, run the following command with Python 3.12.

```sh
python tools/check_release.py
```

The command prints the edition name, the number of verified files and a SHA-256 fingerprint for the [file manifest](release-manifest.json). The same fingerprint identifies the same set of files in a Git checkout or a downloaded ZIP. A missing or changed file is reported by path. The separate [evidence check](REPRODUCE.md#check-the-published-results-on-a-desktop) recalculates results from those files.
