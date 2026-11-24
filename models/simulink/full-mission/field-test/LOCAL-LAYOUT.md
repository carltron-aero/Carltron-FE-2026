# Run a newly drawn field layout

The layout editor sends a scenario to MATLAB on the same computer. Each run rebuilds the native Simulink mission with the chosen positions, colours, direction and sensor options. The archived competition controller receives the generated scans and frames as the simulated car moves. The replay and independent geometric score are produced from that new run.

## Start the local editor

Use the Python 3.12 environment selected for MATLAB, with NumPy, OpenCV and Pillow available. Start in this `field-test` folder and supply the path to the installed MATLAB executable. On Windows, for example:

```powershell
python run_layout_server.py --matlab "C:\Program Files\MATLAB\R2026b\bin\matlab.exe" --output .\local-missions
```

Open the loopback address printed by the runner. Default port is 8792. Set the direction, then use the map to place red and green pillars. The chosen test family has one required witness slot on the first straight and up to four positions on two further straights. The bay stays clear. Single pillars can occupy either row. When a straight has two pillars, their longitudinal separation is one metre. The seed controls repeatable sensor noise and the randomise button.

Select **Run in Simulink**. MATLAB runs in the background and the page opens a newly generated replay when the result is ready. The output folder retains the scenario, MATLAB log, native model, trajectories, steering-scope signals and per-case score. For batch testing use the [MATLAB entry point](SENSOR-MISSION.md#reproduce).

This editor serves only the local computer. The replay itself consists of static HTML, JavaScript and images. GitHub Pages can host a published copy of those static files. Running a new layout requires a MATLAB runner.
