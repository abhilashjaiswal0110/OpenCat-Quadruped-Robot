## Test the functions of the API Interface:
- allSkills.py
- testSkills.py
- ardSerialExample.py
- petoiRobotExample.py

To preview `petoiRobotExample.py` without connecting to a robot, run
`python previewExample.py` from this directory. The preview replaces the robot
API with simulated calls; it does not simulate motion or verify hardware.
To run `petoiRobotExample.py` and measurable robotic use cases against the live
Bittle X browser simulator, see `OpenCatPythonAPI/simulator/run_demo.py` and
`LOCAL_USAGE_GUIDE.md`.
Run `python petoiRobotExample.py` only after connecting and calibrating a
compatible robot: the example moves joints and plays a melody.

## The API application examples :
- hlw.py
- climbCeiling.py
- moveBySteps.py
- BittleHitKeyboard.py
- 