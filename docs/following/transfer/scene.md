# Matched MuJoCo scenes

Call `Scene(directory)(scenario()["scene"])` once per trial in the evaluator.
It returns a fresh MuJoCo model, data and the production `Cube`.
Keep these three objects, the target script and the contact stream private.
Advance the cube with `cube.move((linear, angular), elapsed)` in simulation
seconds. Its centre is bounded by the resolved grid. Like a scripted
kinematic prop, it continues along its commanded path during robot contact.

The fixture loads `workshop_props.xml` and uses the workshop's 6 m model
extent to keep camera clip distances independent of the layout. The
Waffle Pi keeps its native footprint, drives and camera mounts. Each wall
is a 0.5 m high box, 2 mm thick, centred on its segment. The native
`Contacts` report identifies `wall_0`, `wall_1`, etc. in Lite input order.
The 10 cm cube can contact the robot as `follow_cube`. Its four visual faces
carry ArUco 0, the analogue of Lite's full-circle `blue` marker. The
physical footprints differ from Lite's circles.

## Inspect the seven starting views

In a [built ROS 2 workspace](../README.md#reproduce), run from the repository
root with Lite 0.2 and its dependencies installed and the checkout
mounted at `/lite`. The Lite dependency is
optional outside these experiments.

```sh
source install/setup.bash
python -m pip install --group transfer
export MUJOCO_GL=osmesa
python -m pytest -q docs/following/transfer/test_scene.py
python - <<'PY'
from pathlib import Path
import cv2
import mujoco
from robocell_lite.scenario import load
from docs.following.transfer.scene import Scene

build = Scene(Path("src/robocell_sim/models/waffle_pi"))
detector = cv2.aruco.ArucoDetector(
    cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
)
for path in sorted(Path("/lite/scenarios").glob("*.yaml")):
    model, data, cube = build(load(path)()["scene"])
    with mujoco.Renderer(model, 1080, 1920) as camera:
        camera.update_scene(data, camera="camera_rgb")
        print(path.stem, detector.detectMarkers(camera.render())[1])
PY
```

With the original seven Lite layouts, six starting views yield ID 0.
In `junction-hidden`, the target centre starts 0.7 m to the side and
0.924 m ahead of the RGB camera. Its bearing exceeds the horizontal
half-angle of about 35°. Account for this initial miss separately from
later wall occlusion. These static views check fixture setup only.
