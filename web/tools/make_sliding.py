"""Build the "sliding force" demo scene from the prostate-biobot project's own scenes.

For each press case (the project's test-case generator: farthest-point surface vertices,
force along the inward normal):
  1. run the project's forward scene (hardware model) -> marker positions and chamber pressures
     (what the sensors would read), and where the press really is;
  2. ask the project's neural network for its first guess of the contact point;
  3. build the project's inverse scene  scene/localization/scene_spherical_sliding.py  with those
     readings, the first guess and the tuned parameters, and write it out as XML (dump_scene.py);
  4. run that inverse scene natively -> the reference result the page must match.
Each step calls the project's own experiment driver (see DRIVER), as its run_worker() does.

The cases share one XML: the per-case numbers become @@tokens@@ filled in by the page from
scenes/sliding.json.

Run from anywhere:
  SOFA_ROOT=~/workspace/sofa/build \
  PYTHONPATH=~/workspace/sofa/build/lib/python3/site-packages:~/workspace/prostate-biobot/src \
  ~/venv/bin/python make_sliding.py [number of cases to generate] [work dir]
Nothing in the prostate-biobot project is written to; run outputs go to the work dir.
"""
import importlib.util
import json
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

BIOBOT = Path.home() / "workspace" / "prostate-biobot"
MESHES = BIOBOT / "assets" / "meshes" / "active_phantom_1"
SCENES = Path(__file__).resolve().parents[1] / "scenes"
DRIVER = BIOBOT / "scripts" / "localization" / "sim_experiment" / "autotest_sim_spherical_localization.py"
SHOW = 5                           # presses kept for the demo, out of those generated
CHECK = (1, 10, 50, 100)           # steps whose result is kept as the reference, plus the last one
FILES = {                          # project file -> name in scenes/
    "phantom_volumetric.vtk": "sliding_volume.vtk",
    "prostate.stl": "phantom_visual.stl",
    "inner_0.stl": "phantom_chamber_0.stl",
    "inner_1.stl": "phantom_chamber_1.stl",
    "inner_2.stl": "phantom_chamber_2.stl",
    "prostate_spar.spar": "sliding_surface.spar",
}


def run_case(index, test_id, force, work):
    """One case, in its own process, following run_worker() of the project's experiment driver
    scripts/localization/sim_experiment/autotest_sim_spherical_localization.py step by step."""
    import Sofa.Core
    import Sofa.Simulation
    import torch
    from dump_scene import dump

    spec = importlib.util.spec_from_file_location("driver", DRIVER)
    driver = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(driver)

    out = work / f"case_{index}"
    out.mkdir(parents=True, exist_ok=True)

    # 1. forward simulation (hardware scene): sensor readings and the true contact point
    truth = driver.run_forward_simulation(test_id, force, output_dir=out, seed=index)
    markers = np.loadtxt(out / "key_points_output.txt")
    pressures = np.loadtxt(out / "chamber_pressures_output.txt")

    # 2. first guess of the neural network, as a point on the rest surface -> (theta, phi)
    features = np.concatenate([(markers - driver._load_rest_kp()).flatten(), pressures]).astype(np.float32)
    model, scaler_x, scaler_y = driver.load_ml_components()
    with torch.no_grad():
        predicted = scaler_y.inverse_transform(model(torch.tensor(scaler_x.transform(features.reshape(1, -1)))).numpy()).flatten()
    guess = predicted[:3]
    theta, phi = driver._mesh_pos_to_theta_phi(guess, str(MESHES / "prostate_spar.npz"))

    # 3. the sliding scene with the project's tuned parameters, written out as XML, then run
    config = driver.get_best_config()
    config.update(init_theta=float(theta), init_phi=float(phi))
    steps = int(config["num_steps_sliding"])
    scene_kwargs = {"flag_iterational": True, "flag_print": False, "seed": 42, "dynamic_cooling": False,
                    **config, "output_dir": str(out)}                 # as run_sliding_refinement_simulation()
    root = Sofa.Core.Node("root")
    driver.createScene_spherical(root, **scene_kwargs)
    root.dt.value = scene_kwargs.get("dt", 0.01)
    paths = {}
    xml, skipped = dump(root, lambda p: paths.setdefault(Path(p).name, p) and FILES[Path(p).name])
    (out / "scene.scn").write_text(xml)

    Sofa.Simulation.init(root)
    actuator = root.solver_node.volume_node.force_point_node.MovingForce
    trace = {}
    for step in range(1, steps + 1):
        Sofa.Simulation.animate(root, root.dt.value)
        if step in CHECK or step == steps:
            trace[step] = {"location": np.array(actuator.currentLocation.value, dtype=float).ravel().tolist(),
                           "force": np.array(actuator.currentForces.value, dtype=float).ravel().tolist()}
    (out / "case.json").write_text(json.dumps({
        "test_id": test_id, "force": force, "truth": np.array(truth).tolist(), "guess": guess.tolist(),
        "steps": steps, "trace": trace, "skipped": skipped, "paths": paths}))


def template_of(xml_text):
    """The dumped scene adapted for the page, with the per-case numbers taken out.
    Returns (template text, {token: value})."""
    root = ET.fromstring(xml_text)
    values = {}

    def token(element, attribute, name):
        values[name] = element.get(attribute)
        element.set(attribute, f"@@{name}@@")

    parents = {child: parent for parent in root.iter() for child in parent}
    for e in list(root.iter()):
        if e.tag == "MetisOrderingMethod":               # Metis is not in the browser build; SOFA's default ordering is used
            parents[e].remove(e)
        elif e.tag == "Node" and e.get("name") == "measure_node":   # volume read-out, used by no other component
            parents[e].remove(e)
        elif e.tag == "OglModel":                        # the page draws surfaces tagged webVisual
            node = parents[e]
            at = list(node).index(e)
            node.remove(e)
            node.insert(at, ET.Element("MeshTopology", {"src": "@visualMeshLoader"}))
            node.insert(at + 1, ET.Element("MechanicalObject", {"template": "Vec3", "tags": "webVisual"}))
            for mapping in node.findall("BarycentricMapping"):
                mapping.set("isMechanical", "false")
        elif e.tag == "VisualStyle":
            e.set("displayFlags", "showVisualModels hideBehaviorModels hideForceFields hideInteractionForceFields hideCollisionModels")
        if e.tag == "MechanicalObject":                  # the page shows the points it is asked to (markers in the .json)
            for attribute in ("showObject", "showObjectScale", "showColor"):
                e.attrib.pop(attribute, None)
        if e.get("showForce"):                           # likewise the force arrow
            e.set("showForce", "0")
        for attribute in ("multithreading", "parallelInverseProduct"):   # one thread in the browser
            if e.get(attribute):
                e.set(attribute, "0")
    for e in root.iter("PositionEffector"):
        token(e, "indices", "markerIndices")
        token(e, "effectorGoal", "markerTargets")
    for e in root.iter("MechanicalObject"):
        if e.get("name") == "target_node_mo":
            token(e, "position", "targetPoints")
    for node in root.iter("Node"):
        for e in node.findall("SurfacePressureEffector"):
            token(e, "targetPressure", "pressure_" + node.get("name"))
    for e in root.iter("SphericalSlidingForceActuator"):
        token(e, "initTheta", "startTheta")
        token(e, "initPhi", "startPhi")
    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode"), values


def main():
    n_cases = int(sys.argv[1]) if len(sys.argv) > 1 else 20
    work = Path(sys.argv[2] if len(sys.argv) > 2 else "/tmp/make_sliding")
    work.mkdir(parents=True, exist_ok=True)

    from prostate_biobot.validation.localization.test_case_generator import generate_test_cases
    cases = generate_test_cases(MESHES / "prostate.stl", num_cases=n_cases, seed=0, fps_ratio=1.0,
                                max_force_magnitude=3e5, min_force_magnitude=5e4)   # magnitudes as the project's batch runs
    jobs = [] if "--reuse" in sys.argv else [subprocess.Popen([sys.executable, __file__, "--case", str(i), str(c[0]), json.dumps(list(c[1])), str(work)],
                             stdout=open(work / f"case_{i}.log", "w"), stderr=subprocess.STDOUT)
            for i, c in enumerate(cases)]
    for i, job in enumerate(jobs):
        if job.wait():
            sys.exit(f"case {i} failed, see {work}/case_{i}.log")

    template, out_cases = None, []
    for i in range(n_cases):
        info = json.loads((work / f"case_{i}" / "case.json").read_text())
        text, values = template_of((work / f"case_{i}" / "scene.scn").read_text())
        if template is None:
            template, first = text, info
        elif text != template:
            sys.exit(f"case {i}: the scene differs from case 0 in more than the per-case numbers")
        final = info["trace"][str(info["steps"])]["location"]
        if not np.all(np.isfinite(final)):                 # the native run itself diverged: not shown in the demo
            print(f"case {i}: vertex {info['test_id']}, |force| {np.linalg.norm(info['force']):.0f}: "
                  "the native run ends in NaN; left out")
            continue
        error = float(np.linalg.norm(np.array(final) - np.array(info["truth"])))
        first_error = float(np.linalg.norm(np.array(info["guess"]) - np.array(info["truth"])))
        print(f"case {i}: vertex {info['test_id']}, |force| {np.linalg.norm(info['force']):.0f}, "
              f"truth {np.round(info['truth'], 2)}, first guess off by {first_error:.2f} mm, "
              f"estimate {np.round(final, 2)}, error {error:.2f} mm after {info['steps']} steps")
        out_cases.append({"error": error, "firstError": first_error, "values": values, "truth": info["truth"], "guess": info["guess"],
                          "appliedForce": info["force"], "steps": info["steps"], "reference": info["trace"]})

    import trimesh
    centre = np.asarray(trimesh.load(MESHES / "prostate.stl").vertices).mean(axis=0)
    # The demo shows the SHOW presses that end closest to the true contact, widest slide first.
    out_cases = sorted(sorted(out_cases, key=lambda c: c["error"])[:SHOW], key=lambda c: -c["firstError"])
    for number, case in enumerate(out_cases, 1):
        print(f"shown as press {number}: first guess off by {case['firstError']:.2f} mm, ends {case['error']:.2f} mm from the true contact")
        case["label"] = f"press {number}"
        # look at the pressed side: from outside the contact, turned a little so the force arrow is not seen end-on
        out = np.array(case["truth"]) - centre
        out /= np.linalg.norm(out)
        side = np.cross([0.0, 0.0, 1.0], out)
        side = side / np.linalg.norm(side) if np.linalg.norm(side) > 1e-6 else np.array([1.0, 0.0, 0.0])
        case["camera"] = (out + 0.45 * side + np.array([0.0, 0.0, 0.25])).round(3).tolist()
        del case["error"], case["firstError"]

    header = (
        '<?xml version="1.0"?>\n'
        "<!-- Contact localization by a sliding force on the active prostate phantom.\n"
        "     Written by web/tools/make_sliding.py from the prostate-biobot project's inverse scene\n"
        "     scene/localization/scene_spherical_sliding.py (hardware model, SphericalSlidingForceActuator).\n"
        "     @@tokens@@ are the readings of one recorded press, filled in from sliding.json.\n"
        "     Left out: " + ", ".join(sorted({s[s.index("(") + 1:-1] for s in first["skipped"]})) + ",\n"
        "     MetisOrderingMethod (not in the browser build), measure_node (volume read-out),\n"
        "     and the showObject / showForce debug drawing (the page draws the markers named in sliding.json).\n"
        "     The Python CavityPressureController of each chamber is replaced by a step rule in sliding.json. -->\n")
    (SCENES / "sliding.scn").write_text(header + template + "\n")
    for name, path in first["paths"].items():
        shutil.copyfile(path, SCENES / FILES[name])

    chambers = sorted(k[len("pressure_"):] for k in out_cases[0]["values"] if k.startswith("pressure_"))
    volume = "solver_node/volume_node/"
    config = {
        "title": "Contact localization by a sliding force (active prostate phantom)",
        "up": "z",
        "camera": [0.6, 1.5, 0.5],
        "smooth": True,
        "color": "#d9a08c",
        "opacity": 0.55,
        "drag": False,
        "pullStiffness": 0,
        # each chamber's CavityPressureController: force-field pressure = effector pressure - 1 atm
        "stepRules": [{"to": [volume + c + "/pressure_force", "pressure"], "from": [volume + c + "/pressure", "pressure"],
                       "scale": 1, "add": -1e5} for c in chambers],
        "markers": [
            {"label": "estimated contact (sliding force)", "color": "#ff4d4d", "size": 0.035,
             "path": volume + "force_point_node/MovingForce", "data": "currentLocation",
             "arrowData": "currentForces"},
            {"label": "true contact", "color": "#4dff88", "size": 0.035, "case": "truth"},
            {"label": "first guess (neural network, computed beforehand)", "color": "#ffd24d", "size": 0.025, "case": "guess"},
            {"label": "marker readings (targets)", "color": "#ffffff", "size": 0.018,
             "path": "target_node/target_node_mo", "data": "position"},
        ],
        "distance": {"from": 0, "to": 1, "label": "estimate to true contact"},
        "cases": out_cases,
    }
    (SCENES / "sliding.json").write_text(json.dumps(config, indent=1) + "\n")
    print("wrote", SCENES / "sliding.scn", "and sliding.json;", len(out_cases), "cases")


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    if len(sys.argv) > 1 and sys.argv[1] == "--case":
        run_case(int(sys.argv[2]), int(sys.argv[3]), json.loads(sys.argv[4]), Path(sys.argv[5]))
    else:
        main()
