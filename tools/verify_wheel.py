"""Check packaged resources from a wheel outside the source import path."""

import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

root = Path(__file__).resolve().parents[1]
wheels = sorted((root / "dist").glob("robotstudio_ai-*.whl"), key=lambda p: p.stat().st_mtime)
if not wheels:
    raise SystemExit("Build a wheel first: python -m build --wheel --no-isolation")
scratch = root / ".cache" / "wheel-check"
scratch.mkdir(parents=True, exist_ok=True)
with tempfile.TemporaryDirectory(dir=scratch) as temporary:
    target = Path(temporary)
    with zipfile.ZipFile(wheels[-1]) as wheel:
        wheel.extractall(target)
    command = """
import sys
from pathlib import Path
sys.path.insert(0, sys.argv[1])
import robotstudio_ai
from robotstudio_ai.settings import load_settings, generic_config_path
from robotstudio_ai.core.kinematics import TreeKinematics
import numpy as np
assert Path(robotstudio_ai.__file__).is_relative_to(sys.argv[1])
assert generic_config_path().is_relative_to(sys.argv[1])
settings, model = load_settings(generic_config_path())
actual = TreeKinematics().forward(model, [0]*6, settings.robot.tool_link)
np.testing.assert_allclose(actual.tcp[:3,3], [.85,0,.30], atol=1e-12)
from robotstudio_ai.core.inverse_kinematics import BoundedIK
from robotstudio_ai.core.collision import FCLSceneChecker
from robotstudio_ai.core.scene import SceneDocument, SceneManager, SceneRobot
from robotstudio_ai.core.schema import JointState
from robotstudio_ai.core.transforms import matrix_pose
from robotstudio_ai.core.project_io import SceneProject, save_project, load_project
from robotstudio_ai.scene_profiles import source_from_settings
robot = SceneRobot(source=source_from_settings(settings,model),
    joints=JointState(names=tuple(j.name for j in model.active_joints),positions=(0,)*6),
    tool_link=settings.robot.tool_link)
scene = SceneDocument(robot=robot)
manager = SceneManager(scene)
checker = FCLSceneChecker(model,scene,manager.token())
assert checker.check([0]*6).clear
assert checker.check_edge([0]*6,[.01,0,0,0,0,0]).clear
assert BoundedIK().solve(model,matrix_pose(actual.tcp),[0]*6,robot.tool_link).success
from robotstudio_ai.core.motion_planning import RRTConnectPlanner, validate_path
from robotstudio_ai.core.trajectory import (QuinticTimeParameterizer,
    preview_motion_limits, validate_trajectory)
plan=RRTConnectPlanner().plan(model,scene,manager.token(),[0]*6,[.1,0,0,0,0,0])
assert plan.success and plan.validation.valid
assert validate_path(plan.path,model,scene,manager.token()).valid
trajectory=QuinticTimeParameterizer().parameterize(plan.path,model,preview_motion_limits(model))
assert validate_trajectory(trajectory,model,scene,manager.token(),expected_path=plan.path).valid
assert trajectory.duration_s>0
assert trajectory.evaluate(trajectory.duration_s).positions==(.1,0,0,0,0,0)
file=Path(sys.argv[1])/'scene.rsai'
save_project(file,SceneProject(scene=scene))
assert load_project(file,Path(sys.argv[1])/'assets').scene == scene
print('Wheel verified:', robotstudio_ai.__version__, model.name)
"""
    subprocess.run([sys.executable, "-I", "-c", command, str(target)], cwd=target, check=True)
