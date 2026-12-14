"""
Placo inverse kinematics in a separate process.

placo needs NumPy 2, but ROS 2 Jazzy's Python message bindings and Ubuntu's
OpenCV are built against NumPy 1, so they cannot share one interpreter.
pick_block.py runs on the system Python and uses PlacoClient, which starts this
file as a server under the project's .venv Python (which has NumPy 2, placo and
robokin). The two exchange one JSON object per line over stdin/stdout.

The client mirrors the parts of robokin's PlacoKinematics that the sorter uses:
joint_names, make_configuration, solve_goal and fk.
"""

import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np


def find_venv_python():
    """
    Return the Python that has placo installed: $SO101_IK_PYTHON, or the
    .venv/bin/python of the project (searched upward from this file and the
    current directory).
    """
    configured = os.environ.get('SO101_IK_PYTHON')
    if configured:
        return configured
    for start in (Path(__file__).resolve().parent, Path.cwd()):
        for folder in (start, *start.parents):
            python = folder / '.venv' / 'bin' / 'python'
            if python.is_file():
                return str(python)
    raise RuntimeError(
        'No .venv with placo found; run ./setup.sh or set SO101_IK_PYTHON')


class PlacoClient:
    """Drop-in stand-in for robokin's PlacoKinematics that runs it in .venv."""

    def __init__(self, urdf_path, frame, rot_weight):
        # Keep ROS's PYTHONPATH out so the venv's NumPy 2 stack loads cleanly.
        env = {key: value for key, value in os.environ.items() if key != 'PYTHONPATH'}
        self.process = subprocess.Popen(
            [find_venv_python(), str(Path(__file__).resolve()),
             str(urdf_path), frame, str(rot_weight)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=env)
        self.joint_names = self._receive()['joint_names']

    def _receive(self):
        line = self.process.stdout.readline()
        if not line:
            raise RuntimeError('The placo IK process stopped; see its error above')
        reply = json.loads(line)
        if 'error' in reply:
            raise RuntimeError(f"placo IK failed: {reply['error']}")
        return reply

    def _call(self, op, **args):
        self.process.stdin.write(json.dumps({'op': op, **args}) + '\n')
        self.process.stdin.flush()
        return np.array(self._receive()['result'], dtype=float)

    def make_configuration(self, joint_values):
        return self._call('make_configuration',
                          joints={name: float(value) for name, value in joint_values.items()})

    def solve_goal(self, seed, pose, n_iters):
        return self._call('solve_goal', seed=np.asarray(seed).tolist(),
                          pose=np.asarray(pose).tolist(), n_iters=int(n_iters))

    def fk(self, q):
        return self._call('fk', q=np.asarray(q).tolist())

    def close(self):
        if self.process.poll() is None:
            try:
                self.process.stdin.close()
                self.process.wait(timeout=5)
            except (OSError, subprocess.TimeoutExpired):
                self.process.kill()


def serve(urdf_path, frame, rot_weight):
    """Answer requests from PlacoClient until stdin closes."""
    # Keep the real stdout for replies, and send anything the libraries
    # print (from Python or C++) to stderr so it cannot corrupt the protocol.
    replies = os.fdopen(os.dup(1), 'w')
    os.dup2(2, 1)
    sys.stdout = sys.stderr

    def send(message):
        replies.write(json.dumps(message) + '\n')
        replies.flush()

    try:
        from robokin.placo import PlacoConfig, PlacoKinematics
        solver = PlacoKinematics(urdf_path, frame, PlacoConfig(rot_weight=rot_weight))
    except Exception as exc:
        send({'error': f'{type(exc).__name__}: {exc}'})
        return 1
    send({'joint_names': list(solver.joint_names)})

    for line in sys.stdin:
        request = json.loads(line)
        try:
            op = request['op']
            if op == 'make_configuration':
                result = solver.make_configuration(request['joints'])
            elif op == 'solve_goal':
                result = solver.solve_goal(
                    np.array(request['seed']), np.array(request['pose']),
                    n_iters=request['n_iters'])
            elif op == 'fk':
                result = solver.fk(np.array(request['q']))
            else:
                raise ValueError(f'unknown request {op!r}')
            send({'result': np.asarray(result, dtype=float).tolist()})
        except Exception as exc:
            send({'error': f'{type(exc).__name__}: {exc}'})
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(serve(sys.argv[1], sys.argv[2], float(sys.argv[3])))
    except KeyboardInterrupt:
        # Ctrl+C reaches this process too; pick_block.py reports the shutdown.
        raise SystemExit(130)
