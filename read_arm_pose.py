#!/usr/bin/env python3
"""Read the joint positions and the end-effector pose of both AGIBOT G2 arms. Read-only.

The script only reads. It never changes the control mode and never sends a command, so it can run
at any time, next to any other controller. GDK Python API only (no ROS).

Each sample prints, for each arm:
  - the 7 joint positions, idx21..idx27 (left) and idx61..idx67 (right), in rad and deg;
  - the end-effector pose in base_link: position (m), quaternion (x, y, z, w) and roll/pitch/yaw.
    The pose is the forward kinematics of the URDF at the measured joint positions. The waist
    sits between base_link and the arms, so the measured waist joints (and head, gripper) go into
    the model as well. The default end effector is the flange, arm_l_end_link / arm_r_end_link,
    which is the TCP of cartesian_torque_control_demo.py: its positions can be pasted into that
    script's TARGET_POSITION. --frames picks other URDF frames, e.g. the gripper base
    gripper_l_base_link / gripper_r_base_link.
    RPY convention: R = Rz(yaw) * Ry(pitch) * Rx(roll), the same as the GDK's TcpTransform.

It also prints the poses that the robot's motion controller reports itself
(get_motion_control_status().frame_poses, in base_link according to the GDK docs). When such a
frame has the same name as a URDF frame, the script prints the difference from the URDF pose,
which is a check of the URDF against the robot. Without frame_poses (e.g. the fake GDK) it says so.

Frames: base_link is the URDF root (x forward, y left, z up).

Run with the GDK environment, like the other scripts here, from this directory:
  python3 read_arm_pose.py [urdf_path] [--frames LEFT RIGHT] [--rate HZ] [--json]
Without urdf_path the confirmed G2 model of this repo is used,
g2_torque_subscriber/urdf/genie_g2_crs_omnipicker.urdf. An empty urdf_path ("") uses the URDF of
the robot model reported by the robot (G2_t2_crsB, NOT the right model).
  --rate HZ   read HZ times per second until Ctrl+C (default: read once and exit)
  --json      one JSON object per sample, one per line, instead of the tables
Exit code: 0 ok, 1 setup error (URDF, frame), 2 GDK read error or a state without the arm joints.
"""

import argparse
import json
import math
import os
import signal
import sys
import threading
import time

import numpy as np
import pinocchio as pin

URDF_DIR = "/home/agi/app/share/genie_robot_description/urdf"
# The G2 model confirmed for this robot (the robot's reported urdf_type is not the right one).
DEFAULT_URDF = os.path.join(os.path.dirname(os.path.abspath(__file__)), "g2_torque_subscriber",
                            "urdf", "genie_g2_crs_omnipicker.urdf")
ARMS = [
    "idx21_arm_l_joint1", "idx22_arm_l_joint2", "idx23_arm_l_joint3", "idx24_arm_l_joint4",
    "idx25_arm_l_joint5", "idx26_arm_l_joint6", "idx27_arm_l_joint7",
    "idx61_arm_r_joint1", "idx62_arm_r_joint2", "idx63_arm_r_joint3", "idx64_arm_r_joint4",
    "idx65_arm_r_joint5", "idx66_arm_r_joint6", "idx67_arm_r_joint7",
]
SIDES = {"left": slice(0, 7), "right": slice(7, 14)}   # slices of the 14-vectors in ARMS order
DEFAULT_FRAMES = ("arm_l_end_link", "arm_r_end_link")  # the flanges, after joint 7


class ArmKinematics:
    """Forward kinematics of the URDF. The arms and all other 1-DoF joints take measured values."""

    def __init__(self, urdf_path, frames):
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.data = self.model.createData()
        self.neutral = pin.neutral(self.model)
        self.arm_q = []
        for name in ARMS:
            if not self.model.existJointName(name):
                raise RuntimeError(f"URDF has no joint {name}")
            joint = self.model.joints[self.model.getJointId(name)]
            if joint.nq != 1:
                raise RuntimeError(f"joint {name} is not 1-DoF")
            self.arm_q.append(joint.idx_q)
        self.others = []  # (name, idx_q) of the non-arm 1-DoF joints: waist, head, gripper
        for jid in range(1, self.model.njoints):
            joint, name = self.model.joints[jid], self.model.names[jid]
            if joint.nq == 1 and name not in ARMS:
                self.others.append((name, joint.idx_q))
        self.waist = [name for name, _ in self.others if "body_joint" in name]
        self.frames = dict(zip(SIDES, frames))   # side -> URDF frame of its end effector
        for name in self.frames.values():
            if not self.model.existFrame(name):
                raise RuntimeError(f"URDF has no frame {name}")

    def frame_pose(self, name):
        """SE3 of a URDF frame in base_link, at the configuration of the last update()."""
        fid = self.model.getFrameId(name)
        pin.updateFramePlacement(self.model, self.data, fid)
        return self.data.oMf[fid]

    def update(self, by_name):
        """Run the forward kinematics on one state. Returns the 14 arm positions."""
        q = np.array([float(by_name[n]["position"]) for n in ARMS])
        qf = self.neutral.copy()
        for name, iq in self.others:
            s = by_name.get(name)
            if s is not None:
                qf[iq] = float(s["position"])
        qf[self.arm_q] = q
        pin.forwardKinematics(self.model, self.data, qf)
        return q


def pose_dict(placement):
    """Position, quaternion (x, y, z, w; w >= 0) and roll/pitch/yaw of an SE3."""
    rot = placement.rotation
    quat = pin.Quaternion(rot).coeffs()   # x, y, z, w
    if quat[3] < 0:
        quat = -quat                      # q and -q are the same rotation; print the w >= 0 one
    return {"position": placement.translation.tolist(), "quaternion_xyzw": quat.tolist(),
            "rpy": pin.rpy.matrixToRpy(rot).tolist()}


def _field(obj, name):
    """obj.name, or obj[name] for a dict (the binding returns some structs as dicts)."""
    return obj[name] if isinstance(obj, dict) else getattr(obj, name)


def robot_frames(status, kin):
    """Poses the motion controller reports (frame_poses), and their difference from the URDF.

    Returns a list of dicts. A frame whose name is also a URDF frame gets "urdf_diff_mm" (position)
    and "urdf_diff_deg" (rotation angle between the two orientations).
    """
    names = list(getattr(status, "frame_names", None) or [])
    poses = list(getattr(status, "frame_poses", None) or [])
    out = []
    for i, pose in enumerate(poses):
        name = names[i] if i < len(names) else f"frame_{i}"
        p, o = _field(pose, "position"), _field(pose, "orientation")
        pos = np.array([float(_field(p, k)) for k in "xyz"])
        quat = np.array([float(_field(o, k)) for k in "xyzw"])
        entry = {"name": name, "position": pos.tolist(), "quaternion_xyzw": quat.tolist()}
        norm = float(np.linalg.norm(quat))
        if kin.model.existFrame(name) and norm > 1e-6:
            ref = kin.frame_pose(name)
            ref_quat = pin.Quaternion(ref.rotation).coeffs()
            dot = min(1.0, abs(float(np.dot(quat / norm, ref_quat))))
            entry["urdf_diff_mm"] = float(np.linalg.norm(pos - ref.translation)) * 1000.0
            entry["urdf_diff_deg"] = math.degrees(2.0 * math.acos(dot))
        out.append(entry)
    return out


def sample(state, kin, status=None):
    """One reading as a dict, from a get_joint_states() frame (and the motion control status).

    Raises KeyError naming the arm joints the frame lacks.
    """
    by_name = {s["name"]: s for s in state["states"]}
    missing = [n for n in ARMS if n not in by_name]
    if missing:
        raise KeyError(f"the joint states miss the arm joints {missing}")
    q = kin.update(by_name)
    out = {"time": time.time(),
           "waist": {n: float(by_name[n]["position"]) for n in kin.waist if n in by_name},
           "missing_waist": [n for n in kin.waist if n not in by_name]}
    for side, sl in SIDES.items():
        frame = kin.frames[side]
        out[side] = {"joints": dict(zip(ARMS[sl], q[sl].tolist())), "frame": frame,
                     **pose_dict(kin.frame_pose(frame))}
    if status is not None:
        try:  # untested on the real binding: an unexpected layout must not stop the reading
            out["control_mode"] = int(_field(status, "control_mode"))
            out["robot_frames"] = robot_frames(status, kin)
        except (AttributeError, KeyError, TypeError, ValueError) as e:
            out["robot_frames_error"] = repr(e)
    return out


def vec(v, digits=4):
    return "[" + ", ".join(f"{x:+.{digits}f}" for x in v) + "]"


def print_sample(s):
    mode = s.get("control_mode")
    print(f"=== {time.strftime('%H:%M:%S', time.localtime(s['time']))}"
          + (f"  control mode {mode}" if mode is not None else ""))
    if s["waist"]:
        print("waist (rad): " + "  ".join(f"{n} {v:+.4f}" for n, v in s["waist"].items()))
    for side in SIDES:
        a = s[side]
        print(f"{side} arm")
        for name, pos in a["joints"].items():
            print(f"  {name:<20} {pos:+.4f} rad  {math.degrees(pos):+8.2f} deg")
        print(f"  end effector {a['frame']} in base_link")
        print(f"    position (m)         {vec(a['position'])}")
        print(f"    quaternion (x y z w) {vec(a['quaternion_xyzw'])}")
        print(f"    rpy (rad)            {vec(a['rpy'])}")
        print(f"    rpy (deg)            {vec([math.degrees(x) for x in a['rpy']], 2)}")
    if "robot_frames_error" in s:
        print("robot-reported poses: unreadable motion control status "
              f"({s['robot_frames_error']})")
        return
    frames = s.get("robot_frames")
    if frames is None:
        return
    if not frames:
        print("robot-reported poses: none (get_motion_control_status() has no frame_poses)")
        return
    print("robot-reported poses (get_motion_control_status().frame_poses, base_link)")
    for f in frames:
        diff = (f"vs URDF: {f['urdf_diff_mm']:.1f} mm, {f['urdf_diff_deg']:.2f} deg"
                if "urdf_diff_mm" in f else "no URDF frame of that name")
        print(f"  {f['name']:<20} position {vec(f['position'])}  "
              f"quaternion (x y z w) {vec(f['quaternion_xyzw'])}  {diff}")


def main():
    parser = argparse.ArgumentParser(
        description="Read the joint positions and end-effector poses of both G2 arms (read-only).")
    parser.add_argument("urdf_path", nargs="?", default=DEFAULT_URDF,
                        help="URDF of the robot (default: the confirmed genie_g2_crs_omnipicker; "
                             "\"\" uses the robot's reported urdf_type, not the right model)")
    parser.add_argument("--frames", nargs=2, metavar=("LEFT", "RIGHT"), default=DEFAULT_FRAMES,
                        help="URDF frames of the end effectors (default: %(default)s)")
    parser.add_argument("--rate", type=float, default=0.0,
                        help="read this many times per second until Ctrl+C (default: once)")
    parser.add_argument("--json", action="store_true", help="one JSON object per sample")
    args = parser.parse_args()
    if args.rate < 0 or not math.isfinite(args.rate):
        parser.error("--rate must be >= 0")

    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    log = sys.stderr if args.json else sys.stdout

    import agibot_gdk as gdk  # noqa: PLC0415  (here, so the functions above work without a GDK)

    gdk.gdk_init()
    try:
        robot = gdk.Robot()
        urdf = args.urdf_path
        if not urdf:
            name = robot.get_whole_body_status().get("urdf_type", "")
            if not name:
                print("urdf_type unavailable, pass the urdf path as argument", file=sys.stderr)
                return 1
            urdf = f"{URDF_DIR}/{name}/{name}.urdf"
            print(f"warning: using the robot's reported model {name}, which is NOT the confirmed "
                  "model of this robot", file=sys.stderr)
        try:
            kin = ArmKinematics(urdf, args.frames)
        except (RuntimeError, ValueError, OSError) as e:
            print(f"model {urdf}: {e}", file=sys.stderr)
            return 1
        print(f"urdf: {urdf}", file=log)

        warned = set()   # warnings already printed, once each in --rate mode
        while True:
            try:
                state = robot.get_joint_states()
            except (TimeoutError, ValueError, RuntimeError) as e:  # GDK read failures
                print(f"reading the joint states failed: {e}", file=sys.stderr)
                return 2
            try:  # optional: only the control mode and the robot-reported poses need it
                status = robot.get_motion_control_status()
            except (TimeoutError, ValueError, RuntimeError) as e:
                status = None
                if "status" not in warned:
                    print(f"warning: get_motion_control_status() failed ({e}); printing the URDF "
                          "poses only", file=sys.stderr)
                    warned.add("status")
            try:
                s = sample(state, kin, status)
            except KeyError as e:
                print(e.args[0] if e.args else e, file=sys.stderr)
                return 2
            if s["missing_waist"] and "waist" not in warned:
                print(f"warning: the joint states miss the waist joints {s['missing_waist']}; the "
                      "model takes them as 0, so the poses are off if the waist is not at 0",
                      file=sys.stderr)
                warned.add("waist")
            if args.json:
                print(json.dumps(s), flush=True)
            else:
                print_sample(s)
                sys.stdout.flush()
            if args.rate == 0 or stop.wait(1.0 / args.rate):
                return 0
    finally:
        gdk.gdk_release()


if __name__ == "__main__":
    sys.exit(main())
