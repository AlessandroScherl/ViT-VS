"""Run chosen starting poses of the paper's simulation experiment (Table I) with the upstream controllers.

The poses, controllers, stopping rule and convergence flag are the ones of ibvs/src/vitvs_v2.py (or
ibvs_standard.py for sift/orb/akaze). This driver only replaces main(): it runs a subset of the 500 poses, saves
every trial at once, and records the simulated and wall-clock time of every control step.

--step DT (seconds) runs the simulation in lock-step: Gazebo stands still while a control step is computed and then
advances by exactly DT with the previous command, which is what a controller with a period of DT sees. The new command
is then applied by the authors' velocity node class, called directly. Without --step the simulation runs in real time
and the control rate is whatever the computer reaches.

usage: run_trials.py --method dino|dino_norot|sift|orb|akaze --indices 0,17,... --out DIR [--perturbed MODELS_DIR]
"""
import argparse
import json
import os
import time

import numpy as np
import rospy
import torch
import yaml
from PIL import Image
from gazebo_msgs.srv import DeleteModel, GetWorldProperties, SpawnModel
from geometry_msgs.msg import Pose
from tf.transformations import quaternion_from_euler

FRAME = 1 / 30  # camera period in simulated time
DESIRED_POSITION = np.array([0, 0, 0.61])
DESIRED_ORIENTATION = np.array([0, 0.7071068, 0, 0.7071068])
# order of the tuple returned by Controller.run()
FIELDS = ['final_position', 'final_quaternion', 'converged', 'position_error', 'orientation_error',
          'position_history', 'orientation_history', 'iterations', 'lowest_position_error',
          'lowest_orientation_error', 'average_velocities', 'velocity_mean_100', 'velocity_mean_10',
          'velocity_x', 'velocity_y', 'velocity_z', 'velocity_roll', 'velocity_pitch', 'velocity_yaw']


def sample_poses(vs, config):
    """The 500 starting poses of main() in the upstream script: same seeds, same order of random calls."""
    circles = config['num_circles']
    per_circle = config['num_samples'] // circles
    total = circles * per_circle
    torch.manual_seed(121)
    np.random.seed(41)
    positions = vs.sample_camera_positions(np.array([1.2, 1.2, 0.3]), total, DESIRED_POSITION)
    focal = vs.sample_focal_points_original(total, np.array([0.0, 0.0, 0.01]), circles, config['circle_radius_aug'])
    matrices, _ = vs.calculate_look_at_orientation(positions, focal)
    return positions, vs.apply_z_axis_rotation(matrices, circles, per_circle)


def swap_poster(models_dir, number):
    """manage_gazebo_models() for an arbitrary model number and folder."""
    world = rospy.ServiceProxy('/gazebo/get_world_properties', GetWorldProperties)()
    for name in world.model_names:
        if name.startswith('resized'):
            rospy.ServiceProxy('/gazebo/delete_model', DeleteModel)(name)
    with open(os.path.join(models_dir, f'viso{number}', 'model.sdf')) as f:
        xml = f.read()
    pose = Pose()
    pose.position.z = 0.005
    q = quaternion_from_euler(1.5708, 0, 1.5708)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
    reply = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)(f'resized{number}', xml, '', pose, 'world')
    if not reply.success:
        raise RuntimeError(reply.status_message)


class Lockstep:
    """Advance the paused world and wait for the camera images of the time reached."""

    def __init__(self, controller_class):
        from gazebo_vel_broadcaster import GazeboBroadcaster
        from vitvs_lockstep.srv import StepWorld
        rospy.wait_for_service('/vitvs/step_world', timeout=30)
        self.service = rospy.ServiceProxy('/vitvs/step_world', StepWorld, persistent=True)
        self.broadcaster = GazeboBroadcaster()
        self.stamps = {'rgb': 0.0, 'depth': 0.0}
        self.late = 0
        self.now = 0.0
        for kind in self.stamps:
            self._record_stamps(controller_class, kind)
        rospy.sleep = self.sleep

    def _record_stamps(self, controller_class, kind):
        callback = getattr(controller_class, f'image_callback_{kind}')

        def stamped(controller, msg):
            callback(controller, msg)
            self.stamps[kind] = msg.header.stamp.to_sec()

        setattr(controller_class, f'image_callback_{kind}', stamped)

    def step(self, seconds):
        self.now = self.service(int(round(seconds * 1000))).sim_time
        limit = time.time() + 2.0
        while min(self.stamps.values()) < self.now - FRAME - 0.002:
            if time.time() > limit:
                self.late += 1
                break
            time.sleep(0.0005)

    def sleep(self, seconds):
        for _ in range(int(round(seconds * 10))):
            self.step(0.1)

    def apply(self, twist):
        self.broadcaster.velCallback(twist)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--method', default='dino', choices=['dino', 'dino_norot', 'sift', 'orb', 'akaze'])
    parser.add_argument('--indices', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--config', required=True)
    parser.add_argument('--perturbed', default='')
    parser.add_argument('--step', type=float, default=0, help='control period in lock-step, s (0: real time)')
    parser.add_argument('--fast', action='store_true', help='vectorised matching, no debug figure per step')
    parser.add_argument('--deadline', type=float, default=0, help='start no trial after this Unix time')
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)

    dino = args.method.startswith('dino')
    if dino:
        import vitvs_v2 as vs
    else:
        import ibvs_standard as vs

    with open(args.config) as f:
        config = yaml.safe_load(f)
    rospy.init_node('visual_servoing_inference', anonymous=True)
    positions, orientations = sample_poses(vs, config)
    if args.fast:
        vs.Controller.visualize_correspondences_with_lines = lambda *unused: None
    lockstep = Lockstep(vs.Controller) if args.step else None
    extra = {} if dino else {'method': args.method}
    controller = vs.Controller(DESIRED_POSITION, DESIRED_ORIENTATION, args.config, **extra)

    if lockstep:
        lockstep.sleep(0.5)
    if args.fast and dino:
        import fast_matching
        size = (controller.dino_input_size,) * 2
        report = fast_matching.check(controller.desc, vs.chunk_cosine_sim, Image.open(controller.image_path).resize(size),
                                     controller.latest_pil_image.resize(size))
        print('[trials] vectorised vs upstream matching: descriptor difference %.2g, similarity difference %.2g, '
              'same nearest neighbours: %s' % report, flush=True)
        type(controller.desc)._log_bin = fast_matching.log_bin
        vs.chunk_cosine_sim = fast_matching.cosine_sim
        fast_matching.remember_goal(controller.desc)

    clock = []
    publish = controller.publish_twist

    def timed_publish(v_c):
        if lockstep:
            # the simulation moves on with the old command while the new one is computed
            lockstep.step(args.step)
            sent = []
            controller.pub.publish = sent.append
            publish(v_c)
            lockstep.apply(sent[0])
            clock.append((lockstep.now, time.time()))
        else:
            publish(v_c)
            clock.append((rospy.get_time(), time.time()))

    controller.publish_twist = timed_publish

    for i in [int(n) for n in args.indices.split(',')]:
        if args.deadline and time.time() > args.deadline:
            print('[trials] deadline reached, stopping', flush=True)
            break
        if args.perturbed:
            swap_poster(args.perturbed, i + 1)
            rospy.sleep(1)
        if args.method == 'dino':
            pose = vs.find_and_set_best_pose(controller, positions[i], orientations[i])
        else:
            pose = (positions[i], orientations[i])
            vs.set_camera_pose(*pose)
            rospy.sleep(1)
        clock.clear()
        trial = dict(zip(FIELDS, controller.run()))
        steps = np.array(clock).reshape(-1, 2)
        sim, wall = (steps[-1] - steps[0]) if len(steps) > 1 else (0.0, 0.0)
        np.savez_compressed(os.path.join(args.out, f'trial_{i:03d}.npz'), index=i, clock=steps,
                            lockstep=args.step, late_images=lockstep.late if lockstep else 0,
                            initial_position=pose[0], initial_quaternion=pose[1], sampled_quaternion=orientations[i],
                            reference_error=[controller.initial_error_translation, controller.initial_error_rotation],
                            **trial)
        row = {'index': i, 'method': args.method, 'perturbed': bool(args.perturbed),
               'converged': bool(trial['converged']), 'pos_err_mm': round(float(trial['position_error']) * 10, 2),
               'rot_err_deg': round(float(trial['orientation_error']), 3), 'iterations': int(trial['iterations']),
               'sim_s': round(float(sim), 1), 'wall_s': round(float(wall), 1),
               'rtf': round(float(sim / wall), 3) if wall else None, 'lockstep_s': args.step,
               'late_images': lockstep.late if lockstep else 0}
        with open(os.path.join(args.out, 'trials.jsonl'), 'a') as f:
            f.write(json.dumps(row) + '\n')
        print('[trial] ' + json.dumps(row), flush=True)


if __name__ == '__main__':
    main()
