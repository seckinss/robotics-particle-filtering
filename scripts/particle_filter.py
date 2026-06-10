#!/usr/bin/env python3
"""
Monte Carlo Localization (particle filter) node.

Bayesian filtering view
-----------------------
Prior      : particle distribution BEFORE prediction
Likelihood : sensor model  p(z | x_particle)
Posterior  : particle distribution AFTER update & resample

Prediction step  : samples the motion model  p(x_t | u_t, x_{t-1})
Update step      : weights each particle by   p(z_t | x_particle)
Resample step    : draws new particles from the weighted posterior

Sensor model (multi-hypothesis)
--------------------------------
Because all 8 AR tags share the same ID, the robot cannot distinguish
which physical tag it observed.  The likelihood for one particle is the
SUM over all tags:

    p(z | x_p) = (1/N_tags) * sum_i [ p_d(z.d | d_i(x_p)) * p_b(z.b | b_i(x_p)) ]

where p_d and p_b are Gaussian PDFs for distance and bearing respectively.
This is the correct marginalisation over the unknown tag identity.
"""

import math
import threading
import numpy as np
import yaml

import rospy
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseArray, Pose, PoseStamped, Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker
from particle_filter_localization.msg import ARDetection


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def gaussian_pdf(x, mu, sigma):
    return np.exp(-0.5 * ((x - mu) / sigma) ** 2)


class ParticleFilter:
    def __init__(
        self, N, room, tags, alpha, sigma_d, sigma_b, random_frac, fov_half, max_range
    ):
        self.N = N
        self.room = room
        self.tags = tags
        self.n_tags = len(tags)
        self.alpha = alpha
        self.sigma_d = sigma_d
        self.sigma_b = sigma_b
        self.random_frac = random_frac
        self.fov_half = fov_half
        self.max_range = max_range

        self.particles = self._uniform_sample(N)
        self.weights = np.ones(N) / N

    def _uniform_sample(self, n):
        rx = self.room
        xs = np.random.uniform(rx["x_min"], rx["x_max"], n)
        ys = np.random.uniform(rx["y_min"], rx["y_max"], n)
        ths = np.random.uniform(-math.pi, math.pi, n)
        return np.column_stack([xs, ys, ths])

    # ------------------------------------------------------------------
    # Prediction  (odometry motion model, Thrun et al. §5.4)
    # ------------------------------------------------------------------
    def predict(self, dx, dy, dtheta):
        a1, a2, a3, a4 = self.alpha
        N = self.N

        trans = math.hypot(dx, dy)
        rot = abs(dtheta)

        # The odometry delta is already expressed in the previous robot frame.
        # Applying it directly avoids treating backward motion as a 180 deg turn.
        sd_x = math.sqrt(a3 * dx**2 + a4 * rot**2)
        sd_y = math.sqrt(0.25 * a3 * dy**2 + 0.01 * a3 * dx**2 + 0.25 * a4 * rot**2)
        sd_th = math.sqrt(a1 * dtheta**2 + a2 * trans**2)

        dx_n = dx + np.random.normal(0, max(sd_x, 1e-6), N)
        dy_n = dy + np.random.normal(0, max(sd_y, 1e-6), N)
        dth_n = dtheta + np.random.normal(0, max(sd_th, 1e-6), N)

        th = self.particles[:, 2]
        self.particles[:, 0] += dx_n * np.cos(th) - dy_n * np.sin(th)
        self.particles[:, 1] += dx_n * np.sin(th) + dy_n * np.cos(th)
        self.particles[:, 2] = wrap(th + dth_n)
        self._keep_in_room()

    def _keep_in_room(self):
        self.particles[:, 0] = np.clip(
            self.particles[:, 0], self.room["x_min"], self.room["x_max"]
        )
        self.particles[:, 1] = np.clip(
            self.particles[:, 1], self.room["y_min"], self.room["y_max"]
        )

    # ------------------------------------------------------------------
    # Update  (multi-hypothesis sensor model)
    # ------------------------------------------------------------------
    def update(self, obs_d, obs_b):
        px  = self.particles[:, 0]
        py  = self.particles[:, 1]
        pth = self.particles[:, 2]

        likelihoods = np.zeros(self.N)
        for tx, ty, facing in self.tags:
            ddx = tx - px
            ddy = ty - py
            expected_d = np.sqrt(ddx**2 + ddy**2)
            expected_b = (np.arctan2(ddy, ddx) - pth + math.pi) % (2 * math.pi) - math.pi
            tag_faces_particle = math.cos(facing) * (-ddx) + math.sin(facing) * (-ddy) > 0.0
            visible = (
                (expected_d <= self.max_range) &
                (np.abs(expected_b) <= self.fov_half) &
                tag_faces_particle
            )

            tag_likelihood = gaussian_pdf(obs_d, expected_d, self.sigma_d) * \
                             gaussian_pdf(obs_b, expected_b, self.sigma_b)
            likelihoods += np.where(visible, tag_likelihood, 0.0)

        likelihoods /= self.n_tags
        likelihoods = np.maximum(likelihoods, 1e-300)

        self.weights *= likelihoods
        w_sum = self.weights.sum()
        if w_sum < 1e-300:
            rospy.logwarn("PF: weight collapse — reinitialising")
            self.particles = self._uniform_sample(self.N)
            self.weights = np.ones(self.N) / self.N
        else:
            self.weights /= w_sum

    # ------------------------------------------------------------------
    # Resample  (low-variance / systematic resampling)
    # ------------------------------------------------------------------
    def resample(self):
        N = self.N
        n_rand = max(1, int(N * self.random_frac))
        n_keep = N - n_rand

        positions = (np.arange(n_keep) + np.random.random()) / n_keep
        indices = np.clip(np.searchsorted(np.cumsum(self.weights), positions), 0, N - 1)

        self.particles = np.vstack([self.particles[indices], self._uniform_sample(n_rand)])
        self.weights = np.ones(N) / N

    # ------------------------------------------------------------------
    # Pose estimate  (local mean around best-supported hypothesis)
    # ------------------------------------------------------------------
    def _cluster_mask(self, center):
        dx = self.particles[:, 0] - center[0]
        dy = self.particles[:, 1] - center[1]
        dth = np.arctan2(
            np.sin(self.particles[:, 2] - center[2]),
            np.cos(self.particles[:, 2] - center[2]),
        )
        return (dx**2 + dy**2 < 1.0**2) & (np.abs(dth) < 0.9)

    def _densest_particle(self):
        candidate_indices = np.linspace(0, self.N - 1, min(80, self.N), dtype=int)
        best_idx = int(candidate_indices[0])
        best_score = -1
        for idx in candidate_indices:
            score = int(np.count_nonzero(self._cluster_mask(self.particles[idx])))
            if score > best_score:
                best_score = score
                best_idx = int(idx)
        return self.particles[best_idx]

    def estimate(self, preferred_pose=None):
        center = None

        if preferred_pose is not None:
            preferred_center = np.array(preferred_pose)
            preferred_cluster = self._cluster_mask(preferred_center)
            if float(np.sum(self.weights * preferred_cluster)) > 0.02:
                center = preferred_center

        if center is None:
            weights_are_uniform = (float(self.weights.max() - self.weights.min()) < 1e-9)
            if weights_are_uniform:
                center = self._densest_particle()
            else:
                center = self.particles[int(np.argmax(self.weights))]

        cluster = self._cluster_mask(center)
        if not np.any(cluster):
            return float(center[0]), float(center[1]), float(center[2])

        w = self.weights * cluster
        w_sum = float(w.sum())
        if w_sum <= 1e-300:
            return float(center[0]), float(center[1]), float(center[2])
        w /= w_sum

        x_est = float(np.dot(w, self.particles[:, 0]))
        y_est = float(np.dot(w, self.particles[:, 1]))
        th_est = math.atan2(float(np.dot(w, np.sin(self.particles[:, 2]))),
                            float(np.dot(w, np.cos(self.particles[:, 2]))))
        return x_est, y_est, th_est


# ======================================================================
# ROS node
# ======================================================================

class ParticleFilterNode:
    def __init__(self):
        rospy.init_node("particle_filter")

        map_file = rospy.get_param("~tag_map_file")
        with open(map_file) as f:
            cfg = yaml.safe_load(f)

        tags = [(t["x"], t["y"], t["facing"]) for t in cfg["tags"]]
        room = cfg["room"]

        N         = rospy.get_param("~num_particles", 1000)
        alpha     = (rospy.get_param("~alpha1", 0.15),
                     rospy.get_param("~alpha2", 0.10),
                     rospy.get_param("~alpha3", 0.15),
                     rospy.get_param("~alpha4", 0.05))
        sigma_d   = rospy.get_param("~sigma_distance", 0.30)
        sigma_b   = rospy.get_param("~sigma_bearing",  0.15)
        rand_frac = rospy.get_param("~random_particle_fraction", 0.05)
        fov_half  = rospy.get_param("~camera_fov_half", 0.698)
        max_range = rospy.get_param("~max_range", 6.0)
        self.min_trans = rospy.get_param("~min_trans", 0.02)
        self.min_rot   = rospy.get_param("~min_rot",   0.02)
        self.max_pf_path_jump = rospy.get_param("~max_pf_path_jump", 1.0)

        self.pf = ParticleFilter(
            N, room, tags, alpha, sigma_d, sigma_b, rand_frac, fov_half, max_range
        )

        self.prev_odom = None
        self.odom_x   = 0.0
        self.odom_y   = 0.0
        self.odom_yaw = 0.0

        self.pub_particles  = rospy.Publisher("particles",        PoseArray,    queue_size=1)
        self.pub_cloud      = rospy.Publisher("particle_cloud",   Marker,       queue_size=1)
        self.pub_odom_path  = rospy.Publisher("odom_path",        Path,         queue_size=1)
        self.pub_pf_path    = rospy.Publisher("pf_path",          Path,         queue_size=1)
        self.pub_pose_est   = rospy.Publisher("pf_pose_est",      PoseStamped,  queue_size=1)

        self.odom_path = Path(); self.odom_path.header.frame_id = "map"
        self.pf_path   = Path(); self.pf_path.header.frame_id   = "map"
        self.last_pf_pose = None

        self._lock = threading.Lock()

        rospy.Subscriber("odom",         Odometry,    self._odom_cb,      queue_size=5)
        rospy.Subscriber("ar_detection", ARDetection, self._detection_cb, queue_size=5)

        # Republish particle cloud at steady 10 Hz so it stays visible even when
        # the real camera sensor produces sparse detections and odom is still.
        rospy.Timer(rospy.Duration(0.1), self._timer_publish_cb)

        rospy.loginfo("Particle filter ready (%d particles)", N)

    def _timer_publish_cb(self, _event):
        with self._lock:
            self._publish_all(rospy.Time.now(), self.pf.weights)

    # ------------------------------------------------------------------
    def _odom_yaw(self, odom):
        q = odom.pose.pose.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _odom_cb(self, msg):
        if self.prev_odom is None:
            self.prev_odom = msg
            self.odom_x = msg.pose.pose.position.x
            self.odom_y = msg.pose.pose.position.y
            self.odom_yaw = self._odom_yaw(msg)
            self._append_odom_pose(msg.header.stamp)
            return

        px   = self.prev_odom.pose.pose.position.x
        py   = self.prev_odom.pose.pose.position.y
        pyaw = self._odom_yaw(self.prev_odom)

        cx   = msg.pose.pose.position.x
        cy   = msg.pose.pose.position.y
        cyaw = self._odom_yaw(msg)

        dx   = cx - px
        dy   = cy - py
        dyaw = wrap(cyaw - pyaw)

        # Rotate delta into previous robot frame
        dx_r =  dx * math.cos(-pyaw) - dy * math.sin(-pyaw)
        dy_r =  dx * math.sin(-pyaw) + dy * math.cos(-pyaw)

        if math.hypot(dx_r, dy_r) < self.min_trans and abs(dyaw) < self.min_rot:
            return

        with self._lock:
            self.pf.predict(dx_r, dy_r, dyaw)
            self.prev_odom = msg

            self.odom_x   = cx
            self.odom_y   = cy
            self.odom_yaw = cyaw

            self._publish_all(msg.header.stamp, self.pf.weights)

    def _detection_cb(self, msg):
        with self._lock:
            self.pf.update(msg.distance, msg.bearing)
            # Publish the weighted posterior before resampling resets weights to uniform.
            # This keeps particle colors and the pose estimate aligned with the particles.
            self._publish_all(msg.header.stamp, self.pf.weights)
            self.pf.resample()

    # ------------------------------------------------------------------
    def _publish_all(self, stamp, weights):
        pts  = self.pf.particles
        N    = self.pf.N

        # --- PoseArray (standard RViz display, no weight info needed) ---
        pa = PoseArray()
        pa.header.stamp    = stamp
        pa.header.frame_id = "map"
        ths = pts[:, 2]
        qzs = np.sin(ths / 2)
        qws = np.cos(ths / 2)
        for i in range(N):
            p = Pose()
            p.position.x    = float(pts[i, 0])
            p.position.y    = float(pts[i, 1])
            p.orientation.z = float(qzs[i])
            p.orientation.w = float(qws[i])
            pa.poses.append(p)
        self.pub_particles.publish(pa)

        # --- Weight-coloured SPHERE_LIST (single draw call) ---
        m = Marker()
        m.header.stamp    = stamp
        m.header.frame_id = "map"
        m.ns     = "particles"
        m.id     = 0
        m.type   = Marker.SPHERE_LIST
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.10
        m.lifetime = rospy.Duration(0.5)

        w_norm = weights / (weights.max() + 1e-300)   # normalise to [0,1]
        for i in range(N):
            pt = Point(x=float(pts[i, 0]), y=float(pts[i, 1]), z=0.05)
            m.points.append(pt)
            w = float(w_norm[i])
            # blue (low weight) → red (high weight)
            m.colors.append(ColorRGBA(r=w, g=0.15, b=1.0 - w, a=0.75))
        self.pub_cloud.publish(m)

        # --- Filter pose estimate ---
        preferred_pose = None
        if self.last_pf_pose is not None:
            preferred_pose = (
                self.last_pf_pose.pose.position.x,
                self.last_pf_pose.pose.position.y,
                self._pose_yaw(self.last_pf_pose),
            )
        ex, ey, eth = self.pf.estimate(preferred_pose)
        ps = PoseStamped()
        ps.header.stamp    = stamp
        ps.header.frame_id = "map"
        ps.pose.position.x    = ex
        ps.pose.position.y    = ey
        ps.pose.orientation.z = math.sin(eth / 2)
        ps.pose.orientation.w = math.cos(eth / 2)
        self.pub_pose_est.publish(ps)

        self._append_pf_pose(ps)
        self.pub_pf_path.publish(self.pf_path)

        # --- Odometry-only path ---
        self._append_odom_pose(stamp)
        self.pub_odom_path.publish(self.odom_path)

    def _append_pf_pose(self, pose_stamped):
        if self.last_pf_pose is not None:
            dx = pose_stamped.pose.position.x - self.last_pf_pose.pose.position.x
            dy = pose_stamped.pose.position.y - self.last_pf_pose.pose.position.y
            if math.hypot(dx, dy) > self.max_pf_path_jump:
                # During global localization the best cluster can switch. Reset the
                # drawn trajectory instead of connecting unrelated hypotheses.
                self.pf_path = Path()
                self.pf_path.header.frame_id = "map"

        self.pf_path.header.stamp = pose_stamped.header.stamp
        self.pf_path.poses.append(pose_stamped)
        self.last_pf_pose = pose_stamped

    def _pose_yaw(self, pose_stamped):
        q = pose_stamped.pose.orientation
        return math.atan2(2.0 * q.w * q.z, 1.0 - 2.0 * q.z * q.z)

    def _append_odom_pose(self, stamp):
        op = PoseStamped()
        op.header.stamp    = stamp
        op.header.frame_id = "map"
        op.pose.position.x    = self.odom_x
        op.pose.position.y    = self.odom_y
        op.pose.orientation.z = math.sin(self.odom_yaw / 2)
        op.pose.orientation.w = math.cos(self.odom_yaw / 2)
        self.odom_path.header.stamp = stamp
        self.odom_path.poses.append(op)


if __name__ == "__main__":
    node = ParticleFilterNode()
    rospy.spin()
