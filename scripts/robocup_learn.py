import math
import os
import time
import json
import itertools
import numpy as np
import cvxpy as cp
import gurobipy
import contextlib
from dataclasses import dataclass, field
from modAL.models import ActiveLearner as AL
from sklearn.gaussian_process.kernels import RBF
from sklearn.gaussian_process import GaussianProcessRegressor
from typing import Optional
from scipy.spatial.distance import pdist

## For plotting
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

## Supress warnings
import warnings
from sklearn.exceptions import ConvergenceWarning
warnings.filterwarnings("ignore", category=ConvergenceWarning)
warnings.simplefilter("ignore", category=FutureWarning)
warnings.filterwarnings("ignore", category=UserWarning, module="cvxpy.reductions.solvers.solving_chain_utils")

## Set random seeds
np.random.seed(49)

# locals
def to_json_safe(obj):
    """Recursively convert numpy types to plain Python types."""
    if isinstance(obj, dict):
        return {k: to_json_safe(v) for k, v in obj.items()}
    elif isinstance(obj, list):
        return [to_json_safe(v) for v in obj]
    elif isinstance(obj, np.ndarray):
        return obj.tolist()
    elif isinstance(obj, (np.float32, np.float64)):
        return float(obj)
    elif isinstance(obj, (np.int32, np.int64)):
        return int(obj)
    else:
        return obj

# global parameters
num_robots = 6
num_tasks = 1
num_traits = 6
num_candidates = 16
max_iters = 100
num_trials = 5
max_range = 5.0

CIV=30
FIRE=4

CIVS=[10, 20, 30]
FIRES=[2, 4]

FBS=[0, 1, 2]
PFS=[0, 1, 2]
ATS=[0, 1, 2]


task_label2idx = {}
task_idx2label = {}

index = 0
for cv in CIVS:
    for fr in FIRES:
        task_label2idx[(cv, fr)] = index
        task_idx2label[index] = (cv, fr)
        index += 1


def analyze_run_metrics(learner, task_idx=0):
    gp_al = learner.gps[task_idx]
    X_train = np.asarray(gp_al.X_training)
    if X_train.size == 0:
        # print("No training data.")
        return None

    # basic stats
    n_total = X_train.shape[0]
    X_rounded = np.round(X_train, 8)
    uniq_rows, inv_idx = np.unique(X_rounded, axis=0, return_inverse=True)
    n_unique = uniq_rows.shape[0]
    if n_unique >= 2:
        dists = pdist(uniq_rows)
        mean_dist = np.mean(dists)
    else:
        mean_dist = np.nan

    # print("Total rows:", n_total, ", Unique rows:", n_unique, ", Mean pairwise dist among unique:", mean_dist)

    # quick cond num
    gp = gp_al.estimator
    alpha = getattr(gp, "alpha", 1e-10)
    try:
        K = gp.kernel_(X_train)
        if np.isscalar(alpha):
            K = K + np.eye(K.shape[0]) * alpha
        else:
            K = K + np.diag(alpha)
        condK = np.linalg.cond(K)
        # print("cond(K) = ", condK)
    except Exception as e:
        print("Failed to compute kernel cond:", str(e))

    return {"n_total": n_total, "n_unique": n_unique, "mean_dist": mean_dist, "condK": condK}


@contextlib.contextmanager
def record_time(section, timings):
    start = time.perf_counter()
    yield
    end = time.perf_counter()
    timings.setdefault(section, []).append(end - start)

def gpr_estimator():
    """
    Return a GPR estimator
    """
    kernel = 1.0 * RBF(length_scale=1.0)
    gp = GaussianProcessRegressor(kernel=kernel, alpha=1.0, normalize_y=True)
    return gp

def make_groundtruth_gp(num_traits: int) -> GaussianProcessRegressor:
    """Freeze one GP function sample to serve as ground-truth reward."""
    kernel = 1.0 * RBF(length_scale=1.0)
    gp = GaussianProcessRegressor(kernel=kernel, alpha=0.5, normalize_y=True)
    num_support = 600
    feat_support = np.random.uniform(0, max_range, size=(num_support, num_traits))
    cov = gp.kernel(feat_support) + 1e-6 * np.eye(num_support)
    utility_support = np.random.multivariate_normal(mean=np.zeros(num_support), cov=cov)
    gp.fit(feat_support, utility_support)
    return gp


class GaussianProcessEnv:
    """Environment that returns task rewards from frozen GPs."""
    def __init__(self, Q, noise: float = 0.05):
        self.Q = Q
        self.noise = noise
        self.gps = [make_groundtruth_gp(num_traits) for _ in range(num_tasks)]

    def __call__(self, x: np.ndarray, task_idx: int) -> np.ndarray:
        y_actual = x @ self.Q
        reward, _ = self.gps[task_idx].predict(y_actual[None, :], return_std=True)
        return reward[0]

class RobocupEnv:
    """Environment that returns task rewards from frozen GPs."""
    def __init__(self, Q, task_scores):
        self.Q = Q
        self.task_scores = task_scores

    def __call__(self, x: np.ndarray, task_id: int) -> np.ndarray:
        ## X shape: num_agents
        n_fb = math.floor(np.sum(x[0:2]))
        n_pf = math.floor(np.sum(x[2:4]))
        n_at = math.floor(np.sum(x[4:6]))
        key = (n_fb, n_pf, n_at)
        # task_label = task_idx2label[task_id]
        task_label = (CIV, FIRE)
        score = self.task_scores[task_label][key]
        return score


# ---------------------- Ground-truth submodular reward functions ------------------- #
class SubmodularFnEnv:
    """Environment that returns task rewards from submodular functions. """
    def __init__(self, Q, noise: float = 0.05):
        self.Q = Q
        self.noise = noise
        self.gps = [make_groundtruth_gp(num_traits) for _ in range(num_tasks)]

        self.R = np.random.rand(num_tasks, num_traits)

    def __call__(self, x: np.ndarray, task_id: int) -> np.ndarray:
        alpha = 0.5
        feat_matrix = x @ self.Q
        undersupply = np.maximum(0, self.R[task_id, :] - feat_matrix)
        undersupply_penalty = np.exp(-np.sum(undersupply**2))
        saturation = 1 - np.exp(-alpha * np.linalg.norm(feat_matrix))
        reward = undersupply_penalty * saturation
        return reward


def compute_maximum_reward(reward_fn, Q):
    best_X = np.zeros((num_tasks, num_robots), dtype=int)
    best_Y = np.zeros((num_tasks, Q.shape[1]))

    best_score = 0.0
    # For each task, choose the best assignment row independently
    for j in range(num_tasks):
        best_task_score = -1e10
        best_row = None

        # Enumerate all binary vectors for this task (row)
        for row in itertools.product([0, 1], repeat=num_robots):
            row = np.array(row)
            score = reward_fn(row, j)
            if score > best_task_score:
                best_task_score = score
                best_row = row

        best_X[j, :] = best_row
        best_Y[j, :] = best_row @ Q
        best_score += best_task_score

    return best_X, best_Y, best_score


def solve_X_given_Y(Y, Q):
    X = cp.Variable((1, num_robots), integer=True)
    objective = cp.Minimize(cp.sum_squares(X @ Q - Y))
    constraints = [X >= 0, X <= 1]
    prob = cp.Problem(objective, constraints)
    prob.solve(solver=cp.GUROBI)
    x_value = X.value
    return x_value


@dataclass
class Candidate:
    y: np.ndarray
    s: Optional[np.ndarray] = None
    times_selected: int = 0
    last_value: float = 0.0
    conf_radius: float = 0.25
    neighbor_index: np.ndarray = field(default_factory=lambda: np.zeros((1)))


class Learner:
    def __init__(self, Q,
                 beta,
                 reward_fn,
                 constraint,
                 w):
        self.Q = Q # robot-trait matrix
        self.M = 2.0 # Eq. (6)
        self.scale_factor = w
        self.beta = beta
        self.reward_fn = reward_fn
        self.constraint_type = constraint
        self.candidates = [[] for _ in range(num_tasks)]
        self.pool_size = num_candidates
        self.gps = [AL(gpr_estimator()) for _ in range(num_tasks)]
        self.history = []
        self.iter = 0
        self.init_radius = 0.5
        self.solve_exact = True if constraint == 'exact' else False
        if self.solve_exact:
            for j in range(num_tasks):
                self.candidates[j] = list(itertools.product([0, 1], repeat=num_robots))
        else:
            self.init_candidate_set()

    def ucb_utility(self, y: np.ndarray, task_idx: int) -> float:
        mu, std = self.gps[task_idx].predict(y.reshape((1, -1)), return_std=True)
        score = mu + self.beta * std
        return score

    def init_candidate_set(self):
        if self.constraint_type in ('none', 'box'):
            self.box_lower_bounds = np.zeros(num_traits, )
            self.box_upper_bounds = self.scale_factor * np.sum(self.Q, axis=0)
            for k in range(self.pool_size):
                for j in range(num_tasks):
                    y = np.random.uniform(low=self.box_lower_bounds, high=self.box_upper_bounds, size=(num_traits, ))
                    self.candidates[j].append(Candidate(y=y, s=None, conf_radius=self.init_radius))

        elif self.constraint_type == 'convex_hull':
            for k in range(self.pool_size):
                for j in range(num_tasks):
                    s = np.random.uniform(low=0, high=self.scale_factor, size=(num_robots, ))
                    y = s @ self.Q
                    self.candidates[j].append(Candidate(y=y, s=s, conf_radius=self.init_radius))

        else:
            raise ValueError(f"Unknown constraint type: {self.constraint_type}")

    def compute_radius(self, cand: Candidate) -> float:
        """ Compute the confidence radius for a candidate/arm """
        if cand.times_selected == 0:
            return self.init_radius
        else:
            return math.sqrt(2 * math.log(max_iters) / (cand.times_selected + 1))

    def select_point_from_neighborhood(self, neighbors, task_idx: int) -> np.ndarray:
        vals = [self.ucb_utility(yn, task_idx) for yn in neighbors]
        idx = int(np.argmax(vals))
        return neighbors[idx]

    def neighborhood(self, cand: Candidate, Nf: int):
        neighbors = []
        y = cand.y
        if self.constraint_type in ('none', 'box'):
            for _ in range(Nf):
                noise = np.random.normal(0, scale=cand.conf_radius, size=y.shape)
                yn = y + noise
                yn = np.clip(yn, self.box_lower_bounds, self.box_upper_bounds)
                neighbors.append(yn)
        elif self.constraint_type == 'convex_hull':
            for _ in range(Nf):
                ## TODO: Think about the scale of noise when sampling in S-space
                noise = np.random.normal(0, scale=cand.conf_radius, size=(num_robots, ))
                sn = cand.s + noise
                sn = np.clip(sn, 0.0, self.scale_factor)
                yn = sn @ self.Q
                neighbors.append(yn)

        return neighbors

    def select_candidate_with_zooming(self, task_idx):
        best_val, best_cand, best_neigh = -1e18, None, None
        for cand in self.candidates[task_idx]:
            rad = self.compute_radius(cand)
            neigh = self.neighborhood(cand, Nf=5)
            ests = [self.ucb_utility(yn, task_idx) for yn in neigh]
            zeta = float(np.mean(ests)) # Eq. (5)
            score = zeta + self.M * rad  # Eq (6)
            if score > best_val:
                best_val, best_cand, best_neigh = score, cand, neigh

        return best_cand, best_cand.y, best_neigh

    def activate_more_arms(self, cand: Candidate, task_idx: int):
        # print("activating more arms...")
        if self.constraint_type in ('none', 'box'):
            for _ in range(2):
                noise = np.random.normal(0, scale=cand.conf_radius, size=cand.y.shape)
                yn = cand.y + noise
                yn = np.clip(yn, self.box_lower_bounds, self.box_upper_bounds)
                self.candidates[task_idx].append(Candidate(y=yn, s=None, conf_radius=self.init_radius))

        elif self.constraint_type == 'convex_hull':
            for _ in range(2):
                ## TODO: Think about the scale of noise when sampling in S-space
                noise = np.random.normal(0, scale=cand.conf_radius, size=cand.s.shape)
                sn = cand.s + noise
                sn = np.clip(sn, 0.0, self.scale_factor)
                yn = sn @ self.Q
                self.candidates[task_idx].append(Candidate(y=yn, s=sn, conf_radius=self.init_radius))

    def relaxed_step(self, timings=None):
        rewards = []
        X_star = np.zeros((num_tasks, num_robots))
        Y_star = np.zeros((num_tasks, num_traits))
        Y_ = np.zeros((num_tasks, num_traits))
        for j in range(num_tasks):
            with record_time("select_candidate_with_zooming", timings):
                cand, y, neighbors = self.select_candidate_with_zooming(j)
            with record_time("select_point_from_neighborhood", timings):
                y_ = self.select_point_from_neighborhood(neighbors, j)
            with record_time("solve_X_given_Y", timings):
                x_star = solve_X_given_Y(y_, self.Q).reshape((1, -1))
                y_star = x_star @ self.Q
            with record_time("expert_query", timings):
                reward = self.reward_fn(x_star.reshape(-1), j)
            with record_time("gp_teach", timings):
                self.gps[j].teach(y_star, [reward])

            rewards.append(reward)

            cand.times_selected += 1
            cand.last_value = float(reward)
            new_radius = self.compute_radius(cand)
            cand.conf_radius = new_radius
            self.activate_more_arms(cand, j)

            X_star[j, :] = x_star
            Y_star[j, :] = y_star
            Y_[j, :] = y_

        self.history.append({
            "iter": self.iter,
            "Y": Y_star,
            "X": X_star,
            "Y_sampled": Y_,
            "reward": np.sum(rewards),
            "all_rewards": rewards
        })


    def exact_step(self):
        Y = np.zeros((num_tasks, num_traits))
        X = np.zeros((num_tasks, num_robots))
        ### Select an assignment of robots for each task
        for j in range(num_tasks):
            best_j_score, best_j_assignment, best_j_traits = -1e10, None, None
            for (idx, assignment) in enumerate(self.candidates[j]):
                x = np.array(assignment).reshape((1, num_robots))
                y = x @ self.Q
                mu, std = self.gps[j].predict(y.reshape([1, -1]), return_std=True)
                score = mu + self.beta * std
                if score > best_j_score:
                    best_j_score = score
                    best_j_assignment = assignment
                    best_j_traits = y

            X[j, :] = best_j_assignment
            Y[j, :] = best_j_traits

        rewards = np.zeros(num_tasks, )
        Y_star = np.copy(Y)
        ### Evaluations and learn
        for j in range(num_tasks):
            reward = self.reward_fn(X[j, :], j)
            rewards[j] = float(reward)
            self.gps[j].teach(Y_star[j][None, :], [reward])

        self.history.append({
            "iter": self.iter,
            "Y": Y,
            "X": X,
            "Y_sampled": Y,
            "reward": np.sum(rewards),
            "all_rewards": rewards
        })


    def step(self):

        if self.solve_exact:
            self.exact_step()
        else:
            self.relaxed_step(self.timings)


    def run(self):
        print("Training...")
        self.timings = {}
        for i in range(1, max_iters):
            print("step", i)
            with record_time("step", self.timings):
                self.step()
            self.iter += 1

        return self.history, self.timings

def read_data():
    root_dir = "/home/jliu3103/project/mrta_simulator/robocup_qitags/runs"
    tasks_scores = {(CIV, FIRE): {}}

    max_score = -1e8
    for fb in FBS:
        for pf in PFS:
            for at in ATS:
                scenario_name = f"civ-{CIV}_fb-{fb}_fs-1_pf-{pf}_po-1_at-{at}_ac-1_hosp-1_fire-{FIRE}"
                scenario_dir = root_dir + "/" + scenario_name
                assignment = (fb, pf, at)
                log_path = scenario_dir + "/log/final_score.txt"
                with open(log_path, 'r') as f:
                    score = f.read()
                    try:
                        score = float(score)
                    except Exception as e:
                        print(e)
                    tasks_scores[((CIV, FIRE))][assignment] = score
                    if score > max_score:
                        max_score = score
    print("max score:", max_score)
    return tasks_scores


def active_learn():

    all_tasks_scores = read_data()
    all_unc_inst_rewards = []
    all_box_inst_rewards = []
    all_hull_inst_rewards = []
    all_exact_inst_rewards = []

    all_unc_timings = []
    all_box_timings = []
    all_hull_timings = []
    all_exact_timings = []

    all_unc_allocation_matrix = []
    all_box_allocation_matrix = []
    all_hull_allocation_matrix = []
    all_exact_allocation_matrix = []

    all_unc_task_traits = []
    all_box_task_traits = []
    all_hull_task_traits = []
    all_exact_task_traits = []

    # all_bests = []

    w_small = 1.0
    w_large = 10.0
    Q = np.array([[0.9, 0.08, 0, 0, 0, 0],
                  [0.9, 0.08, 0, 0, 0, 0],
                  [0, 0, 1.75, 0.07, 0, 0],
                  [0, 0, 1.75, 0.07, 0, 0],
                  [0, 0, 0, 0, 2.65, 0.06],
                  [0, 0, 0, 0, 2.65, 0.06]])

    for trial in range(num_trials):
        demo_env = RobocupEnv(Q, all_tasks_scores)
        ## 1.0, 0.5, 0.5, 2.0 for (20, 2)
        ## 1.0, 1.0, 1.0, 3.0 for (20, 4), (30, 2), (30, 4)
        unc_learner = Learner(Q=Q, beta=1.0, reward_fn=demo_env, constraint='none', w=w_large) # unc: short for unconstrained
        box_learner = Learner(Q=Q, beta=0.5, reward_fn=demo_env, constraint='box', w=w_small)
        hull_learner = Learner(Q=Q, beta=0.5, reward_fn=demo_env, constraint='convex_hull', w=w_small)
        exact_learner = Learner(Q=Q, beta=3.0, reward_fn=demo_env, constraint='exact', w=w_small)

        unc_history, unc_timings = unc_learner.run()
        box_history, box_timings = box_learner.run()
        hull_history, hull_timings = hull_learner.run()
        exact_history, exact_timings = exact_learner.run()

        all_unc_timings.append(unc_timings)
        all_box_timings.append(box_timings)
        all_hull_timings.append(hull_timings)
        all_exact_timings.append(exact_timings)

        unc_inst_rewards = [e['reward'] for e in unc_history]
        box_inst_rewards = [e['reward'] for e in box_history]
        hull_inst_rewards = [e['reward'] for e in hull_history]
        exact_inst_rewards = [e['reward'] for e in exact_history]

        all_unc_inst_rewards.append(unc_inst_rewards)
        all_box_inst_rewards.append(box_inst_rewards)
        all_hull_inst_rewards.append(hull_inst_rewards)
        all_exact_inst_rewards.append(exact_inst_rewards)

        unc_task_traits = [e['Y'] for e in unc_history]
        box_task_traits = [e['Y'] for e in box_history]
        hull_task_traits = [e['Y'] for e in hull_history]
        exact_task_traits = [e['Y'] for e in exact_history]

        unc_allocs = [e['X'] for e in unc_history]
        box_allocs = [e['X'] for e in box_history]
        hull_allocs = [e['X'] for e in hull_history]
        exact_allocs = [e['X'] for e in exact_history]

        all_unc_task_traits.append(unc_task_traits)
        all_box_task_traits.append(box_task_traits)
        all_hull_task_traits.append(hull_task_traits)
        all_exact_task_traits.append(exact_task_traits)

        all_unc_allocation_matrix.append(unc_allocs)
        all_box_allocation_matrix.append(box_allocs)
        all_hull_allocation_matrix.append(hull_allocs)
        all_exact_allocation_matrix.append(exact_allocs)

    plot = True
    if plot:
        plt.figure()
        all_unc_inst_rewards_arr = np.array(all_unc_inst_rewards)
        all_box_inst_rewards_arr = np.array(all_box_inst_rewards)
        all_hull_inst_rewards_arr = np.array(all_hull_inst_rewards)
        all_exact_inst_rewards_arr = np.array(all_exact_inst_rewards)

        mean_unc_inst_rewards = np.mean(all_unc_inst_rewards_arr, axis=0)
        std_unc_inst_rewards = np.std(all_unc_inst_rewards_arr, axis=0)
        mean_box_inst_rewards = np.mean(all_box_inst_rewards_arr, axis=0)
        std_box_inst_rewards = np.std(all_box_inst_rewards_arr, axis=0)
        mean_hull_inst_rewards = np.mean(all_hull_inst_rewards_arr, axis=0)
        std_hull_inst_rewards = np.std(all_hull_inst_rewards_arr, axis=0)
        mean_exact_inst_rewards = np.mean(all_exact_inst_rewards_arr, axis=0)
        std_exact_inst_rewards = np.std(all_exact_inst_rewards_arr, axis=0)

        N = mean_unc_inst_rewards.shape[0]
        plt.figure(figsize=(6,4))
        plt.plot(np.arange(N), mean_unc_inst_rewards, color='#ff7f0e', label=f'unconstrained (w = {w_large})')
        plt.fill_between(np.arange(N), mean_unc_inst_rewards-std_unc_inst_rewards,
                         mean_unc_inst_rewards+std_unc_inst_rewards, color="#ff7f0e", alpha=0.3)

        plt.plot(np.arange(N), mean_box_inst_rewards, color='#1f77b4', label=f'box (w = {w_small})')
        plt.fill_between(np.arange(N), mean_box_inst_rewards-std_box_inst_rewards,
                         mean_box_inst_rewards+std_box_inst_rewards, color="#1f77b4", alpha=0.3)

        plt.plot(np.arange(N), mean_hull_inst_rewards, color='#2ca02c', label=f'convex_hull (w = {w_small})')
        plt.fill_between(np.arange(N), mean_hull_inst_rewards-std_hull_inst_rewards,
                         mean_hull_inst_rewards+std_hull_inst_rewards, color="#2ca02c", alpha=0.3)

        plt.plot(np.arange(N), mean_exact_inst_rewards, color="#FF69B4", label=f'exact (w = {w_small})')
        plt.fill_between(np.arange(N), mean_exact_inst_rewards-std_exact_inst_rewards,
                         mean_exact_inst_rewards+std_exact_inst_rewards, color="#FF69B4", alpha=0.3)

        plt.xlabel("Iteration")
        plt.ylabel("Instant reward")
        spec = f"T{num_tasks}R{num_robots}C{num_traits}"
        plt.title(f"Instant Reward")
        plt.legend()
        plt.grid(True)
        plt.tight_layout()
        plt.savefig(f"robocup/inst_reward_{(CIV,FIRE)}.png")

        results = {}

        results["timings"] = {"none": all_unc_timings, "box": all_box_timings,
                              "hull": all_hull_timings, "exact": all_exact_timings}

        results["instant_rewards"] = {"none": all_unc_inst_rewards, "box": all_box_inst_rewards,
                                      "hull": all_hull_inst_rewards, "exact": all_exact_inst_rewards}

        results["allocations"] = {"none": all_unc_allocation_matrix, "box": all_box_allocation_matrix,
                                  "hull": all_hull_allocation_matrix, "exact": all_exact_allocation_matrix}

        results["traits"] = {"none": all_unc_task_traits, "box": all_box_task_traits,
                             "hull": all_hull_task_traits, "exact": all_exact_task_traits}

        results_safe = to_json_safe(results)

        with open(f"robocup/data/robocup_{(CIV,FIRE)}.json", "w") as f:
            json.dump(results_safe, f, indent=4)


if __name__ == "__main__":
    active_learn()