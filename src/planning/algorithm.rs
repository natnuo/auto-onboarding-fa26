use std::{
    cmp::Ordering,
    collections::{BinaryHeap, HashMap, HashSet, VecDeque},
    f64::consts::PI,
    time::{Duration, Instant},
};

use crate::shared::{
    grid::Grid,
    types::{Path, Point2, VehicleState},
};

const PLAN_LOOP_BUDGET_MS: u64 = 15;
const PLAN_BUDGET_MS: u64 = 20;

#[derive(Copy, Clone, PartialEq)]
struct Step {
    c: usize,
    r: usize,
    d: f64,
}

impl Ord for Step {
    fn cmp(&self, other: &Self) -> Ordering {
        other.d.total_cmp(&self.d)
    }
}

impl PartialOrd for Step {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Eq for Step {}

#[derive(Default)]
pub struct Planner {
    last_successful: Option<Path>,
    last_dist: f64,
    costs: Vec<f64>,
    parent: HashMap<Vertex, Vertex>,
    tree_nodes: HashSet<Vertex>,
}

fn octile_dist(c1: usize, r1: usize, c2: usize, r2: usize) -> usize {
    let dx = c1.abs_diff(c2);
    let dy = r1.abs_diff(r2);
    10 * dx.max(dy) + 4 * dx.min(dy)
}

fn adj(map: &Grid, c: usize, r: usize) -> Vec<(usize, usize)> {
    let mut v = vec![];
    let mut cv = vec![c];
    let mut rv = vec![r];
    if 0 < c {
        cv.push(c - 1);
    }
    if c < map.width - 1 {
        cv.push(c + 1);
    }
    if 0 < r {
        rv.push(r - 1);
    }
    if r < map.height - 1 {
        rv.push(r + 1);
    }
    for c_ in &cv {
        for r_ in &rv {
            v.push((c_.clone(), r_.clone()));
        }
    }
    // if 0 < c { v.push((c-1, r)); }
    // if c < map.width - 1 { v.push((c+1, r)); }
    // if 0 < r { v.push((c, r-1)); }
    // if r < map.height - 1 { v.push((c, r+1)) }
    v
}

#[derive(Hash, PartialEq, Eq, Clone, Copy)]
struct Vertex {
    c: usize,
    r: usize,
}

static NO_PATH: f64 = f64::MAX;

impl Planner {

    pub fn new() -> Self {
        Self {
            last_successful: None,
            last_dist: f64::MAX,
            costs: vec![],
            parent: HashMap::new(),
            tree_nodes: HashSet::new(),
        }
    }

    // fn d(&self, c1: usize, r1: usize, c2: usize, r2: usize) -> usize {
    //     octile_dist(c1, r1, c2, r2)
    // }

    fn d_vertex(&self, v1: Vertex, v2: Vertex, map: &Grid, state: &VehicleState) -> f64 {
        let Some(p1) = map.center(v1.c, v1.r) else { return 0.0; };
        let Some(p2) = map.center(v2.c, v2.r) else { return 0.0; };
        let d = p2.distance(p1);
        let Some(pos) = map.cell(state.pose.position) else { return d; };
        // if v1.c == pos.0 && v1.r == pos.1 {
        //     let alpha = 0.5;
        //     let ang_d = (p2.y - p1.y).atan2(p2.x - p1.x);
        //     let ang_diff = ang_d - state.pose.yaw_rad;
        //     d * (1.0 - alpha * ang_diff.cos())
        // } else {
        //     d
        // }
        d
    }

    fn construct_path(&self, _map: &Grid, parent: &HashMap<Vertex, Vertex>, end: Vertex) -> (Path, f64) {
        let mut path: Path = vec![];

        let mut curr = Some(end);
        let mut dist = 0.0;
        // let mut i = 0;
        while curr.is_some() {
            let v = curr.expect("curr should not be None");
            let pv = _map.inv_cell(v.c, v.r);
            path.push(pv);
            let next = parent.get(&v).copied();
            if let Some(_next) = next {
                let p_next = _map.inv_cell(_next.c, _next.r);
                dist += p_next.distance(pv);
            }
            curr = next;
        }

        path.reverse();
        (path, dist)
    }

    fn sample_free(&self, _map: &Grid, _clearance_m: f64, default_vert: Vertex) -> Vertex {
        // could be improved for saturated map case
        let mut v = default_vert;
        for _ in 0..100 {
            v = Vertex {
                c: rand::random_range(0.._map.width),
                r: rand::random_range(0.._map.height),
            };
            let p = _map.center(v.c, v.r).expect("should be a valid point");
            if _map.clear(p, _clearance_m) {
                break;
            }
        }
        v
    }

    fn nearest_dijkstras(
        &self,
        _map: &Grid,
        vertex: &Vertex,
        costs: &Vec<f64>,
        state: &VehicleState
    ) -> Option<Vertex> {
        let mut pq: BinaryHeap<Step> = BinaryHeap::new();
        let mut vis: HashSet<Vertex> = HashSet::new();

        pq.push(Step {
            c: vertex.c,
            r: vertex.r,
            d: 0.0,
        });

        while !pq.is_empty() {
            let Step { c, r, d } = pq.pop().expect("pq must have top element");

            let vert = Vertex { c, r };

            if vis.contains(&vert) {
                continue;
            }
            vis.insert(vert);
            if costs[self.get_rep_index(_map, vert)] != NO_PATH {
                return Some(vert);
            }

            for (c_, r_) in adj(_map, c, r) {
                pq.push(Step {
                    c: c_,
                    r: r_,
                    d: d + self.d_vertex(vert, Vertex { c: c_, r: r_ }, _map, state),
                });
            }
        }

        None
    }

    fn nearest_vertex_search(
        &self,
        map: &Grid,
        vertex: &Vertex,
        tree_nodes: &HashSet<Vertex>,
        state: &VehicleState,
    ) -> Option<Vertex> {
        let mut mn_dist = f64::MAX;
        let mut mn_vert = None;

        for vert in tree_nodes {
            let d = self.d_vertex(*vertex, *vert, map, state);

            if d < mn_dist {
                mn_dist = d;
                mn_vert = Some(vert);
            }
        }

        mn_vert.copied()
    }

    fn nearest(
        &self,
        _map: &Grid,
        vertex: &Vertex,
        costs: &Vec<f64>,
        tree_nodes: &HashSet<Vertex>,
        state: &VehicleState
    ) -> Option<Vertex> {
        // println!("NEAREST");
        let djkstras_cells = _map.width * _map.height / tree_nodes.len();
        let vertex_search_cells = tree_nodes.len();
        if djkstras_cells < vertex_search_cells {
            self.nearest_dijkstras(_map, vertex, costs, state)
        } else {
            self.nearest_vertex_search(_map, vertex, tree_nodes, state)
        }
    }

    fn steer(&self, _map: &Grid, v1: Vertex, v2: Vertex, radius: f64) -> Option<Vertex> {
        let Some(p1) = _map.center(v1.c, v1.r) else {
            return None;
        };
        let Some(p2) = _map.center(v2.c, v2.r) else {
            return None;
        };

        let d = p1.distance(p2); // around p1

        if d <= radius {
            return Some(v2);
        }

        // r < d now

        let pct = radius / d;

        let pres = Point2 {
            x: p1.x * (1.0 - pct) + p2.x * pct,
            y: p1.y * (1.0 - pct) + p2.y * pct,
        };

        let Some((c, r)) = _map.cell(pres) else {
            return None;
        };

        Some(Vertex { c, r })
    }

    fn near_bfs(
        &self,
        _map: &Grid,
        origin: Vertex,
        costs: &Vec<f64>,
        radius: f64,
    ) -> Option<Vec<Vertex>> {
        let mut res = vec![];

        let mut q: VecDeque<Vertex> = VecDeque::new();
        let mut vis: HashSet<Vertex> = HashSet::new();

        let Some(p_origin) = _map.center(origin.c, origin.r) else {
            return None;
        };

        q.push_back(origin);
        while !q.is_empty() {
            let x = q.pop_front().expect("q really should have front element.");

            if vis.contains(&x) {
                continue;
            }
            vis.insert(x);

            let p_x = _map
                .center(x.c, x.r)
                .expect("we should've selected only indices that are in range");
            if p_origin.distance(p_x) > radius {
                continue;
            }

            if costs[self.get_rep_index(_map, x)] != NO_PATH {
                res.push(x);
            }

            for (c_, r_) in adj(_map, x.c, x.r) {
                q.push_back(Vertex { c: c_, r: r_ });
            }
        }

        return Some(res);
    }

    fn near_vertex_search(
        &self,
        _map: &Grid,
        origin: Vertex,
        tree_nodes: &HashSet<Vertex>,
        radius: f64,
    ) -> Option<Vec<Vertex>> {
        let mut out = vec![];

        let Some(pd_origin) = _map.center(origin.c, origin.r) else {
            return None;
        };

        for v in tree_nodes {
            let Some(pd_v) = _map.center(v.c, v.r) else {
                return None;
            };
            let d = pd_origin.distance(pd_v);

            if d <= radius {
                out.push(*v);
            }
        }

        Some(out)
    }

    fn near(
        &self,
        _map: &Grid,
        origin: Vertex,
        costs: &Vec<f64>,
        tree_nodes: &HashSet<Vertex>,
        radius: f64,
    ) -> Option<Vec<Vertex>> {
        // println!("NEAR");
        let r_cells = radius / _map.resolution_m;
        let bfs_search_cells = (PI * r_cells * r_cells) as usize;
        let vertex_search_cells = tree_nodes.len();
        if bfs_search_cells < vertex_search_cells {
            self.near_bfs(_map, origin, costs, radius)
        } else {
            self.near_vertex_search(_map, origin, tree_nodes, radius)
        }
    }

    fn get_rep_index(&self, _map: &Grid, v: Vertex) -> usize {
        v.r * _map.width + v.c
    }

    fn same_cell(a: Vertex, b: Vertex) -> bool {
        a.c == b.c && a.r == b.r
    }

    fn grid_segment_blocked(&self, map: &Grid, a: Vertex, b: Vertex) -> bool {
        if Self::same_cell(a, b) {
            return map.blocked(a.c, a.r);
        }
        let dc = b.c as i32 - a.c as i32;
        let dr = b.r as i32 - a.r as i32;
        let steps = dc.unsigned_abs().max(dr.unsigned_abs()).max(1);
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            let c = (a.c as f64 + t * dc as f64).round() as usize;
            let r = (a.r as f64 + t * dr as f64).round() as usize;
            if map.blocked(c, r) {
                return true;
            }
        }
        false
    }

    fn edge_clear(
        &self,
        map: &Grid,
        a: Vertex,
        b: Vertex,
        pa: Point2,
        pb: Point2,
        clearance_m: f64,
    ) -> bool {
        if Self::same_cell(a, b) {
            return true;
        }
        if self.grid_segment_blocked(map, a, b) {
            return false;
        }
        map.segment_clear(pa, pb, clearance_m)
    }

    fn insert_tree_node(
        &mut self,
        _map: &Grid,
        nearby: &Vec<Vertex>,
        new_node: Vertex,  // x_new
        p_new_node: Point2,
        new_parent: &Vertex,  // mn_x
        _clearance_m: f64,
        state: &VehicleState
    ) {
        for x_near in nearby {
            if *new_parent == *x_near { continue; }
            let att_c = self.d_vertex(new_node, *x_near, _map, state)
                + self.costs[self.get_rep_index(_map, new_node)];
            let x_near_ix = self.get_rep_index(_map, *x_near);
            if att_c >= self.costs[x_near_ix] {
                continue;
            }
            let px_near = _map
                .center(x_near.c, x_near.r)
                .expect("x_near should really be in range");
            if self.edge_clear(_map, new_node, *x_near, p_new_node, px_near, _clearance_m) {
                self.parent.insert(*x_near, new_node);
                self.costs[x_near_ix] = att_c;
            }
        }
    }

    /// A route from the car to `goal`, or `None` if there is no way through.
    /// `clearance_m` is the circle from `VehicleSpec::clearance_m`.
    /// `goal_tolerance_m` is how close the last point has to be to the goal.
    /// A waypoint has to pass `Grid::clear(point, clearance_m)`. A step has to pass
    /// `Grid::segment_clear` at that same radius. `blocked` is only the cell cutoff.
    /// `validate_path` returns an error, not "no path", when clearance fails.
    /// This starter always returns `None`. See Planning in `docs/project.md`.
    pub fn plan(
        &mut self,
        _map: &Grid,
        _state: &VehicleState,
        _goal: Point2,
        _clearance_m: f64,
        _goal_tolerance_m: f64,
    ) -> Option<Path> {
        let deadline_loop = Instant::now() + Duration::from_millis(PLAN_LOOP_BUDGET_MS);
        let deadline_full = Instant::now() + Duration::from_millis(PLAN_BUDGET_MS);

        let start;
        match _map.cell(_state.pose.position) {
            Some(cell) => {
                start = Vertex {
                    c: cell.0,
                    r: cell.1,
                };
            }
            None => {
                // println!("4");
                return None;
            }
        };

        let start_ix = self.get_rep_index(_map, start);

        let steer_radius = 30.0 * _map.resolution_m;

        let mut remade_costs = false;
        if self.costs.len() != _map.width * _map.height {
            self.costs = vec![NO_PATH; _map.width * _map.height];
            self.parent = HashMap::new();
            self.tree_nodes = HashSet::new();
            remade_costs = true;
        }
        
        self.costs[start_ix] = 0.0;
        self.tree_nodes.insert(start);

        if !remade_costs {
            if let Some(last_start) = self.last_successful.clone().map(|v| v[0]) {
                if let Some(last_start) = _map.cell(last_start) {
                    let last_start = Vertex { c: last_start.0, r: last_start.1 };
                    if last_start != start {
                        let dist_to_last_start = self.d_vertex(start, last_start, _map, _state);
                        for ix in 0..self.costs.len() {
                            if self.costs[ix] != NO_PATH {
                                self.costs[ix] += dist_to_last_start;
                            }
                        }
                        self.parent.insert(last_start, start);
                        self.parent.remove(&start);
                        if let Some(near_start) = self.near(_map, start, &self.costs, &self.tree_nodes, steer_radius) {
                            self.insert_tree_node(_map, &near_start, start, _state.pose.position, &last_start, _clearance_m, _state);
                        } else {
                            println!("BAD BAD BAD BAD BAD BAD BAD");
                        }
                    }
                }
            }
        }

        let Some((gc, gr)) = _map.cell(_goal) else {
            // println!("6");
            return None;
        };
        let g_vert = Vertex { c: gc, r: gr };

        let dim = 2.0;
        let area =
            (_map.width as f64 * _map.resolution_m) * (_map.height as f64 * _map.resolution_m);

        let gamma = 2.1
            * ((1.0 + 1.0 / dim) as f64).powf(1.0 / dim)
            * (area / std::f64::consts::PI).powf(1.0 / dim);

        while Instant::now() < deadline_loop {
            let n = self.tree_nodes.len().max(2) as f64;

            let near_radius = (gamma * (n.ln() / n).powf(1.0 / dim)).min(steer_radius);

            // println!("{steer_radius}, {near_radius}");

            let x_rand;
            if rand::random_ratio(1, 7) {
                x_rand = g_vert;
            } else {
                x_rand = self.sample_free(_map, _clearance_m, g_vert);
            }
            let Some(x_nearest) = self.nearest(_map, &x_rand, &self.costs, &self.tree_nodes, _state) else {
                // println!("5");
                return self.last_successful.clone();
            };
            let x_new = self
                .steer(_map, x_nearest, x_rand, steer_radius)
                .expect("x_new really shouldn't be None");

            let px_new = _map
                .center(x_new.c, x_new.r)
                .expect("x_new should be in range");
            let px_nearest = _map
                .center(x_nearest.c, x_nearest.r)
                .expect("x_nearest should be in range");

            if self.costs[self.get_rep_index(_map, x_new)] == NO_PATH
                && self.edge_clear(_map, x_nearest, x_new, px_nearest, px_new, _clearance_m)
            {
                let mut nearby = self
                    .near(_map, x_new, &self.costs, &self.tree_nodes, near_radius)
                    .expect("x_new should've been in range");

                if !nearby.iter().any(|v| Self::same_cell(*v, x_nearest)) {
                    nearby.push(x_nearest);
                }

                let mut mn_x = None;
                let mut mn_c = f64::MAX;

                for x_near in &nearby {
                    let att_c =
                        self.d_vertex(*x_near, x_new, _map, _state) + self.costs[self.get_rep_index(_map, *x_near)];
                    if att_c >= mn_c {
                        continue;
                    }
                    let px_near = _map
                        .center(x_near.c, x_near.r)
                        .expect("x_near should really be in range");
                    if self.edge_clear(_map, *x_near, x_new, px_near, px_new, _clearance_m) {
                        mn_c = att_c;
                        mn_x = Some(x_near);
                    }
                }

                let Some(mn_x) = mn_x else {
                    continue;
                };

                self.parent.insert(x_new, *mn_x);
                self.tree_nodes.insert(x_new);
                let x_new_ix = self.get_rep_index(_map, x_new);
                self.costs[x_new_ix] = mn_c;

                // if px_new.distance(_goal) <= _goal_tolerance_m {
                //     let (path, dist) = self.construct_path(_map, &self.parent, x_new);
                //     if dist < self.last_dist {
                //         self.last_dist = dist;
                //         self.last_successful = Some(path.clone());
                //         return Some(path);
                //     }
                // }

                self.insert_tree_node(
                    _map,
                    &nearby,
                    x_new,
                    px_new,
                    mn_x,
                    _clearance_m,
                    _state
                )
            }
        }

        // self.last_successful.clone()

        if Instant::now() >= deadline_full {
            return self.last_successful.clone();
        }

        let mut mn_x: Option<Vertex> = self.nearest(_map, &g_vert, &self.costs, &self.tree_nodes, _state);
        let mut mn_d = f64::MAX;

        for g_near in self
            .near(
                _map,
                g_vert,
                &self.costs,
                &self.tree_nodes,
                _goal_tolerance_m,
            )
            .expect("goal not in range should've already been eliminated")
        {
            if Instant::now() >= deadline_full {
                return self.last_successful.clone();
            }
            let pg_near = _map
                .center(g_near.c, g_near.r)
                .expect("g_near really should be in range");
            let d = pg_near.distance(_goal);
            if d < mn_d {
                mn_d = d;
                mn_x = Some(g_near);
            }
        }

        let Some(mn_x) = mn_x else {
            // println!("01");
            return self.last_successful.clone();
        };

        let p_mn_x = _map
            .center(mn_x.c, mn_x.r)
            .expect("mn_x should be in range");

        if p_mn_x.distance(_goal) > _goal_tolerance_m {
            // println!("02");
            return self.last_successful.clone();
        }

        if Instant::now() >= deadline_full {
            return self.last_successful.clone();
        }
        let (path, dist) = self.construct_path(_map, &self.parent, mn_x);
        if Instant::now() >= deadline_full {
            return self.last_successful.clone();
        }
        if dist < self.last_dist {
            // println!("04");
            self.last_dist = dist;
            self.last_successful = Some(path.clone());
            Some(path)
        } else {
            // println!("03");
            self.last_successful.clone()
        }
    }
}
