// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays projected bounds, traversal, WR-21 and the spatial item index regressions.

use std::error::Error;

use solidcore::{
    error::Result,
    geom::{
        extent1d::Extent1d,
        extent3d::Extent3d,
        global_solver::{GlobalSolve, GlobalSolver, OperationCategory, SolutionRequested, SolveRequest, SolverOperation},
        solution_array::{ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType, SortKey},
        tree::{NodeGeomType, Tree, TreeNode},
    },
    Vec3,
};

use super::conical_apex_and_torus_offset::emit;

pub fn run() -> std::result::Result<(), Box<dyn Error>> {
    projected_bounds()?;
    traversal()?;
    duplicate_maxima()?;
    spatial_index()?;
    Ok(())
}

#[derive(Clone, Copy, PartialEq)]
struct Curve;

impl SolutionObject for Curve {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(Extent1d::from_min_max(0., 1.))
    }
}

fn extent(a: [f64; 3], b: [f64; 3]) -> Extent3d {
    Extent3d::from_points(Vec3::from_array(a), Vec3::from_array(b))
}

fn leaf(bounds: Extent3d) -> TreeNode<Curve> {
    let mut node = TreeNode::new();
    node.bbox = bounds;
    node
}

fn tree(bounds: Extent3d) -> Tree<Curve> {
    let mut result = Tree::new(None);
    let id = result.add_node(leaf(bounds));
    result.set_top_node(Some(id));
    result
}

fn split_tree(x: f64) -> Tree<Curve> {
    let mut result = tree(extent([x, 0., 0.], [x + 2., 1., 1.]));
    let root = result.top_node().unwrap();
    let first = result.add_node(leaf(extent([x, 0., 0.], [x + 1., 1., 1.])));
    let second = result.add_node(leaf(extent([x + 1., 0., 0.], [x + 2., 1., 1.])));
    let parent = result.node_mut(root).unwrap();
    parent.child1 = Some(first);
    parent.child2 = Some(second);
    for child in [first, second] {
        result.node_mut(child).unwrap().parent = Some(root);
    }
    result
}

fn projected_bounds() -> Result<()> {
    let first = tree(extent([0.; 3], [0.; 3]));
    let second = tree(extent([2., 0., 7.], [4., 0., 7.]));
    let mut solver = GlobalSolver::with_trees(&first, &second, 0);
    let branch = [first.top_node(), second.top_node(), None];
    let min = SolverOperation::ProjectedMinimize;
    let max = SolverOperation::ProjectedMaximize;
    for (name, scale) in [("projected-small", 0.5), ("projected-unit", 1.),
        ("projected-large", 2.), ("projected-reversed", -2.)]
    {
        let q = scale * scale;
        solver.opt_vectors = vec![Vec3::Z * scale];
        let mut row = Vec::new();
        for (operation, value, tol) in [
            (min, 2.5 * q, 0.), (min, 1.5 * q, 0.), (max, 3.5 * q, 0.), (max, 4.5 * q, 0.),
            (min, 2. * q - 0.0625, 0.125), (min, 2. * q - 0.25, 0.125),
            (max, 4. * q + 0.0625, 0.125), (max, 4. * q + 0.25, 0.125),
        ] {
            solver.operation = operation;
            solver.tolerance_3d = tol;
            solver.best_answer_so_far_sq = value * value;
            row.push(flag(solver.branch_may_contain_answers(&branch)?));
        }
        emit(name, row);
    }

    let point = extent([1.75, 0., 2.], [1.75, 0., 2.]);
    let separate = extent([3., 0., 2.], [3., 0., 2.]);
    let contains = extent([0., 0., 2.], [2., 0., 2.]);
    let mut row = Vec::new();
    for (a, b) in [(point, separate), (separate, point), (point, contains), (contains, point), (point, point)] {
        let first = tree(a);
        let second = tree(b);
        let mut solver = GlobalSolver::with_trees(&first, &second, 0);
        solver.opt_vectors = vec![Vec3::Z, Vec3::Z, Vec3::ZERO];
        solver.operation = SolverOperation::PerspectiveIntersect;
        solver.tolerance_3d = 0.;
        row.push(flag(solver.branch_may_contain_answers(&[first.top_node(), second.top_node(), None])?));
    }
    emit("perspective", row);
    Ok(())
}

fn traversal() -> Result<()> {
    for (name, operation, shift, count) in [
        ("traverse-intersect", SolverOperation::Intersect, 1.5, 2),
        ("traverse-min", SolverOperation::Minimize, 5., 2),
        ("traverse-max", SolverOperation::Maximize, 5., 2),
        ("traverse-three", SolverOperation::Intersect, 0., 3),
    ] {
        let (first, second, third) = (split_tree(0.), split_tree(shift), split_tree(0.5));
        let mut solver = GlobalSolver::with_trees(&first, &second, 0);
        if count == 3 {
            solver.trees[2] = Some(&third);
            solver.set_num_trees(count);
        }
        let mut output = SolutionArray::new();
        solver.solve_it(&SolveRequest { operation, tolerance_3d: 0., ..SolveRequest::default() }, &mut output)?;
        let mut row = vec![solver.best_answer_so_far_sq];
        for solution in output.as_slice() {
            row.extend(solution.nodes[..count].iter().map(|node| node.unwrap().0 as f64));
        }
        emit(name, row);
    }
    Ok(())
}

fn duplicate_maxima() -> Result<()> {
    let candidate = |value, parameter| {
        let mut solution = Solution::new();
        solution.solution_type = SolutionType::SingleValue;
        solution.num_objects = 1;
        solution.num_variables = 1;
        solution.objects[0] = Some(Curve);
        solution.start.solution_value = value;
        *solution.start.param_mut(0).unwrap() = parameter;
        solution
    };
    let (interior, boundary, tie) = (candidate(0.42578125, 0.50001), candidate(0.425781242, 0.5), candidate(0.42578125, 0.50002));
    let mut row = Vec::new();
    for operation in [SolverOperation::Maximize, SolverOperation::DirectedMaximize, SolverOperation::ProjectedMaximize] {
        for order in [[interior, boundary, tie], [boundary, interior, tie]] {
            let mut solver = GlobalSolver::new();
            solver.set_solver_operation(operation);
            solver.set_operation_category(OperationCategory::Maximize);
            solver.set_solution_requested(SolutionRequested::All);
            solver.set_3d_tolerance(1e-5);
            solver.set_best_answer_so_far_sq(0.);
            for solution in &order {
                solver.add_sorted_solution(solution, SortKey::BySolutionValue, true)?;
            }
            let stored = solver.solutions.at(0)?;
            row.extend([solver.solutions.len() as f64, stored.start.solution_value,
                stored.start.param(0)?, solver.best_answer_so_far_sq]);
        }
    }
    emit("duplicate-maxima", row);
    Ok(())
}

fn spatial_index() -> Result<()> {
    let unit = extent([0.; 3], [1.; 3]);
    let far = extent([5.; 3], [6.; 3]);
    let mut index = Tree::<u32>::new_spatial(&extent([0.; 3], [10.; 3]));
    for i in 0..30u32 {
        let x = f64::from(i) * 0.3;
        index.add_to_spatial_tree(&extent([x, 0., 0.], [x + 0.1, 0.1, 0.1]), Some(i), NodeGeomType::Default)?;
    }
    let mut found: Vec<_> = index.objects_in_box(&extent([0.; 3], [0.35, 1., 1.]))?.into_iter().flatten().collect();
    found.sort_unstable();
    let mut row = vec![index.nodes().len() as f64, index.object_list()?.len() as f64,
        flag(index.intersects_box(&unit)?), flag(index.intersects_box(&extent([20.; 3], [21.; 3]))?)];
    row.extend(found.into_iter().map(f64::from));
    emit("spatial-index", row);

    let mut index = Tree::new_spatial(&unit);
    index.add_to_spatial_tree(&unit, Some(1), NodeGeomType::LineSeg)?;
    index.add_to_spatial_tree(&far, Some(2), NodeGeomType::LineSeg)?;
    let top = index.node(index.top_node().unwrap())?;
    let mut row = vec![flag(top.geom_type == NodeGeomType::LineSeg), index.object_list()?.len() as f64];
    row.extend(top.bbox.min().to_array());
    row.extend(top.bbox.max().to_array());
    index.add_to_spatial_tree(&extent([-9.; 3], [0.; 3]), None, NodeGeomType::Default)?;
    row.push(index.object_list()?.len() as f64);
    emit("spatial-grow", row);

    let mut index = Tree::new_spatial(&extent([0.; 3], [10.; 3]));
    index.add_to_spatial_tree(&unit, Some(7), NodeGeomType::Default)?;
    index.add_to_spatial_tree(&extent([0.5; 3], [2.; 3]), Some(7), NodeGeomType::Default)?;
    let entries = index.object_list()?;
    let mut row = vec![entries.len() as f64];
    let stored = index.list(entries[0])?.bbox;
    row.extend(stored.min().to_array());
    row.extend(stored.max().to_array());
    row.push(flag(index.rm_from_spatial_tree(&unit, Some(7))?));
    row.push(flag(index.rm_from_spatial_tree(&unit, Some(7))?));
    row.push(index.object_list()?.len() as f64);
    emit("spatial-extend-and-remove", row);
    Ok(())
}

fn flag(value: bool) -> f64 {
    if value { 1. } else { 0. }
}
