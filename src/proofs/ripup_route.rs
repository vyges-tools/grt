//! Kani proofs for taking a route back: every route on a 4 by 4 grid. Run: `cargo kani`.
use super::*;
use crate::estimate::EstimateGrid;
use crate::zroute::charge_z;

const N: i32 = 4;

fn point() -> (i32, i32) {
    let p: (i32, i32) = (kani::any(), kani::any());
    kani::assume((0..N).contains(&p.0) && (0..N).contains(&p.1));
    p
}

fn edges(g: &EstimateGrid) -> ([[f64; 3]; 4], [[f64; 4]; 3]) {
    let (mut h, mut v) = ([[0.0; 3]; 4], [[0.0; 4]; 3]);
    for y in 0..4 {
        for x in 0..3 {
            h[y][x] = g.h(x, y);
            v[x][y] = g.v(y, x);
        }
    }
    (h, v)
}

/// A route with two bends gives back what the router charged for it, edge by edge.
#[kani::proof]
#[kani::unwind(6)]
fn a_z_route_gives_back_what_it_charged() {
    let (a, b) = (point(), point());
    kani::assume(a.0 < b.0);
    let (hvh, z, cost): (bool, i32, i8) = (kani::any(), kani::any(), kani::any());
    let (ymin, ymax) = (a.1.min(b.1), a.1.max(b.1));
    kani::assume(if hvh { a.0 <= z && z < b.0 } else { ymin <= z && z < ymax });
    kani::assume((1..=3).contains(&cost));
    let mut g = EstimateGrid::new(N as usize, N as usize);
    let before = edges(&g);
    charge_z(&mut g, a, b, hvh, z, f64::from(cost));
    new_ripup(&mut g, a, b, &RoutedShape::Z { hvh, z_point: z }, cost);
    assert!(edges(&g) == before);
}

/// A route with one bend gives back its two runs and nothing else.
#[kani::proof]
#[kani::unwind(6)]
fn an_l_route_gives_back_its_two_runs() {
    let (a, b) = (point(), point());
    kani::assume(a.0 <= b.0);
    let x_first: bool = kani::any();
    let mut g = EstimateGrid::new(N as usize, N as usize);
    new_ripup(&mut g, a, b, &RoutedShape::L { x_first }, 1);
    let (hy, vx) = if x_first { (a.1, b.0) } else { (b.1, a.0) };
    let (h, v) = edges(&g);
    for i in 0..4 {
        for j in 0..3 {
            let on_h = i == hy && a.0 <= j && j < b.0;
            let on_v = i == vx && a.1.min(b.1) <= j && j < a.1.max(b.1);
            assert!(h[i as usize][j as usize] == if on_h { -1.0 } else { 0.0 });
            assert!(v[j as usize][i as usize] == if on_v { -1.0 } else { 0.0 });
        }
    }
}

/// A walked route gives back each step once, at the lower end of the step. Every walk of four steps, coming back over itself too.
#[kani::proof]
#[kani::unwind(6)]
fn a_walked_route_gives_back_each_step_once() {
    let mut grids = vec![point()];
    let (mut h, mut v) = ([[0i32; 3]; 4], [[0i32; 4]; 3]);
    for i in 0..4 {
        let ((px, py), q) = (grids[i], point());
        kani::assume((q.0 - px).abs() + (q.1 - py).abs() == 1);
        if q.1 == py {
            h[py as usize][px.min(q.0) as usize] -= 1;
        } else {
            v[py.min(q.1) as usize][px as usize] -= 1;
        }
        grids.push(q);
    }
    let mut g = EstimateGrid::new(N as usize, N as usize);
    let (a, b) = (grids[0], grids[4]);
    new_ripup(&mut g, a, b, &RoutedShape::Maze { grids, routelen: 4 }, 1);
    let (gh, gv) = edges(&g);
    for i in 0..4 {
        for j in 0..3 {
            assert!(gh[i][j] == f64::from(h[i][j]) && gv[j][i] == f64::from(v[j][i]));
        }
    }
}
