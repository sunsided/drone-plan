//! Generates the two unit meshes everything is built from.

use game_toolkit::prelude::MeshVertex;

use crate::view::to_f32;

/// The number of flat sides that approximate a cylinder.
const CYLINDER_SIDES: u16 = 40;

/// The vertices and triangle indices of a mesh.
pub type Geometry = (Vec<MeshVertex>, Vec<u16>);

/// A cube with edge length 1, centered at the origin.
pub fn cube() -> Geometry {
    let mut geometry = Geometry::default();

    for axis in 0..3 {
        for sign in [-0.5, 0.5] {
            push_quad(&mut geometry, cube_face(axis, sign));
        }
    }

    geometry
}

/// A cylinder with radius 1 from the ground at `y = 0` to `y = 1`, open at the bottom.
pub fn cylinder() -> Geometry {
    let mut geometry = Geometry::default();

    for side in 0..CYLINDER_SIDES {
        let (a, b) = (rim(side), rim(side + 1));

        push_quad(
            &mut geometry,
            [
                ([a[0], 0.0, a[1]], [a[0], 0.0, a[1]]),
                ([a[0], 1.0, a[1]], [a[0], 0.0, a[1]]),
                ([b[0], 1.0, b[1]], [b[0], 0.0, b[1]]),
                ([b[0], 0.0, b[1]], [b[0], 0.0, b[1]]),
            ],
        );
        push_triangle(
            &mut geometry,
            [[0.0, 1.0, 0.0], [b[0], 1.0, b[1]], [a[0], 1.0, a[1]]].map(|p| (p, [0.0, 1.0, 0.0])),
        );
    }

    geometry
}

/// The corners and normals of the cube face at `sign` (±0.5) on `axis`, counter-clockwise
/// seen from outside.
fn cube_face(axis: usize, sign: f32) -> [([f32; 3], [f32; 3]); 4] {
    let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
    let mut normal = [0.0; 3];
    normal[axis] = sign * 2.0;

    [[-0.5, -0.5], [0.5, -0.5], [0.5, 0.5], [-0.5, 0.5]].map(|[along_u, along_v]| {
        let mut corner = [0.0; 3];
        corner[axis] = sign;
        // Mirroring one axis keeps the winding counter-clockwise on the negative side.
        corner[u] = along_u * normal[axis];
        corner[v] = along_v;

        (corner, normal)
    })
}

/// The point on the unit circle where cylinder side `side` begins.
fn rim(side: u16) -> [f32; 2] {
    let angle = std::f64::consts::TAU * f64::from(side) / f64::from(CYLINDER_SIDES);

    [to_f32(angle.cos()), to_f32(angle.sin())]
}

/// Appends a triangle of `(position, normal)` corners.
fn push_triangle(geometry: &mut Geometry, corners: [([f32; 3], [f32; 3]); 3]) {
    let (vertices, indices) = geometry;

    for (position, normal) in corners {
        let index = u16::try_from(vertices.len()).expect("meshes here have a few hundred vertices");

        indices.push(index);
        vertices.push(MeshVertex::new(position, normal));
    }
}

/// Appends a quad of `(position, normal)` corners in loop order.
fn push_quad(geometry: &mut Geometry, [a, b, c, d]: [([f32; 3], [f32; 3]); 4]) {
    push_triangle(geometry, [a, b, c]);
    push_triangle(geometry, [a, c, d]);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn triangles_wind_counter_clockwise_around_their_normals() {
        for (vertices, indices) in [cube(), cylinder()] {
            for triangle in indices.chunks(3) {
                let corners = [0, 1, 2].map(|i| vertices[usize::from(triangle[i])]);
                let edge = |to: usize, axis: usize| corners[to].pos[axis] - corners[0].pos[axis];
                let facing: f32 = (0..3)
                    .map(|axis| {
                        let (next, last) = ((axis + 1) % 3, (axis + 2) % 3);
                        let cross = edge(1, next) * edge(2, last) - edge(1, last) * edge(2, next);

                        cross * corners[0].normal[axis]
                    })
                    .sum();

                assert!(facing > 0.0, "{corners:?}");
            }
        }
    }
}
