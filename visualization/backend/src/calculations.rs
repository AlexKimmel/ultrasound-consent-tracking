use nalgebra::{Matrix4, Vector4};

struct Sphere {
    x: f64,
    y: f64,
    z: f64,
    radius: f64,
}

enum Mode {
    Bancroft = 0, // GPS calculations using three spheres and one for offset calculations
}

fn minkowski_dot(u: &Vector4<f64>, v: &Vector4<f64>) -> f64 {
    u[0] * v[0] + u[1] * v[1] + u[2] * v[2] - u[3] * v[3]
}
fn get_coordinates(
    mode: Mode,
    s1: Sphere,
    s2: Sphere,
    s3: Sphere,
    s4: Sphere,
) -> (f64, f64, f64, f64) {
    match mode {
        Mode::Bancroft => {
            // GPS
            let a: [[f64; 4]; 4] = [
                [s1.x, s1.y, s1.z, s1.radius],
                [s2.x, s2.y, s2.z, s2.radius],
                [s3.x, s3.y, s3.z, s3.radius],
                [s4.x, s4.y, s4.z, s4.radius],
            ];
            let a_mat = Matrix4::from_fn(|row, col| a[row][col]);

            let r = Vector4::from(a.map(|row| {
                0.5 * (row[0] * row[0] + row[1] * row[1] + row[2] * row[2] - row[3] * row[3])
            }));

            let ones = Vector4::repeat(1.0);

            let lu = a_mat.lu();

            let mut p = lu.solve(&r).expect("Singular matrix A");
            p[3] = -p[3]; // Multiply by M = diag(1, 1, 1, -1)

            let mut q = lu.solve(&ones).expect("Singular matrix A");
            q[3] = -q[3]; // Multiply by M = diag(1, 1, 1, -1)

            let e = minkowski_dot(&q, &q);
            let f = 2.0 * (minkowski_dot(&p, &q) - 1.0);
            let g = minkowski_dot(&p, &p);

            let disc = (f * f - 4.0 * e * g).max(0.0).sqrt();
            let lambdas = [(-f + disc) / (2.0 * e), (-f - disc) / (2.0 * e)];

            let mut best_u = [0.0; 4];
            let mut best_residual = f64::INFINITY;

            for lam in lambdas {
                // Reconstruct candidate u = p + lam * q = [x, y, z, b]
                let u = [
                    p[0] + lam * q[0],
                    p[1] + lam * q[1],
                    p[2] + lam * q[2],
                    p[3] + lam * q[3],
                ];

                // Check against the un-squared equations: ||pos - center_i|| == radius_i - b
                let mut residual = 0.0;
                for row in &a {
                    let dx = u[0] - row[0];
                    let dy = u[1] - row[1];
                    let dz = u[2] - row[2];
                    let dist = (dx * dx + dy * dy + dz * dz).sqrt();
                    let err = dist - (row[3] - u[3]);
                    residual += err * err;
                }

                if residual < best_residual {
                    best_residual = residual;
                    best_u = u;
                }
            }

            (best_u[0], best_u[1], best_u[2], best_u[3])
        }
    }
}

#[cfg(test)]
#[path = "tests/calculations.rs"]
mod tests;
