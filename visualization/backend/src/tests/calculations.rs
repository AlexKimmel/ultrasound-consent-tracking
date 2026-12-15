use super::{Mode, Sphere, get_coordinates};

fn sphere(x: f64, y: f64, z: f64, radius: f64) -> Sphere {
    Sphere { x, y, z, radius }
}

// The expected position is (2, 3, 4). Each measured radius is the distance
// from that point to the sphere center plus a common offset of 1 and any
// additional offset requested by a test.
fn known_spheres(additional_offset: f64) -> [Sphere; 4] {
    let offset = 1.0 + additional_offset;

    [
        sphere(0.0, 0.0, 0.0, 29.0_f64.sqrt() + offset),
        sphere(10.0, 0.0, 0.0, 89.0_f64.sqrt() + offset),
        sphere(0.0, 10.0, 0.0, 69.0_f64.sqrt() + offset),
        sphere(0.0, 0.0, 10.0, 7.0 + offset),
    ]
}

fn assert_close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-6,
        "expected {expected}, got {actual}"
    );
}

#[test]
fn bancroft_recovers_coordinate_and_radius_offset() {
    let [s1, s2, s3, s4] = known_spheres(0.0);
    let (x, y, z, offset) = get_coordinates(Mode::Bancroft, s1, s2, s3, s4);

    assert_close(x, 2.0);
    assert_close(y, 3.0);
    assert_close(z, 4.0);
    assert_close(offset, 1.0);
}

#[test]
fn adding_same_amount_to_all_radii_only_increases_offset() {
    let [s1, s2, s3, s4] = known_spheres(3.0);
    let (x, y, z, offset) = get_coordinates(Mode::Bancroft, s1, s2, s3, s4);

    assert_close(x, 2.0);
    assert_close(y, 3.0);
    assert_close(z, 4.0);
    assert_close(offset, 4.0);
}
