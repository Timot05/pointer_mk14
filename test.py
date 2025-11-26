import numpy as np

# The provided data structure
data = [
    {
        "tag": "origin",
        "transform": {
            "pos": [
                0.0,
                0.0,
                0.0
            ],
            "quat": [
                1.0,
                0.0,
                0.0,
                0.0
            ]
        }
    },
    {
        "tag": "_pos_0",
        "transform": {
            "pos": [
                0.09776268408362931,
                0.014872942492380692,
                0.01487458175456376
            ],
            "quat": [
                0.8724474842911615,
                0.2704553843241184,
                0.23124033104466668,
                0.3349883304571518
            ]
        }
    },
    {
        "tag": "_pos_1",
        "transform": {
            "pos": [
                0.09871417506070607,
                0.08475626975335201,
                0.08639671284561738
            ],
            "quat": [
                0.9247805754954613,
                0.21293374361999726,
                0.285092396738373,
                0.1347680723918938
            ]
        }
    },
    {
        "tag": "_pos_2",
        "transform": {
            "pos": [
                0.016049607035086705,
                0.08696342506995058,
                0.14262568810140283
            ],
            "quat": [
                1.0,
                0.0,
                0.0,
                0.0
            ]
        }
    },
    {
        "tag": "_pos_3",
        "transform": {
            "pos": [
                0.048179221674853404,
                0.07263612927153311,
                0.04901790819706878
            ],
            "quat": [
                1.0,
                0.0,
                0.0,
                0.0
            ]
        }
    }
]

# The target distance in meters and tolerance for floating-point comparison
TARGET_DISTANCE = 0.1
TOLERANCE = 1e-5 # 0.00001 m

# 1. Extract all position vectors and quaternions
positions = [np.array(p["transform"]["pos"]) for p in data]
quaternions = [np.array(p["transform"]["quat"]) for p in data]
tags = [p["tag"] for p in data]

# 2. Function to calculate Euclidean distance
def calculate_distance(p1, p2):
    return np.linalg.norm(p1 - p2)

# 3. Quaternion utility functions
def quaternion_normalize(q):
    """Normalize a quaternion [w, x, y, z]"""
    norm = np.linalg.norm(q)
    if norm < 1e-10:
        return q
    return q / norm

def quaternion_conjugate(q):
    """Get the conjugate of a quaternion [w, x, y, z] -> [w, -x, -y, -z]"""
    return np.array([q[0], -q[1], -q[2], -q[3]])

def quaternion_multiply(q1, q2):
    """Multiply two quaternions q1 * q2 (Hamilton product)"""
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2
    ])

def quaternion_relative_rotation(q1, q2):
    """
    Calculate the relative rotation from q1 to q2, expressed in q1's coordinate system.
    Returns q_relative such that q_relative represents the rotation from q1's frame to q2's frame,
    but expressed in q1's coordinate system.
    q_relative = q1_conjugate * q2
    """
    q1_norm = quaternion_normalize(q1)
    q2_norm = quaternion_normalize(q2)
    q1_conj = quaternion_conjugate(q1_norm)
    q_relative = quaternion_multiply(q1_conj, q2_norm)
    return quaternion_normalize(q_relative)

def quaternion_rotate_vector(q, v):
    """
    Rotate a 3D vector v by quaternion q.
    Returns the rotated vector in the global coordinate system.
    """
    q = quaternion_normalize(q)
    # Convert vector to pure quaternion [0, vx, vy, vz]
    v_quat = np.array([0.0, v[0], v[1], v[2]])
    # Rotate: q * v_quat * q_conjugate
    q_conj = quaternion_conjugate(q)
    result_quat = quaternion_multiply(quaternion_multiply(q, v_quat), q_conj)
    # Extract the vector part (last 3 components)
    return result_quat[1:4]

def quaternion_to_axis_angle(q):
    """Convert quaternion [w, x, y, z] to axis-angle representation (angle in radians)"""
    q = quaternion_normalize(q)
    w, x, y, z = q
    
    # Handle identity quaternion
    if abs(w) > 1 - 1e-6:
        return np.array([1, 0, 0]), 0.0
    
    angle = 2 * np.arccos(np.clip(w, -1, 1))
    sin_half_angle = np.sqrt(1 - w*w)
    if sin_half_angle < 1e-6:
        axis = np.array([1, 0, 0])
    else:
        axis = np.array([x, y, z]) / sin_half_angle
    
    return axis, angle

def are_planes_parallel(normal1, normal2, tolerance=1e-5):
    """
    Check if two planes are parallel by checking if their normal vectors are parallel.
    Returns True if the normals are parallel (or anti-parallel), False otherwise.
    """
    # Normalize the vectors
    n1 = normal1 / np.linalg.norm(normal1)
    n2 = normal2 / np.linalg.norm(normal2)
    
    # Check if they are parallel: dot product should be close to ±1
    dot_product = np.dot(n1, n2)
    return np.isclose(abs(dot_product), 1.0, atol=tolerance)

# 3. Check distances between consecutive points (and last-to-first)
results = []
n_points = len(positions)

# Iterate through all points, checking distance to the *next* point (circularly)
for i in range(n_points):
    p1 = positions[i]
    tag1 = tags[i]
    
    # Next index: uses the modulo operator (%) to wrap around (circular check)
    next_i = (i + 1) % n_points
    p2 = positions[next_i]
    tag2 = tags[next_i]
    
    distance = calculate_distance(p1, p2)
    is_0_1m = np.isclose(distance, TARGET_DISTANCE, atol=TOLERANCE)
    
    results.append({
        "from": tag1,
        "to": tag2,
        "distance_m": distance,
        "is_0_1m": is_0_1m
    })
    
    print(f"Distance from '{tag1}' to '{tag2}': {distance:.6f} m. (Is ~0.1m: {is_0_1m})")

print("\n" + "="*60)
print("RELATIVE ROTATION ANALYSIS")
print("="*60)

# 4. Check relative rotations between consecutive quaternions (circularly)
rotation_results = []
n_points = len(quaternions)

for i in range(n_points):
    q1 = quaternions[i]
    tag1 = tags[i]
    
    # Next index: uses the modulo operator (%) to wrap around (circular check)
    next_i = (i + 1) % n_points
    q2 = quaternions[next_i]
    tag2 = tags[next_i]
    
    # Calculate relative rotation from q1 to q2
    q_relative = quaternion_relative_rotation(q1, q2)
    axis, angle = quaternion_to_axis_angle(q_relative)
    angle_degrees = np.degrees(angle)
    
    # Check if xy planes are parallel
    # The z-axis in each coordinate system is the normal to the xy plane
    z_axis_global = np.array([0.0, 0.0, 1.0])
    z1_global = quaternion_rotate_vector(q1, z_axis_global)
    z2_global = quaternion_rotate_vector(q2, z_axis_global)
    planes_parallel = are_planes_parallel(z1_global, z2_global, tolerance=TOLERANCE)
    
    rotation_results.append({
        "from": tag1,
        "to": tag2,
        "relative_quaternion": q_relative.tolist(),
        "axis": axis.tolist(),
        "angle_rad": angle,
        "angle_deg": angle_degrees,
        "z1_global": z1_global.tolist(),
        "z2_global": z2_global.tolist(),
        "xy_planes_parallel": planes_parallel
    })
    
    print(f"\nRelative rotation from '{tag1}' to '{tag2}':")
    print(f"  Quaternion [w, x, y, z]: [{q_relative[0]:.6f}, {q_relative[1]:.6f}, {q_relative[2]:.6f}, {q_relative[3]:.6f}]")
    print(f"  Axis: [{axis[0]:.6f}, {axis[1]:.6f}, {axis[2]:.6f}]")
    print(f"  Angle: {angle_degrees:.6f}° ({angle:.6f} rad)")
    
    # Check if it's approximately identity (no rotation)
    is_identity = np.isclose(angle, 0.0, atol=1e-5)
    if is_identity:
        print("  → No rotation (identity quaternion)")
    else:
        print("  → Rotation detected")
    
    # Check if xy planes are parallel
    print("\n  XY plane parallelism check:")
    print(f"  Z-axis of '{tag1}' in global coords: [{z1_global[0]:.6f}, {z1_global[1]:.6f}, {z1_global[2]:.6f}]")
    print(f"  Z-axis of '{tag2}' in global coords: [{z2_global[0]:.6f}, {z2_global[1]:.6f}, {z2_global[2]:.6f}]")
    if planes_parallel:
        print("  → XY planes are PARALLEL")
    else:
        print("  → XY planes are NOT parallel")