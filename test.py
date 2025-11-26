import numpy as np
import json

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
                0.09999998185742517,
                0.000060237048443454387,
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
        "tag": "_pos_1",
        "transform": {
            "pos": [
                0.09444297101510513,
                0.09990571581724826,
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
        "tag": "_pos_2",
        "transform": {
            "pos": [
                -0.004935905670966416,
                0.1110340071729803,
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
        "tag": "_pos_3",
        "transform": {
            "pos": [
                0.08058708741023779,
                0.05920913231558495,
                0.0
            ]
        }
    }
]

# The target distance in meters and tolerance for floating-point comparison
TARGET_DISTANCE = 0.1
TOLERANCE = 1e-5 # 0.00001 m

# 1. Extract all position vectors
positions = [np.array(p["transform"]["pos"]) for p in data]
tags = [p["tag"] for p in data]

# 2. Function to calculate Euclidean distance
def calculate_distance(p1, p2):
    return np.linalg.norm(p1 - p2)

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