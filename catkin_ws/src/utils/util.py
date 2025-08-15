import numpy as np


def find_common_points(points_collections, tolerance=0.1):
    """
    Find common points that exist in all point collections using optimized vectorized operations
    """
    if not points_collections or len(points_collections) == 0:
        return np.array([])

    if len(points_collections) == 1:
        return points_collections[0]

    # Start with first collection as candidates
    common_points = points_collections[0]

    # Filter through each subsequent collection
    for collection in points_collections[1:]:
        if len(common_points) == 0:
            break

        # Vectorized distance computation using broadcasting
        # common_points: (n, 3), collection: (m, 3)
        # distances: (n, m) - distance from each common point to each collection point
        distances = np.linalg.norm(common_points[:, np.newaxis, :] - collection[np.newaxis, :, :], axis=2)

        # For each common point, check if minimum distance to any collection point < tolerance
        min_distances = np.min(distances, axis=1)
        valid_indices = min_distances <= tolerance

        # Keep only points that have a match in this collection
        common_points = common_points[valid_indices]

    return common_points
