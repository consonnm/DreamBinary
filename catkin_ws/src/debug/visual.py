import time

import cv2
import numpy as np


def save_image(cv_image, tag: str = ""):
    current_time = time.time()
    cv2.imwrite(f"/user_log/{current_time}_{tag}.jpg", cv_image)


def vis_pointcloud(points: np.ndarray, tag: str = "", map_resolution=0.1, map_size=1000):
    if len(points) == 0:
        print("No points to visualize")
        return

    # 使用与Map类相同的坐标系统
    map_center = map_size // 2
    image = np.zeros((map_size, map_size, 3), dtype=np.uint8)

    for point in points:
        x, y, _ = point
        # 使用与Map.world_to_map相同的转换逻辑
        map_x = int(round(x / map_resolution) + map_center)
        map_y = int(round(y / map_resolution) + map_center)

        # 确保索引在范围内
        if 0 <= map_x < map_size and 0 <= map_y < map_size:
            image[map_y, map_x] = [255, 255, 255]

    save_image(np.flipud(image), tag)


if __name__ == "__main__":
    # random generate points
    points = np.random.rand(100, 3)
    vis_pointcloud(points, "test")
