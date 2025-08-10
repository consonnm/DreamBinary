import cv2
import numpy as np


def find_marker(template_img, target_img, good_count_threshold=10, draw=False) -> int:
    # 初始化 ORB 特征检测器
    orb = cv2.ORB_create()

    # 在模板图像和目标图像中检测关键点和计算描述符
    kp1, des1 = orb.detectAndCompute(template_img, None)
    kp2, des2 = orb.detectAndCompute(target_img, None)

    if kp1 is None or kp2 is None or des1 is None or des2 is None:
        return 0

    # 初始化暴力匹配器
    bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)

    # 使用描述符进行匹配
    matches = bf.match(des1, des2)

    # 对匹配结果按距离进行排序
    matches = sorted(matches, key=lambda x: x.distance)
    good_matches = matches[: good_count_threshold * 2]

    # 使用 RANSAC 算法估计单应性矩阵
    src_pts = np.float32([kp1[m.queryIdx].pt for m in good_matches]).reshape(-1, 1, 2)
    dst_pts = np.float32([kp2[m.trainIdx].pt for m in good_matches]).reshape(-1, 1, 2)

    M, mask = cv2.findHomography(src_pts, dst_pts, cv2.RANSAC, 5.0)
    matches_mask = mask.ravel().tolist()
    good_count = np.sum(matches_mask)
    if draw:
        h, w = template_img.shape[:2]
        pts = np.float32([[0, 0], [0, h - 1], [w - 1, h - 1], [w - 1, 0]]).reshape(-1, 1, 2)
        dst = cv2.perspectiveTransform(pts, M)
        image_bgr = target_img if len(target_img.shape) == 3 else cv2.cvtColor(target_img, cv2.COLOR_GRAY2BGR)
        cv2.polylines(image_bgr, [np.int32(dst)], True, (0, 255, 0), 3, cv2.LINE_AA)
        draw_params = dict(
            matchColor=(0, 255, 0),  # 绿色匹配线
            singlePointColor=None,
            matchesMask=matches_mask,  # 只绘制被认为是内点的匹配
            flags=cv2.DRAW_MATCHES_FLAGS_DRAW_RICH_KEYPOINTS,
        )
        img_matches = cv2.drawMatches(template_img, kp1, image_bgr, kp2, good_matches, None, **draw_params)
        cv2.imwrite("tmp.jpg", img_matches)
    return good_count


if __name__ == "__main__":
    template_img_path = "catkin_ws/imgs/marker.png"
    target_img_path = "image_7e371a.png"
    template_img = cv2.imread(template_img_path, cv2.IMREAD_GRAYSCALE)
    target_img = cv2.imread(target_img_path, cv2.IMREAD_GRAYSCALE)
    good_count = find_marker(template_img, target_img, good_count_threshold=5, draw=True)
    print(good_count)
