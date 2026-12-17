import numpy as np, cv2
MPP = 0.004261354192311847          # meter_pixel_ratio dei parametri cam0_publisher
H, W = 153, 328
def valid_mask(img, er=7):
    m = (img.sum(2) > 40).astype(np.uint8)
    return cv2.erode(m, np.ones((er, er), np.uint8)) > 0
def blue_mask(img):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, (95, 90, 50), (130, 255, 255))
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
def grout(img):
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    th = cv2.morphologyEx(g, cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_RECT, (9, 9))).astype(np.float32)
    v = valid_mask(img) & ~cv2.dilate(blue_mask(img).astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
    th[~v] = 0
    return th, v
