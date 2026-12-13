######################################
# Camera pipeline calibration script #
# for unused camera-based autonomous #
# opmode                             #
######################################

import os
import tkinter as tk

os.environ["OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS"] = "0"
import cv2
import numpy as np

root = tk.Tk("Sliders")
wrapper = tk.Frame(root)
wrapper.pack(padx=5, pady=5)

sliders = 0


def slider(name, from_, to, step=1):
    global sliders
    value = from_

    def set(x):
        nonlocal value
        value = int(float(x))

    tk.Label(wrapper, text=name).grid(row=sliders, column=0)
    tk.Scale(
        wrapper,
        from_=from_,
        to=to,
        resolution=step,
        command=set,
        orient=tk.HORIZONTAL,
        length=260,
    ).grid(row=sliders, column=1)
    sliders += 1
    return (lambda: value), (lambda x: (value := x))


def range_slider(name, from_, to, step=1, initial=None):
    global sliders

    if initial is None:
        initial = (from_, to)

    value = [initial[0], initial[1]]

    tk.Label(wrapper, text=name).grid(row=sliders, column=0, rowspan=2, sticky="w")

    controls = tk.Frame(wrapper)
    controls.grid(row=sliders, column=1, sticky="ew")

    sliders += 2

    def set_min(x):
        v = int(float(x))
        value[0] = v

        if value[0] > value[1]:
            value[1] = value[0]
            max_scale.set(value[1])

    def set_max(x):
        v = int(float(x))
        value[1] = v

        if value[1] < value[0]:
            value[0] = value[1]
            min_scale.set(value[0])

    min_scale = tk.Scale(
        controls,
        from_=from_,
        to=to,
        resolution=step,
        orient=tk.HORIZONTAL,
        command=set_min,
        length=260,
    )
    min_scale.pack()

    max_scale = tk.Scale(
        controls,
        from_=from_,
        to=to,
        resolution=step,
        orient=tk.HORIZONTAL,
        command=set_max,
        length=260,
    )
    max_scale.pack()

    min_scale.set(value[0])
    max_scale.set(value[1])

    def st(t):
        nonlocal value
        value[0] = t[0]
        value[1] = t[1]

    return (lambda: tuple(value)), st


def maxby(it, f):
    _none = object()
    maxima = _none
    maxima_f = _none
    for i in it:
        if maxima is _none:
            maxima = i
            maxima_f = f(i)
            continue
        i_f = f(i)
        if i_f > maxima_f:
            maxima = i
            maxima_f = i_f
    return maxima


canny_t1, _ = slider("Canny Tres 1", 1, 100)
canny_t2, _ = slider("Canny Tres 2", 1, 100)
blur, _ = slider("Blur", 1, 129, 2)
minarea, _ = slider("Min area", 0, 1000, 1)
hue_range, _ = range_slider("Hue Limit", 0, 180)
saturation_range, _ = range_slider("Saturation Limit", 0, 255)
value_range, _ = range_slider("Value Limit", 0, 255)


def pipeline(image):
    blurry = cv2.medianBlur(image, blur())
    gray = cv2.cvtColor(blurry, cv2.COLOR_RGB2GRAY)
    hsv = cv2.cvtColor(blurry, cv2.COLOR_RGB2HSV)
    h, s, v = cv2.split(hsv)
    annotated = cv2.merge([(h * 1.41666).astype(np.uint8), s, v])
    tresh = cv2.inRange(
        hsv,
        (hue_range()[0], saturation_range()[0], value_range()[0]),
        (hue_range()[1], saturation_range()[1], value_range()[1]),
    )
    blurry_tresh = cv2.medianBlur(tresh, 17)
    canny = cv2.Canny(gray, canny_t1(), canny_t2())
    blurry_canny = cv2.medianBlur(canny, 1)
    contours, _ = cv2.findContours(tresh, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
    big_contours = [c for c in contours if cv2.contourArea(c) > minarea()]
    for contour in big_contours:
        # if len(big_contours) > 0:
        # contour = maxby(big_contours, lambda x: cv2.contourArea(x))
        cv2.drawContours(annotated, [contour], -1, (255, 255, 255), 2)
        minar = cv2.boundingRect(contour)
        cv2.rectangle(annotated, minar, color=(0, 0, 0), thickness=2)
    return annotated, []


cap = cv2.VideoCapture(1)
cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, -1)
cap.set(cv2.CAP_PROP_EXPOSURE, -7)

annotations_win = "Annotations"
cv2.namedWindow(annotations_win)
cam_win = "Cam"
cv2.namedWindow(cam_win)
TOLERANCE_SATURATION = 0.4
TOLERANCE_VALUE = 0.4


def click_event(event, x, y, flags, param):
    global low_bd, high_bd
    if event == cv2.EVENT_LBUTTONDOWN:
        ret, frame = cap.read()
        hsv_frame = cv2.cvtColor(frame, cv2.COLOR_RGB2HSV)
        print(hsv_frame[y, x])
        low_bd, high_bd = (
            hsv_frame[y, x, 0] * 0.95,
            hsv_frame[y, x, 1] * (1 - TOLERANCE_SATURATION),
            hsv_frame[y, x, 2] * (1 - TOLERANCE_VALUE),
        ), (
            hsv_frame[y, x, 0] * 1.05,
            hsv_frame[y, x, 1] * (1 + TOLERANCE_SATURATION),
            hsv_frame[y, x, 2] * (1 + TOLERANCE_VALUE),
        )


cv2.setMouseCallback(cam_win, click_event)

while cv2.getWindowProperty(annotations_win, 0) >= 0:
    root.update()
    ret, frame = cap.read()
    if not ret:
        print("Failed to grab frame.")
        break
    annotated, annotations = pipeline(frame)
    cv2.imshow(annotations_win, annotated)
    cv2.imshow(cam_win, frame)

    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

cap.release()
cv2.destroyAllWindows()
