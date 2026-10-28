from asyncio import trsock
import os
os.environ["OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS"] = "0"
import cv2
import numpy as np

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


low_bd, high_bd =  (42*180 * 0.95/360, 0, 0), (42*180*1.05/360, 255, 255)
def pipeline(image):
  blurry = cv2.medianBlur(image, 15)
  gray = cv2.cvtColor(blurry, cv2.COLOR_RGB2GRAY)
  hsv = cv2.cvtColor(blurry, cv2.COLOR_RGB2HSV)
  h, s, v = cv2.split(hsv)
  annotated = cv2.merge([(h*1.41666).astype(np.uint8), s, v])
  tresh = cv2.inRange(hsv, low_bd, high_bd)
  blurry_tresh = cv2.medianBlur(tresh, 17)
  canny = cv2.Canny(gray, 35, 40)
  contours, _ = cv2.findContours(tresh, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
  big_contours = [c for c in contours if cv2.contourArea(c) > 50]
  # for contour in contours:
  if len(big_contours) > 0:
    contour = maxby(big_contours, lambda x: cv2.contourArea(x))
    cv2.drawContours(annotated, [contour], -1, (255, 255, 255), 2)
    minar = cv2.boundingRect(contour)
    cv2.rectangle(annotated, minar, color=(0,0,0), thickness=2)
  return canny, []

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
    low_bd, high_bd =  (hsv_frame[y, x, 0] * 0.95, hsv_frame[y, x, 1]*(1-TOLERANCE_SATURATION), hsv_frame[y, x, 2]*(1-TOLERANCE_VALUE)), (hsv_frame[y, x, 0]*1.05, hsv_frame[y, x, 1]*(1+TOLERANCE_SATURATION), hsv_frame[y, x, 2]*(1+TOLERANCE_VALUE))
        

cv2.setMouseCallback(cam_win, click_event)

while cv2.getWindowProperty(annotations_win, 0) >= 0:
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