import cv2
import numpy as np

# Initial target HSV color and tolerance
target_color = np.array([120, 200, 150])  # Default sample color (H, S, V)
tolerance = 25  # Tolerance window for H, S, and V
hsv_frame_global = None


# Mouse callback function to sample color on click AND change tolerance with scroll wheel
def mouse_callback(event, x, y, flags, param):
  global target_color, tolerance, hsv_frame_global

  # Left-click to sample new color
  if event == cv2.EVENT_LBUTTONDOWN and hsv_frame_global is not None:
    pixel_hsv = hsv_frame_global[y, x]
    target_color = np.array(
        [int(pixel_hsv[0]), int(pixel_hsv[1]), int(pixel_hsv[2])]
    )
    print(f"Sampled New Target HSV: {target_color}")

  # Scroll wheel to adjust tolerance
  elif event == cv2.EVENT_MOUSEWHEEL:
    if flags > 0:
      tolerance = min(100, tolerance + 5)  # Scroll up increases tolerance
    else:
      tolerance = max(5, tolerance - 5)  # Scroll down decreases tolerance
    print(f"Tolerance Updated: {tolerance}")


# Initialize webcam (changed back to 0 by default, change to 1 if needed)
cap = cv2.VideoCapture(1)

window_name = "Perforated Sphere Detector"
cv2.namedWindow(window_name)
cv2.setMouseCallback(window_name, mouse_callback)

print(
    "Starting video feed... Click sphere to sample color, use scroll wheel to"
    " adjust tolerance. Press 'q' to quit."
)

while True:
  ret, frame = cap.read()
  if not ret:
    print("Failed to grab frame.")
    break

  # 1. Convert BGR to HSV
  hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
  hsv_frame_global = hsv

  # Compute lower and upper boundaries dynamically using the single target color + tolerance
  lower_color = np.clip(
      target_color - np.array([tolerance, tolerance, tolerance]), [0, 50, 50], [179, 255, 255]
  )
  upper_color = np.clip(
      target_color + np.array([tolerance, tolerance, tolerance]), [0, 50, 50], [179, 255, 255]
  )

  # 2. Create mask for target color
  mask = cv2.inRange(hsv, lower_color, upper_color)

  # 3. Handle holes: Use morphological 'closing' to fill gaps/holes inside the sphere
  kernel = np.ones((11, 11), np.uint8)
  mask_closed = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
  mask_closed = cv2.GaussianBlur(mask_closed, (9, 9), 2)

  # 4. Find contours of the processed mask
  contours, _ = cv2.findContours(
      mask_closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
  )

  for c in contours:
    cv2.drawContours(frame, [c], -1, (255, 255, 255), 2)
    area = cv2.contourArea(c)
    if area > 500:  # Minimum pixel area threshold
      (x, y), radius = cv2.minEnclosingCircle(c)
      center = (int(x), int(y))
      radius = int(radius)

      perimeter = cv2.arcLength(c, True)
      if perimeter > 0:
        circularity = (4 * np.pi * area) / (perimeter * perimeter)

        if circularity > 0.25:
          # Valid circle
          cv2.circle(frame, center, radius, (0, 255, 0), 2)
          cv2.circle(frame, center, 2, (0, 0, 255), 3)
        else:
          # Low circularity shape
          cv2.circle(frame, center, radius, (255, 255, 0), 4)

  # 5. Draw current Target Color, Tolerance, and ranges text on the preview
  cv2.putText(
      frame,
      f"Target HSV: {target_color.tolist()} | Tol: {tolerance}",
      (10, 30),
      cv2.FONT_HERSHEY_SIMPLEX,
      0.5,
      tuple(target_color.tolist()),
      2,
  )
  cv2.putText(
      frame,
      "Click to sample color | Scroll wheel to change tolerance",
      (10, 60),
      cv2.FONT_HERSHEY_SIMPLEX,
      0.5,
      (200, 200, 200),
      1,
  )

  # Show live preview
  cv2.imshow(window_name, frame)

  if cv2.waitKey(1) & 0xFF == ord("q"):
    break

cap.release()
cv2.destroyAllWindows()