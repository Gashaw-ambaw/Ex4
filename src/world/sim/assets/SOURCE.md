# Simulator assets

- `mat.jpg`: image of the K6 mat (152 x 101 cm, 10 px/cm), dashes whitened. Made from the K6 product image by
  `tools/build_assets.py`. JPEG quality 90: the rendered image differs from the lossless version by 0.2 grey levels
  (checked), 5x smaller.
- Origin of the product image: taken from the internet, after finding the matching model of the mat.
- `road_mask.png`: 1 = road, from the same script (identical to the spike result).
- `route_checkpoints.csv`: 15 points (cm) along one full lap on the dashed line (D1): right side, middle S, left
  side. First taken from a temporary Pure Pursuit run (2026-12-05); that run cut the middle S, so on 2026-12-08 the
  points were put in dashed-line order and two points were added on the middle S (proposed by A, checked on the
  mat image and with LanePilot in the simulator). A lap = all checkpoints in order, then back into the start
  strip. The direction (counter-clockwise) and this definition of a lap are NOT confirmed by the lecturer.
