# Simulator assets

- `mat.jpg`: image of the K6 mat (152 x 101 cm, 10 px/cm), dashes whitened. Made from the K6 product image by
  `tools/build_assets.py`. JPEG quality 90: the rendered image differs from the lossless version by 0.2 grey levels
  (checked), 5x smaller.
- Origin of the product image: taken from the internet, after finding the matching model of the mat.
- `road_mask.png`: 1 = road, from the same script (identical to the spike result).
- `route_checkpoints.csv`: points (cm) along one full lap (the whole snake, every turn), one every 40 cm of driving,
  taken from the path of a temporary Pure Pursuit run in the simulator. A lap = all checkpoints in order, then back
  into the start strip. The direction (counter-clockwise) and this definition of a lap are NOT confirmed by the
  lecturer.
