std_msgs/Header header          # MUST match the timestamp of the source video frame
uint8 drone_id                  # 1, 2, ...
string hazard_type              # Strictly: "HUMAN", "CRACK", or "FALL_RISK"
float32 confidence              # 0.0 to 1.0
float32 severity_score          # 0.0 to 10.0 (used for crack angle/width & fall risk)
float32[4] bbox_xywh            # Normalized [x_center, y_center, w, h] (0.0 to 1.0)
float32[2] raycast_uv           # Normalized [u, v] target pixel to project onto 3D SLAM wall/floor
sensor_msgs/CompressedImage crop_thumbnail
