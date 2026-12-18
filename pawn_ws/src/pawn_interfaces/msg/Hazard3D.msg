std_msgs/Header header          # frame_id: "world"
uint32 hazard_id                # Unique deduplicated ID
uint8 drone_id                  # Drone that discovered it
string hazard_type              # Strictly: "HUMAN", "CRACK", or "FALL_RISK"
float32 confidence              # 0.0 to 1.0
float32 severity_score          # 0.0 to 10.0
geometry_msgs/Point position    # 3D [X, Y, Z] coordinates in "world" frame
geometry_msgs/Vector3 normal    # Surface normal of the wall/floor at [X, Y, Z]
sensor_msgs/CompressedImage crop_thumbnail
