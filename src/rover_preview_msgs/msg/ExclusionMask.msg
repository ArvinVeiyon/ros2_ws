# Preview exclusion mask, bound to the request it was made for (rover_preview ros_ports.py).
# Consumed by rover_preview_layers/GenerationMaskLayer on the preview costmap.
std_msgs/Header header
string generation            # rover_preview.mask.generation_id(request, epoch, session, polygons)
string request_id
uint64 epoch                 # alignment epoch the request was judged in
string session_id            # alignment session
nav_msgs/OccupancyGrid grid  # frame map; 100 = keep out, -1 = no opinion (never 0)
