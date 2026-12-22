# The FINAL preview costmap of ONE update (after inflation), published by
# rover_preview_layers/CertifyLayer, together with the exclusion mask generation that
# GenerationMaskLayer wrote in THAT SAME update. One message = one update: the generation
# is bound to the grid, not inferred from timing (Codex review 2026-12-23).
std_msgs/Header header       # stamp = this update, frame = the costmap's global frame
string instance              # random per costmap process start: a restart = a new seq space
uint64 seq                   # update counter, strictly increasing within one instance
string generation            # mask generation written in this update; '' = no mask applied
string request_id
uint64 epoch
string session_id
nav_msgs/OccupancyGrid grid  # OccupancyGrid values as Costmap2DPublisher: 100 lethal,
                             # 99 inscribed, 1..98 inflation, 0 free, -1 unknown
