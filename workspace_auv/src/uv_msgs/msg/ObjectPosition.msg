# World position of a tracked object

uint16 class_id
uint32 instance_id    # instance index within same class_id (0, 1, 2, ...)
string class_name
float32 world_x       # NED North (m)
float32 world_y       # NED East (m)
float32 world_z       # Depth (m)
float32 confidence    # Latest YOLO detection confidence; NOT localization quality
uint32 num_observations  # Retained ray count (bounded by max_history)

# Uncalibrated geometric quality heuristic [0,1], NOT probability/error bound.
# Dominated by transverse baseline; also uses parallax, spatial views, residuals.
float32 localization_quality
# The same supporting pair with greatest transverse baseline supplies these:
float32 baseline_m
float32 effective_baseline_m  # min baseline perpendicular to either target LOS
float32 parallax_deg
uint32 independent_views  # Supporting camera centres separated by >= 0.1 m
uint32 observation_frames  # Distinct nonzero image stamps in retained history
float32 ray_residual_m  # RMS of spatial-group median point-to-ray distances
float32 support_ratio  # Spatial groups within 0.5 m and 3 deg of estimated point
builtin_interfaces/Time last_observed  # Newest supporting image, never re-publish time
