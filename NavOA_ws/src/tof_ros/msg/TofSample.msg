# One TOF channel sample. distance_raw is in millimetres.
float64 distance_m       # distance_raw * scale (0.0 if distance_raw == 0)
uint16  distance_raw     # millimetres
uint8   confidence       # 0..255 (host_monitor names this confidence_percent)
uint16  peak
uint8   checksum
uint8   flags            # M8001 driver flags; detailed fields are in TofScan
