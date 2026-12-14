# In cloud.header.frame_id: metres = origin + resolution * signed_cell.
uint8 FIXED32=1
uint8 PACKED24=2
uint8 format
float64 resolution
float64[3] origin
# XYZ: INT32 or three little-endian UINT8 bytes per axis, two's complement.
# All fields following XYZ retain their original bytes.
sensor_msgs/PointCloud2 cloud
