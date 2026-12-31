# WoLF navigation utilities

This reference describes the independent navigation repository. It is not a
runtime contract of the [maintained WoLF locomotion distribution](https://github.com/graiola/wolf).

## Map annotation frame and timestamp contract

`map_annotator_node` back-projects RGB detections with registered depth and
camera intrinsics. RGB, depth, and camera calibration must identify the same
ROS optical frame (`x` right, `y` down, `z` forward). A body-oriented camera
link must never be substituted for that optical frame.

The RGB image timestamp is the observation time. The node uses that timestamp
for the camera-to-map TF lookup and preserves it in `MapAnnotations.header`.
Callback receipt/publication time is not measurement time. Depth is accepted
only when its frame agrees with RGB and its timestamp is within
`max_depth_age_s`; inconsistent metadata is rejected with a diagnostic.

After a valid processing cycle, the node also publishes an empty, timestamped
`MapAnnotations` array when there are no accepted targets. This is a live
negative observation, allowing consumers to distinguish no-target from a
silent provider. The node suppresses that empty heartbeat when source metadata
is rejected or an eligible detection could not be localized; failures must not
masquerade as evidence that the scene is clear.
