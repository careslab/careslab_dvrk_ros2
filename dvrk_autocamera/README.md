# autocamera

`StereoCameraInfoPublisher` publishes separate left and right `CameraInfo`
messages. Construct it with a node name and a dictionary keyed by `left` and
`right`. Each side requires `topic_name`, `frame_id`, `k_matrix`, `d_coeff`,
`r_matrix`, and `p_matrix`; `width` and `height` default to 640 and 480.
Pass the calibrated values for each camera, including the stereo baseline in
the right projection matrix. The optional `publish_rate` defaults to 30 Hz.
Add the publisher node to a ROS executor to publish the messages.
