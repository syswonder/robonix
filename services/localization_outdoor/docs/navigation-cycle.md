# Paired localization interface for cycle navigation

The JSON on the status ROS 2 topic adds an optional `navigation_sample`. The object is provided only when localization is ready and a valid estimate sample exists; otherwise it is null. Old consumers can ignore this field.

Object fields: schema_version=1; stamp_s is the sample time in ROS time (not the time the status was republished); sample_id is a stable identifier for this estimate; epoch is the localization instance and gap-recovery sequence number; reference_point=base_link; global_frame=map; local_frame=odom; map_pose/odom_pose each contain x, y and yaw.

Both poses come from the same estimate sample. Navigation uses them to transform target points, then deduplicates and averages within a fixed window. Do not combine two TF queries from different times into one paired sample. After a localization restart or gap recovery, the old window and navigation tasks must be discarded.

The new field does not change the localizer's GNSS/IMU fusion, lever-arm compensation or TF publishing ownership. It does not write map targets back as localization observations and does not claim to eliminate GNSS bias.
