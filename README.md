# interactive_marker_twist_server

## Usage
Without specifying a value for the `config` argument, by default, `config` is set to `linear`:
```
ros2 launch interactive_marker_twist_server interactive_markers_launch.py
```
Or
```
ros2 launch interactive_marker_twist_server interactive_markers.launch.xml
```

The `config` argument can be changed (i.e. to `linear`, `planar`, or `aerial`:
```
ros2 launch interactive_marker_twist_server interactive_markers_launch.py config:=planar
```
Or
```
ros2 launch interactive_marker_twist_server interactive_markers.launch.xml config:=planar
```

## Overview

The purpose of this package is to provide a basic generic marker server
for teleoperation of twist-based robots, particularly simple
differential drive bases. Examples of such platforms include
[TurtleBot](Robots/TurtleBot), [Husky](Robots/Husky), and
[Kingfisher](Robots/Kingfisher).

## API

{ }}}}



```
{#!wiki version indigo_and_newer

=== marker_server ===

Serve interactive markers for control of a robot drive base.

==== Published Topics ====

 * {{{cmd_vel
```


([geometry_msgs/msg/Twist](https://docs.ros.org/en/rolling/p/geometry_msgs/msg/Twist.html)):
Command velocity messages arising from markers usage. Messages are not
published when the markers are idle.

#### Parameters

- `~link_name` (`str`, default: `/base_link`): Name of frame to attach
  the markers to; typically will be `base_link` or `base_footprint`.
- `~robot_name` (`str`, default: `robot`): Single-word name for the
  robot, to use in labelling the controller.
- `~marker_size_scale` (`double`, default: `1.0`): Scale the size of the
  markers, for platforms especially large or small.

}}}}

## Roadmap

Package is **experimental**. Please see the feature tracker for planned
enhancements.
