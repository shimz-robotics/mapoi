# Vendored Gazebo default models

This directory contains the ground plane and sun for the default TurtleBot3
demo in both source builds and Docker images.

## Why vendor them

CMake installs both models with their attribution. On Humble, the launch
file adds this directory to `GAZEBO_MODEL_PATH` for Gazebo Classic. On Jazzy
and Lyrical, the default world refers to two Gazebo Fuel URLs. The launcher
replaces these URLs with local model references in a temporary copy and
removes the copy at shutdown. Custom worlds are left unchanged.

## Source and license

Copied verbatim (no modifications) from the upstream
[osrf/gazebo_models][upstream] repository.

- `ground_plane/` — flat infinite ground plane with collision
- `sun/` — directional light source

Both models are:

- Copyright 2012 Nate Koenig / Open Source Robotics Foundation
- Licensed under the [Creative Commons Attribution 3.0 Unported
  License][cc-by-3.0] (CC-BY 3.0)

Original author attribution is preserved in each `model.config`
(`<author>` element). The files are distributed here under the same
CC-BY 3.0 terms.

## Updating from upstream

Run from this directory (`mapoi_turtlebot3_example/gazebo_models/`):

```bash
for model in ground_plane sun; do
  for file in model.config model.sdf; do
    curl -fsSL -o ${model}/${file} \
      https://raw.githubusercontent.com/osrf/gazebo_models/master/${model}/${file}
  done
done
```

[upstream]: https://github.com/osrf/gazebo_models
[cc-by-3.0]: https://creativecommons.org/licenses/by/3.0/legalcode
