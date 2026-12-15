import trimesh
m = trimesh.load("../docker/workspace/src/webots_simulation/protos/stls/Part1_original.stl")
m.apply_scale(0.001)
m.export("../docker/workspace/src/webots_simulation/protos/stls/Part1.stl")
