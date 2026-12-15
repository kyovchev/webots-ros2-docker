import trimesh

m = trimesh.load("../docker/workspace/src/webots_simulation/protos/stls/Part4_original.stl")
m.apply_scale(0.001)
m.export("../docker/workspace/src/webots_simulation/protos/stls/Part4.stl")
