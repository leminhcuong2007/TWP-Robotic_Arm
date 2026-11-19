from puma_sim.viewer import PumaViewer

v = PumaViewer(scene_path="scenes/boss_scene.yaml", show_sticks=False)
v.set_q([0.0, 0.5, -0.5, 0.0, 0.0, 0.0])
input("Joint 1 at 0 rad.")
v.set_q([1.2, 3.4, 4.5, 5.6, 6.5, 2.3])
