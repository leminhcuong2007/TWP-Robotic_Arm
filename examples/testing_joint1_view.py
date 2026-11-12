from puma_sim.viewer import PumaViewer

v = PumaViewer(scene_path="scenes/boss_scene.yaml", show_sticks=False)
v.set_q([0.0, 0.5, -0.5, 0.0, 0.0, 0.0])
input("Joint 1 at 0 rad. Press Enter to turn it to 1.2 rad...")
v.set_q([1.2, 0.5, -0.5, 0.0, 0.0, 0.0])
